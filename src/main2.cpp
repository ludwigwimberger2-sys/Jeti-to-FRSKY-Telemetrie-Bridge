#include <Arduino.h>
#include <array>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <hardware/pio.h>
#include <hardware/pio_instructions.h>
#include <hardware/clocks.h>
#include <hardware/timer.h>
#include <hardware/irq.h>
#include <hardware/watchdog.h>

// ==========================================
// 1. PIN- & PROTOKOLL-DEFINITIONEN
// ==========================================
#define JETI_PIN          5       // Jeti TU2 Telemetrieausgang (9750 Baud, 9-Bit, PIO0)
#define X20_TX_PIN        0       // Hardware-TX Serial1 -> X20 Lite-Schacht Pin 1 (S.Port)
#define X20_RX_PIN        1       // Hardware-RX Serial1 <- X20 Lite-Schacht Pin 5 (Multi-TX)
#define TU2_PPM_PIN       2       // Hardware-Timer PPM-Ausgang -> Jeti TU2 PPM-Eingang

// Polarität, Timeout & PPM-Parameter
#define MULTI_RX_INVERTED false   // false liefert 0x55 & RC=1 am Lite-Pin 5
#define SENSOR_TIMEOUT_MS 2000    // Nach 2 Sek. ohne Daten gilt ein Sensor als abwesend
#define PPM_CHANNELS      16
#define PPM_PULSE_US      300     // Trennpuls-Länge in µs
#define PPM_FRAME_US      38000   // Gesamte Frame-Länge in µs (38 ms für 16 Kanäle)
#define PPM_INVERTED      false   // false = Idle HIGH, Puls LOW (Standard Jeti TU2)

// FrSky S.Port AppIDs für ETHOS
#define APPID_VFAS          0x0210  // Spannung (0.01 V)
#define APPID_CURR          0x0200  // Strom (0.1 A)
//#define APPID_CAPACITY      0x0B30  // Verbrauchte Kapazität (1 mAh -> ETHOS C1 / mAh)
#define APPID_ALT           0x0100  // Höhe (0.01 m / cm)
#define APPID_VSPD          0x0110  // Vario (0.01 m/s)
#define APPID_T1            0x0400  // Temperatur 1 (1 °C)
#define APPID_T2            0x0410  // Temperatur 2 (1 °C)
#define APPID_RPM           0x0500  // Drehzahl (1 RPM)
#define APPID_GPS_LONG_LATI 0x0800  // GPS Koordinaten (1/10000 Bogenminute)
#define APPID_GALT          0x0820  // GPS Höhe (0.01 m)
#define APPID_GSPD          0x0830  // GPS Speed (0.001 Knoten)
#define APPID_GPS_COURS     0x0840  // GPS Kurs (0.01 Grad)
#define APPID_RSSI          0xF101  // RSSI Heartbeat
#define APPID_A3            0x0900  // Zusatzspannung 2 / Volt 4 (0.01 V -> erscheint in ETHOS als A3)

enum JetiKey : uint8_t {
  KEY_NONE  = 0xF0,
  KEY_LEFT  = 0x70,
  KEY_DOWN  = 0xB0,
  KEY_UP    = 0xD0,
  KEY_RIGHT = 0xE0
};

enum X20Target : uint8_t {
  TARGET_NONE = 0,
  TARGET_VOLT1,
  TARGET_VOLT2,
  TARGET_CURR,
  TARGET_CAP,
  TARGET_ALT,
  TARGET_VARIO,
  TARGET_TEMP1,
  TARGET_TEMP2,
  TARGET_RPM,
  TARGET_GSPD,
  TARGET_GALT,
  TARGET_COURSE
};

// ==========================================
// 2. GLOBALE VARIABLEN (CORE 0 <-> CORE 1)
// ==========================================
PIO pio = pio0;
uint smRx, smTx;
uint offsetRx, offsetTx;

std::array<volatile uint16_t, PPM_CHANNELS> multiChannelsUs = {{
  1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500,
  1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500
}};
volatile bool multiRcActive = false;
volatile uint32_t multiFrameCount = 0;

volatile uint8_t nextKeyToSend = KEY_NONE;
uint8_t keyRepeatCount = 0;

constexpr uint8_t MAX_VALUES = 8;
constexpr uint8_t DISPLAY_LEN = 32;
std::array<char, DISPLAY_LEN + 1> displayBuf{};
uint8_t charIdx = 0;
bool inFrame = false;

constexpr uint8_t EX_MAX_LEN = 64;
std::array<uint8_t, EX_MAX_LEN> exBuf{};
uint8_t exIdx = 0;
uint8_t exExpectedLen = 0;
bool inExFrame = false;

struct ExSensorSlot {
  std::array<char, 16> name{};
  std::array<char, 8> unit{};
  float value = 0.0f;
  bool valid = false;
  bool dictKnown = false;
  X20Target target = TARGET_NONE;
  float scale = 1.0f;
};
std::array<ExSensorSlot, 16> exSlots{};

volatile float sharedVoltage    = 0.0f;
volatile float sharedVoltage2   = 0.0f;
volatile float sharedCurrent    = 0.0f;
volatile float sharedCapacity   = 0.0f;
volatile float sharedAlt        = 0.0f;
volatile float sharedVario      = 0.0f;
volatile float sharedGpsSpeed   = 0.0f;
volatile float sharedGpsAlt     = 0.0f;
volatile float sharedGpsCourse  = 0.0f;
volatile int32_t sharedTemp     = 0;
volatile int32_t sharedTemp2    = 0;
volatile int32_t sharedRpm      = 0;
volatile uint32_t sharedGpsLat  = 0;
volatile uint32_t sharedGpsLon  = 0;

// Zeitstempel (millis) der letzten gültigen Aktualisierung pro Sensor
volatile uint32_t lastVoltMs = 0, lastVolt2Ms = 0, lastCurrMs = 0, lastCapMs = 0;
volatile uint32_t lastAltMs  = 0, lastVarioMs = 0, lastTempMs = 0, lastTemp2Ms = 0;
volatile uint32_t lastRpmMs  = 0, lastGpsSpeedMs = 0, lastGpsAltMs = 0, lastGpsCourseMs = 0;
volatile uint32_t lastGpsLatMs = 0, lastGpsLonMs = 0;
volatile uint32_t lastExPacketMs = 0;

volatile bool exStreamActive   = false;
volatile bool targetMenuActive = false;

// ==========================================
// 3. JETI EX DECODER & DYNAMISCHES MAPPING
// ==========================================
uint8_t update_crc(uint8_t crc, uint8_t crc_seed) {
  uint8_t crc_u = crc ^ crc_seed;
  for (uint8_t i = 0; i < 8; i++) {
    crc_u = (crc_u & 0x80) ? (0x07 ^ (crc_u << 1)) : (crc_u << 1);
  }
  return crc_u;
}

uint8_t jeti_crc8(const std::array<uint8_t, EX_MAX_LEN>& buf, uint8_t framelen) {
  uint8_t crc = 0;
  for (uint8_t c = 2; c < framelen; c++) {
    crc = update_crc(buf.at(c), crc);
  }
  return crc;
}

void jeti_decrypt(std::array<uint8_t, EX_MAX_LEN>& buf, uint8_t n) {
  const std::array<uint8_t, 4> cryptcode = {{ 0x52, 0x1C, 0x6C, 0x23 }};
  uint8_t key = buf.at(7);
  if (key == 0) return;

  for (uint8_t i = 9; i < n; i++) {
    uint8_t v = buf.at(i);
    if (key & 0x02) v ^= 0x3F;
    uint8_t offsetTerm = (i % 2) ? ((i - 8) & 0xFC) : 0;
    v = v ^ key ^ (cryptcode.at(i % 4) + offsetTerm);
    buf.at(i) = v;
  }

  buf.at(9) ^= 32;
  if (!(buf.at(2) & 0x02)) buf.at(8) ^= 0x3F;
  buf.at(8) = buf.at(8) ^ key ^ 0x6D;
}

bool containsIgnoreCase(const char* haystack, const char* needle) {
  if (!haystack || !needle || needle[0] == '\0') return false;
  size_t nLen = strlen(needle);
  for (size_t pos = 0; haystack[pos] != '\0'; pos++) {
    size_t i = 0;
    while (i < nLen && haystack[pos + i] != '\0' &&
           tolower((unsigned char)haystack[pos + i]) == tolower((unsigned char)needle[i])) {
      i++;
    }
    if (i == nLen) return true;
  }
  return false;
}

void resolveExSlotMapping(uint8_t id) {
  if (id == 0 || id > 15) return;
  ExSensorSlot& s = exSlots.at(id);
  const char* sName = s.name.data();
  const char* sUnit = s.unit.data();
  s.target = TARGET_NONE;
  s.scale  = 1.0f;

  if (strcasecmp(sUnit, "V") == 0 || strcasecmp(sUnit, "mV") == 0) {
    s.scale = (strcasecmp(sUnit, "mV") == 0) ? 0.001f : 1.0f;
    bool isSecond = containsIgnoreCase(sName, "2") || containsIgnoreCase(sName, "rx") ||
                    containsIgnoreCase(sName, "bec") || containsIgnoreCase(sName, "aux");
    bool volt1Used = false;
    for (uint8_t k = 1; k < 16; k++) {
      if (k != id && exSlots.at(k).dictKnown && exSlots.at(k).target == TARGET_VOLT1) {
        volt1Used = true;
        break;
      }
    }
    s.target = (isSecond || volt1Used) ? TARGET_VOLT2 : TARGET_VOLT1;
  }

  // Sonderfall: oXs_on_RP2040 Slot ID 2 ("Current" / V2) wird als 2. Batteriespannung (Volt) genutzt!
  if (id == 2 && containsIgnoreCase(sName, "current")) {
    s.scale  = 1.0f;
    s.target = TARGET_VOLT2;
    return;
  }

  else if (strcasecmp(sUnit, "A") == 0 || strcasecmp(sUnit, "mA") == 0) {
    s.scale  = (strcasecmp(sUnit, "mA") == 0) ? 0.001f : 1.0f;
    s.target = TARGET_CURR;
  }
  else if (strcasecmp(sUnit, "mAh") == 0 || strcasecmp(sUnit, "Ah") == 0) {
    s.scale  = (strcasecmp(sUnit, "Ah") == 0) ? 1000.0f : 1.0f;
    s.target = TARGET_CAP;
  }
  else if (strcasecmp(sUnit, "m/s") == 0) {
    if (containsIgnoreCase(sName, "spd") || containsIgnoreCase(sName, "speed") || containsIgnoreCase(sName, "geschw")) {
      s.scale  = 1.943844f;
      s.target = TARGET_GSPD;
    } else {
      s.target = TARGET_VARIO;
    }
  }
  else if (strcasecmp(sUnit, "km/h") == 0 || strcasecmp(sUnit, "kt") == 0 || strcasecmp(sUnit, "kts") == 0 || strcasecmp(sUnit, "mph") == 0) {
    if (strcasecmp(sUnit, "km/h") == 0)      s.scale = 1.0f / 1.852f;
    else if (strcasecmp(sUnit, "mph") == 0)  s.scale = 0.868976f;
    else                                  s.scale = 1.0f;
    s.target = TARGET_GSPD;
  }
  else if (strcasecmp(sUnit, "m") == 0 || strcasecmp(sUnit, "ft") == 0) {
    s.scale = (strcasecmp(sUnit, "ft") == 0) ? 0.3048f : 1.0f;
    s.target = containsIgnoreCase(sName, "gps") ? TARGET_GALT : TARGET_ALT;
  }
  else if (strstr(sUnit, "C") != nullptr || strstr(sUnit, "F") != nullptr || containsIgnoreCase(sName, "temp")) {
    bool temp1Used = false;
    for (uint8_t k = 1; k < 16; k++) {
      if (k != id && exSlots.at(k).dictKnown && exSlots.at(k).target == TARGET_TEMP1) {
        temp1Used = true;
        break;
      }
    }
    bool isSecond = containsIgnoreCase(sName, "2") || containsIgnoreCase(sName, "bec") || containsIgnoreCase(sName, "esc");
    s.target = (isSecond || temp1Used) ? TARGET_TEMP2 : TARGET_TEMP1;
  }
  else if (strcasecmp(sUnit, "n") == 0 || containsIgnoreCase(sUnit, "rpm") || containsIgnoreCase(sUnit, "min") || containsIgnoreCase(sName, "rpm")) {
    s.target = TARGET_RPM;
  }
  else if (containsIgnoreCase(sName, "course") || containsIgnoreCase(sName, "kurs")) {
    s.target = TARGET_COURSE;
  }
}

void applyTargetValue(X20Target target, float v, const char* unit) {
  uint32_t now = millis();
  switch (target) {
    case TARGET_VOLT1:  sharedVoltage   = v; lastVoltMs      = now; break;
    case TARGET_VOLT2:  sharedVoltage2  = v; lastVolt2Ms     = now; break;
    case TARGET_CURR:   sharedCurrent   = v; lastCurrMs      = now; break;
    case TARGET_CAP:    sharedCapacity  = v; lastCapMs       = now; break;
    case TARGET_ALT:
      if (v > -5000.0f && v < 25000.0f) { sharedAlt = v; lastAltMs = now; }
      break;
    case TARGET_VARIO:
      if (v > -80.0f && v < 80.0f) { sharedVario = v; lastVarioMs = now; }
      break;
    case TARGET_GSPD:   sharedGpsSpeed  = v; lastGpsSpeedMs  = now; break;
    case TARGET_GALT:
      if (v > -5000.0f && v < 25000.0f) { sharedGpsAlt = v; lastGpsAltMs = now; }
      break;
    case TARGET_COURSE: sharedGpsCourse = v; lastGpsCourseMs = now; break;
    case TARGET_RPM:
      if (v >= 0.0f && v < 250000.0f) { sharedRpm = (int32_t)roundf(v); lastRpmMs = now; }
      break;
case TARGET_TEMP1:
case TARGET_TEMP2: {
float celsius = (unit && strstr(unit, "F") != nullptr) ? ((v - 32.0f) * 5.0f / 9.0f) : v;
if (celsius > -100.0f && celsius < 1000.0f) {
if (target == TARGET_TEMP1) { sharedTemp  = (int32_t)roundf(celsius); lastTempMs  = now; }
else                        { sharedTemp2 = (int32_t)roundf(celsius); lastTemp2Ms = now; }
}
break;
}
default: break;
}
}
void mapExSlotToX20(uint8_t id) {
if (id == 0 || id > 15 || !exSlots.at(id).valid) return;
ExSensorSlot& s = exSlots.at(id);
if (s.dictKnown) {
if (s.target != TARGET_NONE) applyTargetValue(s.target, s.value * s.scale, s.unit.data());
return;
}
  float v = s.value;
  uint32_t now = millis();
  switch (id) {
    case 1:  sharedVoltage  = v; lastVoltMs  = now; break;
    case 2:  sharedVoltage2 = v; lastVolt2Ms = now; break; // V2 -> 2. Batteriespannung (A3 in V)

    case 3:  sharedCapacity = v;                   lastCapMs      = now; break; // oXs ID 3 = Consumption
    case 4:  if (v > -5000.0f && v < 25000.0f) { sharedAlt = v; lastAltMs = now; } break;
    case 5:  if (v > -80.0f && v < 80.0f) { sharedVario = v; lastVarioMs = now; } break;
    case 7:  sharedGpsSpeed = v / 1.852f;          lastGpsSpeedMs = now; break;
    case 8:  if (v > -5000.0f && v < 25000.0f) { sharedGpsAlt = v; lastGpsAltMs = now; } break;
    case 11: sharedRpm      = (int32_t)roundf(v);  lastRpmMs      = now; break;
    case 12: if (v > -100.0f && v < 1000.0f) { sharedTemp = (int32_t)roundf(v); lastTempMs = now; } break;
    case 13:
    case 14:
    case 15: sharedVoltage2 = v;                  
    lastVolt2Ms    = now; break; // oXs Volt 4 (Slot 13..15)
  }
 }
void decodeJetiExGps(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3) {
uint32_t raw = (uint32_t)b0 | ((uint32_t)b1 << 8) | ((uint32_t)b2 << 16) | ((uint32_t)b3 << 24);
bool isLon = (raw & 0x80000000UL) != 0;
bool isNeg = (raw & 0x40000000UL) != 0;
uint32_t degMin = (raw >> 16) & 0x3FFF;
uint32_t fracMin = raw & 0xFFFF;
uint32_t degrees = degMin / 100;
uint32_t wholeMinutes = degMin % 100;
uint32_t frskyVal = ((degrees * 60UL + wholeMinutes) * 10000UL + fracMin) & 0x3FFFFFFFUL;
if (isNeg) frskyVal |= (1UL << 30);
if (isLon) frskyVal |= (1UL << 31);
uint32_t now = millis();
if (isLon) { sharedGpsLon = frskyVal; lastGpsLonMs = now; }
else       { sharedGpsLat = frskyVal; lastGpsLatMs = now; }
}

void parseJetiExFrame(std::array<uint8_t, EX_MAX_LEN>& frame, uint8_t totalLen) {
if (totalLen < 10 || frame.at(0) != 0x7E) return;
uint8_t b2       = frame.at(2);
uint8_t lenField = b2 & 0x3F;
uint8_t n        = lenField + 2;
uint8_t pktType  = (b2 >> 6) & 0x03;
if (totalLen <= n) return;
if (jeti_crc8(frame, n) != frame.at(n)) return;
jeti_decrypt(frame, n);
lastExPacketMs = millis();
exStreamActive = true;
uint8_t payloadLen = n - 8;
uint8_t base = 8;
if (pktType == 1) {
uint8_t p = 0;
while (p < payloadLen) {
uint8_t idAndType = frame.at(base + p);
p++;
uint8_t id    = (idAndType >> 4) & 0x0F;
uint8_t dType = idAndType & 0x0F;
if (id == 0) break;
uint8_t byteCount = 0;
if (dType == 0) byteCount = 1;
else if (dType == 1) byteCount = 2;
else if (dType == 4) byteCount = 3;
else if (dType == 8) byteCount = 4;
else if (dType == 9) byteCount = 4;
else break;
if (p + byteCount > payloadLen) break;
uint8_t v0 = frame.at(base + p);
uint8_t v1 = (byteCount >= 2) ? frame.at(base + p + 1) : 0;
uint8_t v2 = (byteCount >= 3) ? frame.at(base + p + 2) : 0;
uint8_t v3 = (byteCount >= 4) ? frame.at(base + p + 3) : 0;
if (dType == 9) {
decodeJetiExGps(v0, v1, v2, v3);
exSlots.at(id).valid = true;
p += byteCount;
continue;
}
uint8_t lastByte = frame.at(base + p + byteCount - 1);
bool isNeg       = (lastByte & 0x80) != 0;
uint8_t decShift = (lastByte >> 5) & 0x03;

      int32_t rawVal = 0;
      if (byteCount == 1)      rawVal = v0 & 0x1F;
      else if (byteCount == 2) rawVal = v0 | ((v1 & 0x1F) << 8);

      else if (byteCount == 3) {
        uint32_t u21 = (uint32_t)v0 | ((uint32_t)v1 << 8) | (((uint32_t)(v2 & 0x1F)) << 16);
        if (isNeg) {
          // Wenn u21 nahe 2^21 (2097152) liegt -> Zweierkomplement (oXs Rel. altit / Current)
          if (u21 > 1048576UL) {
            rawVal = (int32_t)(u21 | 0xFFE00000UL);
          } else {
            rawVal = -(int32_t)u21;
          }
        } else {
          rawVal = (int32_t)u21;
        }
      }
      else if (byteCount == 4) rawVal = v0 | (v1 << 8) | (v2 << 16) | ((v3 & 0x1F) << 24);
      if (isNeg && byteCount != 3) rawVal = -rawVal;


float div = 1.0f;
for (uint8_t d = 0; d < decShift; d++) div *= 10.0f;
exSlots.at(id).value = (float)rawVal / div;
exSlots.at(id).valid = true;
mapExSlotToX20(id);
p += byteCount;
}
}
else if (pktType == 0 && payloadLen >= 2) {
uint8_t p0      = frame.at(base + 0);
uint8_t p1      = frame.at(base + 1);
uint8_t id      = p0 & 0x0F;
uint8_t nameLen = (p1 >> 3) & 0x1F;
uint8_t unitLen = p1 & 0x07;
if (payloadLen >= 2 + nameLen + unitLen && id > 0 && id < 16) {
uint8_t nCopy = (nameLen < 15) ? nameLen : 15;
uint8_t uCopy = (unitLen < 7)  ? unitLen : 7;
for (uint8_t c = 0; c < nCopy; c++) exSlots.at(id).name.at(c) = (char)frame.at(base + 2 + c);
exSlots.at(id).name.at(nCopy) = '\0';
for (uint8_t c = 0; c < uCopy; c++) exSlots.at(id).unit.at(c) = (char)frame.at(base + 2 + nameLen + c);
exSlots.at(id).unit.at(uCopy) = '\0';
exSlots.at(id).dictKnown = true;
resolveExSlotMapping(id);
if (exSlots.at(id).valid) mapExSlotToX20(id);
}
}
}
// ==========================================
// 4. JETI PIO0 & JETIBOX-FALLBACK
// ==========================================
uint32_t buildJetiboxKeyFrame(uint8_t keyByte) {
uint16_t nineBits = keyByte;
uint8_t ones = __builtin_popcount(nineBits);
uint16_t parity = (ones % 2 == 0) ? 1 : 0;
uint16_t frame = (nineBits << 1) | (parity << 10) | (0x03 << 11);
return 0xFFFFE000UL | frame;
}
void sendJetiboxKey(uint8_t keyByte) {
delayMicroseconds(1500);
pio_sm_set_enabled(pio, smRx, false);
pio_gpio_init(pio, JETI_PIN);
pio_sm_exec(pio, smTx, pio_encode_set(pio_pins, 1));
pio_sm_set_consecutive_pindirs(pio, smTx, JETI_PIN, 1, true);
pio_sm_set_enabled(pio, smTx, true);
pio_sm_put_blocking(pio, smTx, buildJetiboxKeyFrame(keyByte));
while (!pio_sm_is_tx_fifo_empty(pio, smTx)) tight_loop_contents();
delayMicroseconds(1450);
pio_sm_set_enabled(pio, smTx, false);
gpio_init(JETI_PIN);
gpio_pull_up(JETI_PIN);
gpio_set_dir(JETI_PIN, GPIO_IN);
pio_sm_clear_fifos(pio, smRx);
pio_sm_set_enabled(pio, smRx, true);
}
uint8_t parseJetiboxValues(const char* buf32, std::array<float, MAX_VALUES>& outValues) {
uint8_t found = 0;
size_t idx = 0;
while (buf32[idx] != '\0' && found < MAX_VALUES) {
char c0 = buf32[idx];
char c1 = buf32[idx + 1];
bool isDigitChar = (c0 >= '0' && c0 <= '9');
bool isSignedDigit = ((c0 == '+' || c0 == '-') && (c1 >= '0' && c1 <= '9'));
if (isDigitChar || isSignedDigit) {
char* endPtr = nullptr;
float val = strtof(buf32 + idx, &endPtr);
if (endPtr > (buf32 + idx)) {
outValues.at(found) = val;
found++;
idx = (size_t)(endPtr - buf32);
continue;
}
}
idx++;
}
return found;
}
void processSmartNavigation(const char* buf32) {
static uint32_t lastKeyTime = 0;
if (exStreamActive || strncmp(buf32, "B1", 2) == 0) {
targetMenuActive = true;
return;
}
targetMenuActive = false;
if (keyRepeatCount > 0 || (millis() - lastKeyTime < 450)) return;
if (strstr(buf32, "Mx") != nullptr) {
nextKeyToSend = KEY_DOWN; keyRepeatCount = 2; lastKeyTime = millis(); return;
}
if ((strstr(buf32, "Tx") != nullptr || strstr(buf32, "Rx") != nullptr) && strchr(buf32, '>') != nullptr) {
nextKeyToSend = KEY_RIGHT; keyRepeatCount = 2; lastKeyTime = millis(); return;
}
nextKeyToSend = KEY_UP; keyRepeatCount = 50; lastKeyTime = millis();
}
// ==========================================
// 5. CORE 0: JETI EMPFANG, EX-DECODER & DEBUG
// ==========================================
void setup() {
Serial.begin(115200);
exSlots.fill(ExSensorSlot{});
smRx = pio_claim_unused_sm(pio, true);
smTx = pio_claim_unused_sm(pio, true);
constexpr uint8_t RX_LEN = 6;
std::array<uint16_t, RX_LEN> rx_prog{};
struct pio_program rx_program = { .instructions = rx_prog.data(), .length = RX_LEN, .origin = -1 };
offsetRx = pio_add_program(pio, &rx_program);
uint8_t i = 0;
rx_prog.at(i++) = pio_encode_wait_pin(false, 0);
rx_prog.at(i++) = pio_encode_set(pio_x, 8) | pio_encode_delay(10);
rx_prog.at(i++) = pio_encode_in(pio_pins, 1);
rx_prog.at(i++) = pio_encode_jmp_x_dec(offsetRx + 2) | pio_encode_delay(6);
rx_prog.at(i++) = pio_encode_push(false, false);
rx_prog.at(i++) = pio_encode_wait_pin(true, 0);
for (uint8_t k = 0; k < RX_LEN; k++) pio->instr_mem[offsetRx + k] = rx_prog.at(k);
constexpr uint8_t TX_LEN = 4;
std::array<uint16_t, TX_LEN> tx_prog{};
struct pio_program tx_program = { .instructions = tx_prog.data(), .length = TX_LEN, .origin = -1 };
offsetTx = pio_add_program(pio, &tx_program);
i = 0;
tx_prog.at(i++) = pio_encode_pull(false, true);
tx_prog.at(i++) = pio_encode_set(pio_x, 12);
tx_prog.at(i++) = pio_encode_out(pio_pins, 1);
tx_prog.at(i++) = pio_encode_jmp_x_dec(offsetTx + 2) | pio_encode_delay(6);
for (uint8_t k = 0; k < TX_LEN; k++) pio->instr_mem[offsetTx + k] = tx_prog.at(k);
gpio_init(JETI_PIN);
gpio_pull_up(JETI_PIN);
gpio_set_dir(JETI_PIN, GPIO_IN);
float div = (float)clock_get_hz(clk_sys) / (9750.0f * 8.0f);
pio_sm_config cRx = pio_get_default_sm_config();
sm_config_set_wrap(&cRx, offsetRx, offsetRx + RX_LEN - 1);
sm_config_set_in_pins(&cRx, JETI_PIN);
sm_config_set_in_shift(&cRx, true, false, 32);
sm_config_set_clkdiv(&cRx, div);
pio_sm_init(pio, smRx, offsetRx, &cRx);
pio_sm_config cTx = pio_get_default_sm_config();
sm_config_set_wrap(&cTx, offsetTx, offsetTx + TX_LEN - 1);
sm_config_set_out_pins(&cTx, JETI_PIN, 1);
sm_config_set_set_pins(&cTx, JETI_PIN, 1);
sm_config_set_out_shift(&cTx, true, false, 32);
sm_config_set_clkdiv(&cTx, div);
pio_sm_init(pio, smTx, offsetTx, &cTx);
pio_sm_set_enabled(pio, smRx, true);
}
void loop() {
// Wenn länger als SENSOR_TIMEOUT_MS keine EX-Pakete kamen -> Dictionary für Modellwechsel zurücksetzen
if (exStreamActive && (millis() - lastExPacketMs > SENSOR_TIMEOUT_MS)) {
exStreamActive = false;
exSlots.fill(ExSensorSlot{});
}
if (Serial.available()) {
char cmd = Serial.read();
switch (cmd) {
case 'a': case 'A': nextKeyToSend = KEY_LEFT;  keyRepeatCount = 2; break;
case 'd': case 'D': nextKeyToSend = KEY_RIGHT; keyRepeatCount = 2; break;
case 'w': case 'W': nextKeyToSend = KEY_UP;    keyRepeatCount = 2; break;
case 's': case 'S': nextKeyToSend = KEY_DOWN;  keyRepeatCount = 2; break;
}
}
while (!pio_sm_is_rx_fifo_empty(pio, smRx)) {
uint16_t val = (uint16_t)((pio_sm_get(pio, smRx) >> 23) & 0x01FF);
uint8_t byteVal = val & 0xFF;
bool bit9 = (val & 0x0100) != 0;
if (!bit9 && byteVal == 0x7E) {
inFrame = false;
inExFrame = true;
exIdx = 0;
exExpectedLen = 0;
exBuf.at(exIdx++) = byteVal;
continue;
}
if (inExFrame) {
if (!bit9 && (byteVal == 0xFE || byteVal == 0xFF)) {
inExFrame = false;
} else if (exIdx < EX_MAX_LEN) {
exBuf.at(exIdx++) = byteVal;
if (exIdx == 3) {
uint8_t hdrLen = byteVal & 0x3F;
exExpectedLen = hdrLen + 3;
if (exExpectedLen > EX_MAX_LEN || exExpectedLen < 10) inExFrame = false;
}
if (exExpectedLen > 0 && exIdx >= exExpectedLen) {
parseJetiExFrame(exBuf, exExpectedLen);
inExFrame = false;
}
} else {
inExFrame = false;
}
continue;
}
if (!bit9 && byteVal == 0xFE) {
inFrame = true;
charIdx = 0;
}
else if (!bit9 && byteVal == 0xFF) {
uint8_t key = nextKeyToSend;
sendJetiboxKey(key);
if (keyRepeatCount > 0) {
keyRepeatCount--;
if (keyRepeatCount == 0) nextKeyToSend = KEY_NONE;
}
if (inFrame && charIdx == DISPLAY_LEN) {
displayBuf.at(DISPLAY_LEN) = '\0';
static uint32_t lastDbg = 0;
if (Serial && Serial.availableForWrite() > 650 && (millis() - lastDbg > 1500)) {
lastDbg = millis();

          Serial.printf("EX=%d | RC=%d (%lu) | U1:%.2fV U2:%.2fV I:%.1fA Alt:%.1fm T1:%ldC\n",
                        exStreamActive, multiRcActive, multiFrameCount,
                        sharedVoltage, sharedVoltage2, sharedCurrent, sharedAlt, sharedTemp);


Serial.printf("EX=%d | RC=%d (%lu) CH1:%u CH2:%u CH3:%u CH4:%u | U1:%.2fV I:%.1fA Cap:%.0fmAh\n",
exStreamActive, multiRcActive, multiFrameCount,
multiChannelsUs.at(0), multiChannelsUs.at(1), multiChannelsUs.at(2), multiChannelsUs.at(3),
sharedVoltage, sharedCurrent, sharedCapacity);
}
          for (uint8_t s = 1; s < 16; s++) {
            if (exSlots.at(s).valid || exSlots.at(s).dictKnown) {
              Serial.printf("  -> ID %d: [%s] (%s) = %.2f (T:%d)\n",
                            s, exSlots.at(s).name.data(), exSlots.at(s).unit.data(),
                            exSlots.at(s).value, exSlots.at(s).target);
            }
          }

if (!exStreamActive) {
const char* dispPtr = displayBuf.data();
processSmartNavigation(dispPtr);
if (strncmp(dispPtr, "B1", 2) == 0 && (strstr(dispPtr + 16, "Rpm") != nullptr || strstr(dispPtr + 16, "rpm") != nullptr)) {
std::array<float, MAX_VALUES> sensorValues{};
uint8_t count = parseJetiboxValues(dispPtr, sensorValues);
if (count >= 5) {
uint32_t now = millis();
sharedVoltage = sensorValues.at(0); lastVoltMs = now;
sharedTemp    = (int32_t)sensorValues.at(1); lastTempMs = now;
sharedRpm     = (int32_t)sensorValues.at(2); lastRpmMs  = now;
sharedAlt     = sensorValues.at(4); lastAltMs  = now;
}
}
}
}
inFrame = false;
}
else if (inFrame && bit9 && charIdx < DISPLAY_LEN) {
if (byteVal == 0xB0) byteVal = '*';
if (byteVal == ',')  byteVal = '.';
displayBuf.at(charIdx++) = (char)byteVal;
}
}
}
// ==========================================
// 6. CORE 1: HARDWARE-TIMER PPM, MULTI-RX & S.PORT TX
// ==========================================
#define PPM_ALARM_NUM 1
#define PPM_ALARM_IRQ TIMER_IRQ_1
volatile uint8_t ppmIsrStep = 0;
volatile uint32_t ppmIsrFrameSum = 0;
void __not_in_flash_func(ppmAlarmIsr)() {
hw_clear_bits(&timer_hw->intr, 1u << PPM_ALARM_NUM);
uint8_t activeLevel = PPM_INVERTED ? 1 : 0;
uint8_t idleLevel   = PPM_INVERTED ? 0 : 1;
uint32_t nextDelayUs = PPM_PULSE_US;
if ((ppmIsrStep & 0x01) == 0) {
gpio_put(TU2_PPM_PIN, activeLevel);
nextDelayUs = PPM_PULSE_US;
ppmIsrStep++;
} else {
gpio_put(TU2_PPM_PIN, idleLevel);
uint8_t ch = ppmIsrStep >> 1;
if (ch < PPM_CHANNELS) {
uint16_t chUs = multiChannelsUs.at(ch);
if (chUs < 850)  chUs = 850;
if (chUs > 2150) chUs = 2150;
nextDelayUs = (chUs > (PPM_PULSE_US + 50)) ? (chUs - PPM_PULSE_US) : 500;
ppmIsrFrameSum += chUs;
ppmIsrStep++;
} else {
uint32_t syncTotal = (PPM_FRAME_US > (ppmIsrFrameSum + 3000)) ? (PPM_FRAME_US - ppmIsrFrameSum) : 4500;
nextDelayUs = (syncTotal > (PPM_PULSE_US + 500)) ? (syncTotal - PPM_PULSE_US) : 4000;
ppmIsrFrameSum = 0;
ppmIsrStep = 0;
}
}
timer_hw->alarm[PPM_ALARM_NUM] = timer_hw->timerawl + nextDelayUs;
}
void setupPpmGenerator() {
gpio_init(TU2_PPM_PIN);
gpio_set_dir(TU2_PPM_PIN, GPIO_OUT);
gpio_put(TU2_PPM_PIN, PPM_INVERTED ? 0 : 1);
hw_set_bits(&timer_hw->inte, 1u << PPM_ALARM_NUM);
irq_set_exclusive_handler(PPM_ALARM_IRQ, ppmAlarmIsr);
irq_set_priority(PPM_ALARM_IRQ, 0x00);
irq_set_enabled(PPM_ALARM_IRQ, true);
timer_hw->alarm[PPM_ALARM_NUM] = timer_hw->timerawl + 1000;
}
void decodeMultiChannels(const std::array<uint8_t, 40>& buf) {
uint32_t bitBuf = 0;
uint8_t bitsInBuf = 0;
uint8_t bytePos = 4;
for (uint8_t ch = 0; ch < PPM_CHANNELS; ch++) {
while (bitsInBuf < 11) {
bitBuf |= ((uint32_t)buf.at(bytePos)) << bitsInBuf;
bitsInBuf += 8;
bytePos++;
}
uint16_t raw11 = bitBuf & 0x07FF;
bitBuf >>= 11;
bitsInBuf -= 11;
int32_t us = 1500 + (((int32_t)raw11 - 1024) * 5) / 8;
if (us < 850)  us = 850;
if (us > 2150) us = 2150;
multiChannelsUs.at(ch) = (uint16_t)us;
}
multiRcActive = true;
multiFrameCount++;
}
void processMultiRxStream() {
static std::array<uint8_t, 40> multiBuf{};
static uint8_t multiIdx = 0;
static uint32_t lastByteUs = 0;
while (Serial1.available()) {
uint32_t nowUs = micros();
uint8_t b = (uint8_t)Serial1.read();
if (multiIdx > 0 && (nowUs - lastByteUs > 1500)) {
multiIdx = 0;
}
lastByteUs = nowUs;
if (multiIdx == 0) {
if (b == 0x55 || b == 0x54) {
multiBuf.at(multiIdx++) = b;
}
} else if (multiIdx < multiBuf.size()) {
multiBuf.at(multiIdx++) = b;
if (multiIdx == 26) {
decodeMultiChannels(multiBuf);
}
}
}
}
std::array<uint8_t, 8> frameBuf{};
void sendMultiSportRaw(uint8_t physId, const std::array<uint8_t, 8>& sportBytes) {
Serial1.write(0x4D);
Serial1.write(0x50);
Serial1.write(0x02);
Serial1.write(0x09);
Serial1.write(physId);
Serial1.write(sportBytes.data(), 8);
}
void sendMultiSportValue(uint8_t physId, uint16_t appId, int32_t value) {
frameBuf.at(0) = 0x10;
frameBuf.at(1) = appId & 0xFF;
frameBuf.at(2) = (appId >> 8) & 0xFF;
frameBuf.at(3) = value & 0xFF;
frameBuf.at(4) = (value >> 8) & 0xFF;
frameBuf.at(5) = (value >> 16) & 0xFF;
frameBuf.at(6) = (value >> 24) & 0xFF;
uint16_t crc = 0;
for (uint8_t i = 0; i < 7; i++) {
crc += frameBuf.at(i);
crc += crc >> 8;
crc &= 0x00FF;
}
frameBuf.at(7) = 0xFF - (uint8_t)crc;
sendMultiSportRaw(physId, frameBuf);
}
void setup1() {
Serial1.setTX(X20_TX_PIN);
Serial1.setRX(X20_RX_PIN);
Serial1.setInvertTX(true);
Serial1.setInvertRX(MULTI_RX_INVERTED);
Serial1.begin(100000, SERIAL_8E2);
setupPpmGenerator();
}
void loop1() {
static uint32_t lastRssiTime = 0;
static uint32_t lastTelemTime = 0;
static uint8_t sensorCycle = 0;
processMultiRxStream();
if (millis() - lastRssiTime >= 200) {
lastRssiTime = millis();
sendMultiSportValue(0x00, APPID_RSSI, 99);
}
if (millis() - lastTelemTime >= 35) {
lastTelemTime = millis();
uint32_t now = millis();
switch (sensorCycle) {
case 0:  if (lastVoltMs && (now - lastVoltMs < SENSOR_TIMEOUT_MS))           sendMultiSportValue(0x02, APPID_VFAS,          (int32_t)(sharedVoltage * 100.0f));   break;
case 1:  if (lastVolt2Ms && (now - lastVolt2Ms < SENSOR_TIMEOUT_MS))         sendMultiSportValue(0x03, APPID_VFAS,   
         (int32_t)(sharedVoltage2 * 100.0f));  break;
case 2:
        if (lastCurrMs && (now - lastCurrMs < SENSOR_TIMEOUT_MS)) {
          float cleanCurr = (sharedCurrent < 0.0f && sharedCurrent > -0.5f) ? 0.0f : sharedCurrent;
          sendMultiSportValue(0x02, APPID_CURR, (int32_t)(cleanCurr * 10.0f));
        } ;     break;
//case 3:  if (lastCapMs && (now - lastCapMs < SENSOR_TIMEOUT_MS))             sendMultiSportValue(0x02, APPID_CAPACITY,      (int32_t)sharedCapacity);             break;
case 4:  if (lastAltMs && (now - lastAltMs < SENSOR_TIMEOUT_MS))             sendMultiSportValue(0x00, APPID_ALT,           (int32_t)(sharedAlt * 100.0f));       break;
case 5:  if (lastVarioMs && (now - lastVarioMs < SENSOR_TIMEOUT_MS))         sendMultiSportValue(0x00, APPID_VSPD,          (int32_t)(sharedVario * 100.0f));     break;
case 6:  if (lastTempMs && (now - lastTempMs < SENSOR_TIMEOUT_MS))           sendMultiSportValue(0x04, APPID_T1,            sharedTemp);                          break;
case 7:  if (lastTemp2Ms && (now - lastTemp2Ms < SENSOR_TIMEOUT_MS))         sendMultiSportValue(0x04, APPID_T2,            sharedTemp2);                         break;
case 8:  if (lastRpmMs && (now - lastRpmMs < SENSOR_TIMEOUT_MS))             sendMultiSportValue(0x04, APPID_RPM,           sharedRpm);                           break;
case 9:  if (lastGpsSpeedMs && (now - lastGpsSpeedMs < SENSOR_TIMEOUT_MS))   sendMultiSportValue(0x08, APPID_GSPD,          (int32_t)(sharedGpsSpeed * 1000.0f)); break;
case 10: if (lastGpsAltMs && (now - lastGpsAltMs < SENSOR_TIMEOUT_MS))       sendMultiSportValue(0x08, APPID_GALT,          (int32_t)(sharedGpsAlt * 100.0f));    break;
case 11: if (lastGpsLatMs && (now - lastGpsLatMs < SENSOR_TIMEOUT_MS))       sendMultiSportValue(0x08, APPID_GPS_LONG_LATI, (int32_t)sharedGpsLat);               break;
case 12: if (lastGpsLonMs && (now - lastGpsLonMs < SENSOR_TIMEOUT_MS))       sendMultiSportValue(0x08, APPID_GPS_LONG_LATI, (int32_t)sharedGpsLon);               break;
case 13: if (lastGpsCourseMs && (now - lastGpsCourseMs < SENSOR_TIMEOUT_MS)) sendMultiSportValue(0x08, APPID_GPS_COURS,     (int32_t)(sharedGpsCourse * 100.0f)); break;
}
sensorCycle = (sensorCycle + 1) % 14;
}
}