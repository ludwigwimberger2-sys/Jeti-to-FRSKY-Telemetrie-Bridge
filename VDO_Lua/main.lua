-- /scripts/vdo_oxs/main.lua
-- Vollbild VDO-Cockpit für FrSky Tandem X20 (800x480) - Timer MM:SS (max 59:59)

local translations = { en = "VDO oXs Cockpit", de = "VDO oXs Cockpit" }

local function name(widget)
    return translations[system.getLocale()] or translations["en"]
end

local function create()
    return {
        rpmSource = system.getSource({ category = CATEGORY_TELEMETRY_SENSOR, appId = 0x0500 }),
        lcdSource = system.getSource({ category = CATEGORY_TIMER, member = 0 }),
        maxRpm = 7000,
        tiles = {
            { label = "SPANNUNG", src = system.getSource({ category = CATEGORY_TELEMETRY_SENSOR, appId = 0x0210 }), color = { 45, 165, 255 } },
            { label = "STROM",    src = system.getSource({ category = CATEGORY_TELEMETRY_SENSOR, appId = 0x0200 }), color = { 255, 165, 30 } },
            { label = "TEMP 1",   src = system.getSource({ category = CATEGORY_TELEMETRY_SENSOR, appId = 0x0400 }), color = { 235, 75, 75 } },
            { label = "TEMP 2",   src = system.getSource({ category = CATEGORY_TELEMETRY_SENSOR, appId = 0x0410 }), color = { 235, 75, 75 } },
            { label = "HÖHE",     src = system.getSource({ category = CATEGORY_TELEMETRY_SENSOR, appId = 0x0100 }), color = { 50, 205, 130 } },
            { label = "VARIO",    src = system.getSource({ category = CATEGORY_TELEMETRY_SENSOR, appId = 0x0110 }), color = { 45, 200, 210 } },
            { label = "SPEED",    src = system.getSource({ category = CATEGORY_TELEMETRY_SENSOR, appId = 0x0830 }), color = { 175, 115, 255 } },
            { label = "RSSI",     src = system.getSource("RSSI"),                                                    color = { 140, 195, 75 } }
        }
    }
end

local function safeString(src)
    if not src then return "---" end
    local ok, res = pcall(function() return src:stringValue() end)
    if ok and res ~= nil and res ~= "" then return tostring(res) end
    return "---"
end

-- Formatiert Timer konsequent als MM:SS (ohne Stunden, max. 59:59)
local function formatLcdTimer(src)
    if not src then return "00:00" end
    local okVal, val = pcall(function() return src:value() end)
    if okVal and type(val) == "number" then
        local neg = (val < 0)
        local absVal = math.min(3599, math.abs(math.floor(val)))
        local mins = math.floor(absVal / 60)
        local secs = absVal % 60
        return string.format("%s%02d:%02d", neg and "-" or "", mins, secs)
    end
    -- Falls keine Zahl (z.B. falls ein normaler Sensor gewählt wurde), stringValue nehmen
    local s = safeString(src)
    -- Falls ETHOS "00:05:12" liefert, führendes "00:" abschneiden
    if #s == 8 and string.sub(s, 1, 3) == "00:" then
        return string.sub(s, 4, 8)
    end
    return s
end

local function safeNumber(src)
    if not src then return 0 end
    local ok, res = pcall(function() return src:value() end)
    if ok and type(res) == "number" then return res end
    return 0
end

local function drawFastTile(x, y, w, h, side, label, valStr, accentRgb)
    local cBg     = lcd.RGB(28, 34, 44)
    local cBorder = lcd.RGB(85, 98, 118)
    local cAccent = lcd.RGB(accentRgb[1], accentRgb[2], accentRgb[3])

    lcd.color(cBg)
    lcd.drawFilledRectangle(x, y, w, h)
    lcd.color(cBorder)
    lcd.drawRectangle(x, y, w, h)

    lcd.color(cAccent)
    if side == "left" then
        lcd.drawFilledRectangle(x, y + 1, 6, h - 2)
    else
        lcd.drawFilledRectangle(x + w - 6, y + 1, 6, h - 2)
    end

    local textPad = 14
    lcd.font(FONT_XS)
    lcd.color(lcd.RGB(185, 200, 220))
    if side == "left" then
        lcd.drawText(x + textPad, y + 7, tostring(label or ""), LEFT)
    else
        lcd.drawText(x + w - textPad, y + 7, tostring(label or ""), RIGHT)
    end

    lcd.font(FONT_L_BOLD)
    lcd.color(lcd.RGB(255, 255, 255))
    if side == "left" then
        lcd.drawText(x + textPad, y + 30, valStr, LEFT)
    else
        lcd.drawText(x + w - textPad, y + 30, valStr, RIGHT)
    end
end

local function drawVdoGauge(cx, cy, radius, rpm, maxRpm, lcdText)
    local cAccent = lcd.RGB(35, 135, 225)
    local cGreen  = lcd.RGB(45, 195, 105)
    local cAmber  = lcd.RGB(255, 185, 30)
    local cRed    = lcd.RGB(235, 50, 50)

    lcd.color(lcd.RGB(130, 140, 155))
    lcd.drawFilledCircle(cx, cy, radius)
    lcd.color(lcd.RGB(55, 62, 72))
    lcd.drawFilledCircle(cx, cy, radius - 5)
    lcd.color(cAccent)
    lcd.drawCircle(cx, cy, radius - 9)
    lcd.color(lcd.RGB(18, 22, 28))
    lcd.drawFilledCircle(cx, cy, radius - 11)

    local startDeg, sweepDeg = 150, 240
    for s = 0, 29 do
        local f1, f2 = s / 30, (s + 1) / 30
        local a1, a2 = math.rad(startDeg + f1 * sweepDeg), math.rad(startDeg + f2 * sweepDeg)
        lcd.color(f1 < 0.65 and cGreen or (f1 < 0.82 and cAmber or cRed))
        for rOff = 16, 19, 2 do
            local rArc = radius - rOff
            lcd.drawLine(cx + math.cos(a1) * rArc, cy + math.sin(a1) * rArc, cx + math.cos(a2) * rArc, cy + math.sin(a2) * rArc)
        end
    end

    local safeMax = (type(maxRpm) == "number" and maxRpm >= 1000) and maxRpm or 7000
    local majorSteps = math.max(1, math.floor(safeMax / 1000))
    local totalSubSteps = majorSteps * 5

    for i = 0, totalSubSteps do
        local frac = i / totalSubSteps
        local angle = math.rad(startDeg + frac * sweepDeg)
        local isMajor = (i % 5 == 0)
        local rOuter = radius - 22
        local rInner = isMajor and (radius - 39) or (radius - 30)
        lcd.color(frac >= 0.82 and cRed or (frac >= 0.65 and cAmber or lcd.RGB(240, 245, 250)))
        lcd.drawLine(cx + math.cos(angle) * rInner, cy + math.sin(angle) * rInner, cx + math.cos(angle) * rOuter, cy + math.sin(angle) * rOuter)

        if isMajor then
            local rText = radius - 58
            local val = math.floor(((frac * safeMax) / 100) + 0.5)
            lcd.font(FONT_S_BOLD)
            lcd.color(lcd.RGB(250, 250, 250))
            lcd.drawText(cx + math.cos(angle) * rText, cy + math.sin(angle) * rText - 9, tostring(val), CENTERED)
        end
    end

    lcd.font(FONT_S_BOLD)
    lcd.color(lcd.RGB(255, 195, 50))
    lcd.drawText(cx, cy - 68, "VDO", CENTERED)
    lcd.font(FONT_XS)
    lcd.color(lcd.RGB(145, 160, 180))
    lcd.drawText(cx, cy - 48, "RPM x 10", CENTERED)

    -- Kompaktes LCD-Fenster passend für MM:SS (z.B. 59:59)
    local boxW, boxH = 116, 38
    local boxX, boxY = cx - boxW / 2, cy + 56
    lcd.color(lcd.RGB(10, 15, 22))
    lcd.drawFilledRectangle(boxX, boxY, boxW, boxH)
    lcd.color(lcd.RGB(50, 145, 230))
    lcd.drawRectangle(boxX, boxY, boxW, boxH)
    lcd.font(FONT_L_BOLD)
    lcd.color(lcd.RGB(255, 200, 45))
    lcd.drawText(cx, boxY + 5, tostring(lcdText or "00:00"), CENTERED)

    local clamped = math.max(0, math.min(rpm, safeMax))
    local nAng = math.rad(startDeg + (clamped / safeMax) * sweepDeg)
    local tipX, tipY = cx + math.cos(nAng) * (radius - 26), cy + math.sin(nAng) * (radius - 26)
    local tailX, tailY = cx - math.cos(nAng) * 28, cy - math.sin(nAng) * 28
    local pAng = nAng + math.pi / 2
    local p1x, p1y = cx + math.cos(pAng) * 5, cy + math.sin(pAng) * 5
    local p2x, p2y = cx - math.cos(pAng) * 5, cy - math.sin(pAng) * 5

    lcd.color(lcd.RGB(255, 70, 25))
    lcd.drawFilledTriangle(tipX, tipY, p1x, p1y, p2x, p2y)
    lcd.drawFilledTriangle(tailX, tailY, p1x, p1y, p2x, p2y)
    lcd.color(lcd.RGB(35, 40, 48))
    lcd.drawFilledCircle(cx, cy, 18)
    lcd.color(cAccent)
    lcd.drawCircle(cx, cy, 18)
end

local function paint(widget)
    local w, h = lcd.getWindowSize()
    local bgCol = lcd.RGB(12, 15, 20)
    lcd.color(bgCol)
    lcd.drawFilledRectangle(0, 0, w, h)

    local cx, cy = math.floor(w / 2), math.floor(h / 2)
    local r = math.floor(math.min(w, h) * 0.44)
    local m, g = 8, 8
    local tH = math.floor((h - 2 * m - 3 * g) / 4)
    local tW = cx - m

    for i = 1, 4 do
        local ty = m + (i - 1) * (tH + g)
        local t = widget.tiles[i]
        drawFastTile(m, ty, tW, tH, "left", t.label, safeString(t.src), t.color)
    end

    for i = 5, 8 do
        local ty = m + (i - 5) * (tH + g)
        local t = widget.tiles[i]
        drawFastTile(cx, ty, tW, tH, "right", t.label, safeString(t.src), t.color)
    end

    lcd.color(bgCol)
    lcd.drawFilledCircle(cx, cy, r + 10)

    local lcdText = formatLcdTimer(widget.lcdSource)
    drawVdoGauge(cx, cy, r, safeNumber(widget.rpmSource), widget.maxRpm, lcdText)
end

local function wakeup(widget)
    lcd.invalidate()
end

local function configure(widget)
    local line = form.addLine("Drehzahl Sensor (Zeiger)")
    form.addSourceField(line, nil, function() return widget.rpmSource end, function(val) widget.rpmSource = val end)

    line = form.addLine("LCD-Anzeige (Timer / Quelle)")
    form.addSourceField(line, nil, function() return widget.lcdSource end, function(val) widget.lcdSource = val end)

    line = form.addLine("Max. Drehzahl (RPM)")
    local field = form.addNumberField(line, nil, 1000, 150000, function() return widget.maxRpm end, function(val) widget.maxRpm = val end)
    field:step(500)

    for i = 1, 8 do
        local sideName = (i <= 4) and ("Links " .. i) or ("Rechts " .. (i - 4))
        line = form.addLine("Kachel " .. sideName .. " Name")
        form.addTextField(line, nil, function() return widget.tiles[i].label end, function(val) widget.tiles[i].label = val end)
        line = form.addLine("Kachel " .. sideName .. " Sensor")
        form.addSourceField(line, nil, function() return widget.tiles[i].src end, function(val) widget.tiles[i].src = val end)
    end
end

local function read(widget)
    widget.rpmSource = storage.read("rpmSource")
    widget.lcdSource = storage.read("lcdSource") or system.getSource({ category = CATEGORY_TIMER, member = 0 })
    widget.maxRpm = storage.read("maxRpm") or 7000
    for i = 1, 8 do
        local lbl = storage.read("lbl" .. i)
        if lbl then widget.tiles[i].label = lbl end
        widget.tiles[i].src = storage.read("src" .. i)
    end
end

local function write(widget)
    storage.write("rpmSource", widget.rpmSource)
    storage.write("lcdSource", widget.lcdSource)
    storage.write("maxRpm", widget.maxRpm)
    for i = 1, 8 do
        storage.write("lbl" .. i, widget.tiles[i].label)
        storage.write("src" .. i, widget.tiles[i].src)
    end
end

local function init()
    system.registerWidget({ key = "vdooxs", name = name, create = create, paint = paint, wakeup = wakeup, configure = configure, read = read, write = write })
end

return { init = init }
