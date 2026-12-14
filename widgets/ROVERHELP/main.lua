-- EdgeTX widget for color-screen radios such as the RadioMaster TX15.
-- Install on the radio SD card as:
--   /WIDGETS/ROVERHELP/main.lua

local name = "Rover Help"
local options = {}

local function rgb_color(red, green, blue, fallback)
    return lcd.RGB ~= nil and lcd.RGB(red, green, blue) or fallback or 0
end

local function text_flag(value)
    return value or 0
end

local function draw_text(x, y, text, color, flags)
    flags = flags or 0
    if lcd.setColor ~= nil and CUSTOM_COLOR ~= nil and color ~= nil and color ~= 0 then
        lcd.setColor(CUSTOM_COLOR, color)
        lcd.drawText(x, y, text, flags + CUSTOM_COLOR)
        return
    end
    lcd.drawText(x, y, text, flags + (color or 0))
end

local function create(zone, widget_options)
    return {
        zone = zone,
        options = widget_options,
    }
end

local function update(widget, widget_options)
    widget.options = widget_options
end

local function refresh(widget)
    local x = widget.zone.x
    local y = widget.zone.y
    local h = widget.zone.h
    local line_h = math.min(18, math.max(12, math.floor((h - 32) / 11)))
    local top = y + 8
    local left = x + 8

    if h < 150 then
        top = y + 4
        left = x + 4
    end

    local light = rgb_color(230, 230, 230, WHITE)
    local muted = rgb_color(190, 190, 190, 0)
    local red = rgb_color(230, 40, 40, RED)
    local green = rgb_color(40, 190, 60, GREEN)
    local blue = rgb_color(70, 130, 240, BLUE)
    local bold = text_flag(BOLD)
    local row = 0

    local function draw_row(text, color, flags)
        draw_text(left, top + row * line_h, text, color or light, flags or 0)
        row = row + 1
    end

    draw_row("Throttle / Brake - Left joystick")
    draw_row("Steering - Right Joystick")
    draw_row("Reverse - hold SF")
    draw_row("Arm / Disarm - Press Button 1 for 1 second")
    row = row + 1

    draw_row("Handbrake - SE")
    row = row + 1

    draw_row("Control modes:", light, bold)
    draw_row("Button 2 - HOLD", red, bold)
    draw_row("Button 3 - MANUAL", green, bold)
    draw_row("Button 4 - Go Home", blue, bold)

    if h >= 144 then
        draw_text(left, y + h - 22, "<-- Swipe to the right or press 'Page<' to go back", muted, 0)
    end
end

return {
    name = name,
    options = options,
    create = create,
    update = update,
    refresh = refresh
}
