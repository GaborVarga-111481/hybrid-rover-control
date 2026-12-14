-- EdgeTX widget for the RadioMaster TX15.
-- Install on the radio SD card as:
--   /WIDGETS/ELRSHB/main.lua
--
-- This widget decodes the FC-side custom appids:
--   0x500E -> HBRK
--   0x500F -> MTRTMP
--   0x5010 -> GPSOK
--   0x5011 -> LCTRL
--   0x5012 -> ARMED
--   0x5013 -> BATTMV

local APPID_HANDBRAKE = 0x500E
local APPID_MOTOR_TEMP = 0x500F
local APPID_GPS_OK = 0x5010
local APPID_LOCAL_CONTROL = 0x5011
local APPID_ARMED = 0x5012
local APPID_BATTERY_MV = 0x5013
local FRAME_ID_DATA = 0x10
local CRSF_AP_CUSTOM_TELEM = 0x80
local CRSF_AP_CUSTOM_TELEM_LEGACY = 0x7F
local CRSF_PASSTHROUGH_SINGLE = 0xF0
local CRSF_PASSTHROUGH_MULTI = 0xF2
local FLIGHT_MODE_FIELD = "FM"
local FLIGHT_MODE_FIELD_ID = 0x0021
local DEFAULT_BATT_LOW_DV = 540
local DEFAULT_BATT_HIGH_DV = 670

local name = "ELRS HB"
local options = {
    { "BattLow", VALUE, 0, 1000, DEFAULT_BATT_LOW_DV },
    { "BattHigh", VALUE, 0, 1000, DEFAULT_BATT_HIGH_DV },
}

local shared_state = {
    handbrake = nil,
    motor_temp_cdeg = nil,
    battery_mv = nil,
    gps_ok = nil,
    local_control = nil,
    armed = nil,
    flight_mode_raw = nil,
    flight_mode = nil,
    last_flight_mode_update = 0,
    last_update = 0,
    last_packet = 0,
    last_sensor_id = nil,
    last_frame_id = nil,
    last_data_id = nil,
    last_value = nil,
    last_source = "---",
    packet_count = 0,
    matched_count = 0,
    refresh_count = 0,
    api_missing = false,
}

local function signed_int32(value)
    if value == nil then
        return nil
    end
    if value >= 0x80000000 then
        return value - 0x100000000
    end
    return value
end

local function byte_at(packet, idx)
    return packet[idx] or 0
end

local function le16(packet, idx)
    return byte_at(packet, idx) + byte_at(packet, idx + 1) * 256
end

local function le32(packet, idx)
    return byte_at(packet, idx) + byte_at(packet, idx + 1) * 256 + byte_at(packet, idx + 2) * 65536 + byte_at(packet, idx + 3) * 16777216
end

local function process_packet(source, sensor_id, frame_id, data_id, value)
    shared_state.packet_count = shared_state.packet_count + 1
    shared_state.last_packet = getTime()
    shared_state.last_sensor_id = sensor_id
    shared_state.last_frame_id = frame_id
    shared_state.last_data_id = data_id
    shared_state.last_value = value
    shared_state.last_source = source

    if frame_id == FRAME_ID_DATA then
        if data_id == APPID_HANDBRAKE then
            shared_state.handbrake = (value ~= 0)
            shared_state.last_update = getTime()
            shared_state.matched_count = shared_state.matched_count + 1
        elseif data_id == APPID_MOTOR_TEMP then
            shared_state.motor_temp_cdeg = signed_int32(value)
            shared_state.last_update = getTime()
            shared_state.matched_count = shared_state.matched_count + 1
        elseif data_id == APPID_GPS_OK then
            shared_state.gps_ok = (value ~= 0)
            shared_state.last_update = getTime()
            shared_state.matched_count = shared_state.matched_count + 1
        elseif data_id == APPID_LOCAL_CONTROL then
            shared_state.local_control = (value ~= 0)
            shared_state.last_update = getTime()
            shared_state.matched_count = shared_state.matched_count + 1
        elseif data_id == APPID_ARMED then
            shared_state.armed = (value ~= 0)
            shared_state.last_update = getTime()
            shared_state.matched_count = shared_state.matched_count + 1
        elseif data_id == APPID_BATTERY_MV then
            shared_state.battery_mv = value
            shared_state.last_update = getTime()
            shared_state.matched_count = shared_state.matched_count + 1
        end
    end
end

local function read_flight_mode_field()
    if getValue == nil then
        return nil
    end

    local ok, value = pcall(getValue, FLIGHT_MODE_FIELD)
    if ok and value ~= nil and value ~= "" then
        return value
    end

    ok, value = pcall(getValue, FLIGHT_MODE_FIELD_ID)
    if ok and value ~= nil and value ~= "" then
        return value
    end

    return nil
end

local function clean_flight_mode_text(value)
    local text = tostring(value or "")
    text = string.gsub(text, "%z", "")
    text = string.gsub(text, "^%s+", "")
    text = string.gsub(text, "%s+$", "")

    local disarmed = false
    if string.sub(text, -1) == "*" then
        disarmed = true
        text = string.sub(text, 1, -2)
        text = string.gsub(text, "%s+$", "")
    end

    return text, disarmed
end

local function normalize_flight_mode(value)
    if type(value) == "number" then
        local rover_modes = {
            [0] = "MANU",
            [1] = "ACRO",
            [3] = "STER",
            [4] = "HOLD",
            [5] = "LOIT",
            [6] = "FOLL",
            [7] = "SMPL",
            [8] = "DOCK",
            [9] = "CIRC",
            [10] = "AUTO",
            [11] = "RTL",
            [12] = "SRTL",
            [15] = "GUID",
            [16] = "INIT",
        }
        return rover_modes[value] or tostring(value), false
    end

    return clean_flight_mode_text(value)
end

local function poll_flight_mode()
    local value = read_flight_mode_field()
    if value == nil then
        return
    end

    local mode, disarmed = normalize_flight_mode(value)
    if mode == nil or mode == "" then
        return
    end

    shared_state.flight_mode_raw = value
    shared_state.flight_mode = mode
    shared_state.last_flight_mode_update = getTime()
    if disarmed then
        shared_state.armed = false
    end
end

local function poll_crsf_packets()
    if crossfireTelemetryPop == nil then
        return
    end

    for _ = 1, 10 do
        local command, packet = crossfireTelemetryPop()
        if command == nil then
            return
        end

        if command == CRSF_AP_CUSTOM_TELEM or command == CRSF_AP_CUSTOM_TELEM_LEGACY then
            local subtype = byte_at(packet, 1)
            if subtype == CRSF_PASSTHROUGH_SINGLE then
                process_packet("crsf", 0, FRAME_ID_DATA, le16(packet, 2), le32(packet, 4))
            elseif subtype == CRSF_PASSTHROUGH_MULTI then
                local count = byte_at(packet, 2)
                local offset = 3
                for _ = 1, count do
                    process_packet("crsf", 0, FRAME_ID_DATA, le16(packet, offset), le32(packet, offset + 2))
                    offset = offset + 6
                end
            else
                process_packet("crsf", 0, command, subtype or 0, 0)
            end
        else
            process_packet("crsf", 0, command, 0, 0)
        end
    end
end

local function poll_packets()

    shared_state.api_missing = (crossfireTelemetryPop == nil and sportTelemetryPop == nil)
    poll_flight_mode()

    if sportTelemetryPop == nil then
        poll_crsf_packets()
        return
    end

    poll_crsf_packets()

    for _ = 1, 20 do
        local sensor_id, frame_id, data_id, value = sportTelemetryPop()
        if sensor_id == nil then
            return
        end

        process_packet("sport", sensor_id, frame_id, data_id, value)
    end
end

local function handbrake_text()
    if shared_state.handbrake == nil then
        return "---"
    end
    return shared_state.handbrake and "ON" or "OFF"
end

local function local_control_text()
    if shared_state.local_control == nil then
        return "---"
    end
    return shared_state.local_control and "ON" or "OFF"
end

local function motor_temp_text()
    if shared_state.motor_temp_cdeg == nil then
        return "---"
    end
    return string.format("%.1fC", shared_state.motor_temp_cdeg / 100.0)
end

local function option_value(widget, option_name, default)
    if widget ~= nil and widget.options ~= nil and widget.options[option_name] ~= nil then
        return widget.options[option_name]
    end
    return default
end

local function battery_pct(widget)
    if shared_state.battery_mv == nil then
        return nil
    end

    local low_dv = option_value(widget, "BattLow", DEFAULT_BATT_LOW_DV)
    local high_dv = option_value(widget, "BattHigh", DEFAULT_BATT_HIGH_DV)
    if high_dv <= low_dv then
        low_dv = DEFAULT_BATT_LOW_DV
        high_dv = DEFAULT_BATT_HIGH_DV
    end

    local pct = ((shared_state.battery_mv / 100.0) - low_dv) * 100.0 / (high_dv - low_dv)
    if pct > 100 then
        return 100
    end
    if pct < 0 then
        return 0
    end
    return pct
end

local function battery_text(widget)
    local pct = battery_pct(widget)
    if pct == nil then
        return "---"
    end
    return string.format("%d%%", math.floor(pct + 0.5))
end

local function gps_text()
    if shared_state.gps_ok == nil then
        return "NO GPS"
    end
    return shared_state.gps_ok and "GPS OK" or "NO GPS"
end

local function gps_color()
    if shared_state.gps_ok then
        return lcd.RGB ~= nil and lcd.RGB(0, 170, 0) or GREEN or 0
    end
    return lcd.RGB ~= nil and lcd.RGB(220, 0, 0) or RED or 0
end

local function rgb_color(red, green, blue, fallback)
    return lcd.RGB ~= nil and lcd.RGB(red, green, blue) or fallback or 0
end

local function bool_color(value)
    if value == nil then
        return lcd.RGB ~= nil and lcd.RGB(210, 210, 210) or 0
    end
    if value then
        return lcd.RGB ~= nil and lcd.RGB(0, 170, 0) or GREEN or 0
    end
    return lcd.RGB ~= nil and lcd.RGB(220, 0, 0) or RED or 0
end

local function flight_mode_details()
    local mode = shared_state.flight_mode
    if mode == nil then
        return "---", bool_color(nil)
    end

    local upper_mode = string.upper(mode)
    if upper_mode == "HOLD" then
        return "Hold", rgb_color(220, 0, 0, RED)
    elseif upper_mode == "MANU" or upper_mode == "MANUAL" then
        return "Manual", rgb_color(0, 170, 0, GREEN)
    elseif upper_mode == "SRTL" or upper_mode == "SMART RTL" or upper_mode == "SMARTRTL" then
        return "SmartRTL", rgb_color(0, 90, 230, BLUE)
    end

    return mode, 0
end

local function armed_text()
    if shared_state.armed == nil then
        return "---"
    end
    return shared_state.armed and "ARMED" or "DISARMED"
end

local function armed_color()
    if shared_state.armed == nil then
        return bool_color(nil)
    end
    return shared_state.armed and rgb_color(0, 170, 0, GREEN) or rgb_color(220, 0, 0, RED)
end

local function text_flag(value)
    return value or 0
end

local function big_flag()
    return text_flag(DBLSIZE) + text_flag(BOLD)
end

local function mid_flag()
    return text_flag(MIDSIZE) + text_flag(BOLD)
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

local function draw_metric(x, y, label, value, color)
    lcd.drawText(x, y, label)
    draw_text(x, y + 14, value, color, mid_flag())
end

local function draw_metric_compact(x, y, label, value, color)
    lcd.drawText(x, y, label)
    draw_text(x, y + 13, value, color, text_flag(BOLD))
end

local function draw_help_hint(x, y, h)
    if h < 118 then
        return
    end
    draw_text(x + 4, y + h - 22, "Swipe to the left or press 'Page>' for help -->", bool_color(nil), 0)
end

local function draw_mode_row(x, y, width, compact)
    local mode_text, mode_color = flight_mode_details()
    lcd.drawText(x, y, "Control Mode")

    local value_y = y + (compact and 13 or 14)
    draw_text(x, value_y, mode_text, mode_color, compact and text_flag(BOLD) or mid_flag())
    draw_text(x + math.floor(width * 0.52), value_y, armed_text(), armed_color(), text_flag(BOLD))
end

local function stale()
    return shared_state.last_update == 0 or (getTime() - shared_state.last_update) > 300
end

local function draw_gps_status(x, y, large)
    local label = gps_text()
    local color = gps_color()
    if stale() then
        label = "NO GPS"
        color = bool_color(false)
    end
    draw_text(x, y, label, color, large and big_flag() or mid_flag())
end

local function draw_widget(widget)
    local x = widget.zone.x
    local y = widget.zone.y
    local w = widget.zone.w
    local h = widget.zone.h

    if w >= 180 and h >= 100 then
        lcd.drawText(x + 4, y + 2, "Rover")
        draw_gps_status(x + 4, y + 20, false)

        local col_w = math.floor((w - 12) / 2)
        local top = y + 66

        -- First row: Local Control + Handbrake
        draw_metric(x + 4, top, "Local Control", local_control_text(), bool_color(shared_state.local_control))
        draw_metric(x + 4 + col_w, top, "Handbrake", handbrake_text(), bool_color(shared_state.handbrake))

        -- Middle row: flight mode / armed
        if h >= 128 then
            draw_mode_row(x + 4, top + 40, w - 8, true)
        end

        -- Bottom row: Motor Temp + Battery
        if h >= 190 then
            draw_metric(x + 4, top + 80, "Motor Temp", motor_temp_text(), 0)
            draw_metric(x + 4 + col_w, top + 80, "Battery", battery_text(widget), 0)
        end

        draw_help_hint(x, y, h)
        return
    end

    draw_gps_status(x + 2, y + 2, false)

    -- Compact layout: first row Local Control + Handbrake
    draw_metric_compact(x + 2, y + 34, "Local Control", local_control_text(), bool_color(shared_state.local_control))
    if h >= 58 then
        draw_metric_compact(x + math.floor(w / 2), y + 34, "Handbrake", handbrake_text(), bool_color(shared_state.handbrake))
    end

    if h >= 86 then
        draw_mode_row(x + 2, y + 62, w - 4, true)
    end

    -- Compact bottom row: Motor Temp + Battery
    if h >= 142 then
        draw_metric_compact(x + 2, y + 90, "Motor Temp", motor_temp_text(), 0)
        draw_metric_compact(x + math.floor(w / 2), y + 90, "Battery", battery_text(widget), 0)
    end

    draw_help_hint(x, y, h)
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

local function background(widget)
    poll_packets()
end

local function refresh(widget, event, touch_state)
    shared_state.refresh_count = shared_state.refresh_count + 1
    poll_packets()
    draw_widget(widget)
end

return {
    name = name,
    options = options,
    create = create,
    update = update,
    refresh = refresh,
    background = background
}
