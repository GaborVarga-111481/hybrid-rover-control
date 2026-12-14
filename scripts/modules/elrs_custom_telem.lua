-- Helper for publishing custom ELRS/CRSF passthrough telemetry from Lua.
-- Intended to be called from a user script running on the FC SD card.

local elrs_custom_telem = {}
elrs_custom_telem.__index = elrs_custom_telem

elrs_custom_telem.SENSOR_ID = 0x71
elrs_custom_telem.SPORT_DATA_FRAME = 0x10
elrs_custom_telem.APPID_HANDBRAKE = 0x500E
elrs_custom_telem.APPID_MOTOR_TEMP = 0x500F
elrs_custom_telem.APPID_GPS_OK = 0x5010
elrs_custom_telem.APPID_LOCAL_CONTROL = 0x5011
elrs_custom_telem.APPID_ARMED = 0x5012
elrs_custom_telem.APPID_BATTERY_MV = 0x5013
elrs_custom_telem.NEXT_CUSTOM_APPID = 0x5014
elrs_custom_telem.LOOP_TIME_MS = 100
elrs_custom_telem.ESC_INDEX = 0
elrs_custom_telem.MAV_SEVERITY_WARNING = 0
elrs_custom_telem.MAV_SEVERITY_INFO = 0

if gcs ~= nil then
    gcs:send_text(elrs_custom_telem.MAV_SEVERITY_INFO, "ELRS custom telem module loaded")
end

local function clamp_to_int32(value)
    if value > 2147483647 then
        return 2147483647
    end
    if value < -2147483648 then
        return -2147483648
    end
    return value
end

local function round_to_int(value)
    if value >= 0 then
        return math.floor(value + 0.5)
    end
    return math.ceil(value - 0.5)
end

local function normalize_handbrake(value)
    if value == nil then
        return 0
    end
    if type(value) == "boolean" then
        return value and 1 or 0
    end
    return value ~= 0 and 1 or 0
end

local function normalize_cdeg(temp_cdeg)
    return clamp_to_int32(round_to_int(temp_cdeg))
end

local function normalize_mv(voltage_v)
    return clamp_to_int32(round_to_int(voltage_v * 1000))
end

local function resolve_esc_status()
    if esc_telem == nil then
        return nil, nil
    end

    local voltage_v = esc_telem:get_voltage(elrs_custom_telem.ESC_INDEX)
    local temp_cdeg = esc_telem:get_temperature(elrs_custom_telem.ESC_INDEX)

    return voltage_v, temp_cdeg
end

function elrs_custom_telem.new()
    return setmetatable({
        _next_appid = elrs_custom_telem.APPID_HANDBRAKE,
        _pending = nil,
        _handbrake = 0,
        _motor_temp_cdeg = nil,
        _gps_ok = 0,
        _local_control = 0,
        _armed = 0,
        _esc_motor_temp_cdeg = nil,
        _esc_motor_temp_pending = false,
        _battery_mv = nil,
        _battery_mv_pending = false,
        _sport_waiting_reported = false,
        _push_reported = false,
    }, elrs_custom_telem)
end

function elrs_custom_telem:get_loop_time_ms()
    return elrs_custom_telem.LOOP_TIME_MS
end

function elrs_custom_telem:set_handbrake(value)
    self._handbrake = normalize_handbrake(value)
end

function elrs_custom_telem:set_motor_temp_cdeg(value)
    if value == nil then
        self._motor_temp_cdeg = nil
        return
    end
    self._motor_temp_cdeg = normalize_cdeg(value)
end

function elrs_custom_telem:set_motor_temp_c(value)
    if value == nil then
        self._motor_temp_cdeg = nil
        return
    end
    self._motor_temp_cdeg = normalize_cdeg(value * 100)
end

function elrs_custom_telem:set_gps_ok(value)
    if value == nil then
        self._gps_ok = 0
        return
    end
    if type(value) == "boolean" then
        self._gps_ok = value and 1 or 0
        return
    end
    self._gps_ok = value ~= 0 and 1 or 0
end

function elrs_custom_telem:set_local_control(value)
    if value == nil then
        self._local_control = 0
        return
    end
    if type(value) == "boolean" then
        self._local_control = value and 1 or 0
        return
    end
    self._local_control = value ~= 0 and 1 or 0
end

function elrs_custom_telem:set_armed(value)
    if value == nil then
        self._armed = 0
        return
    end
    if type(value) == "boolean" then
        self._armed = value and 1 or 0
        return
    end
    self._armed = value ~= 0 and 1 or 0
end

function elrs_custom_telem:set_battery_voltage_v(value)
    if value == nil then
        self._battery_mv = nil
        self._battery_mv_pending = false
        return
    end
    self._battery_mv = normalize_mv(value)
    self._battery_mv_pending = true
end

function elrs_custom_telem:set_state(handbrake, motor_temp_cdeg)
    self:set_handbrake(handbrake)
    self:set_motor_temp_cdeg(motor_temp_cdeg)
end

function elrs_custom_telem:clear_motor_temp()
    self._motor_temp_cdeg = nil
end

function elrs_custom_telem:_resolve_motor_temp_cdeg()
    if self._motor_temp_cdeg ~= nil then
        return self._motor_temp_cdeg
    end
    return self._esc_motor_temp_cdeg
end

function elrs_custom_telem:_sample_esc_status()
    local voltage_v, temp_cdeg = resolve_esc_status()

    if voltage_v ~= nil then
        self._battery_mv = normalize_mv(voltage_v)
        self._battery_mv_pending = true
    end

    if temp_cdeg ~= nil then
        self._esc_motor_temp_cdeg = normalize_cdeg(temp_cdeg)
        self._esc_motor_temp_pending = true
    end
end

function elrs_custom_telem:_mark_packet_sent(appid)
    if appid == elrs_custom_telem.APPID_BATTERY_MV then
        self._battery_mv_pending = false
    elseif appid == elrs_custom_telem.APPID_MOTOR_TEMP and self._motor_temp_cdeg == nil then
        self._esc_motor_temp_pending = false
    end
end

function elrs_custom_telem:_get_next_packet()
    for _ = 1, 6 do
        if self._next_appid == elrs_custom_telem.APPID_HANDBRAKE then
            self._next_appid = elrs_custom_telem.APPID_MOTOR_TEMP
            if self._handbrake ~= nil then
                return elrs_custom_telem.APPID_HANDBRAKE, self._handbrake
            end
        elseif self._next_appid == elrs_custom_telem.APPID_MOTOR_TEMP then
            self._next_appid = elrs_custom_telem.APPID_GPS_OK
            local motor_temp_cdeg = self:_resolve_motor_temp_cdeg()
            if motor_temp_cdeg ~= nil and (self._motor_temp_cdeg ~= nil or self._esc_motor_temp_pending) then
                return elrs_custom_telem.APPID_MOTOR_TEMP, motor_temp_cdeg
            end
        elseif self._next_appid == elrs_custom_telem.APPID_GPS_OK then
            self._next_appid = elrs_custom_telem.APPID_LOCAL_CONTROL
            if self._gps_ok ~= nil then
                return elrs_custom_telem.APPID_GPS_OK, self._gps_ok
            end
        elseif self._next_appid == elrs_custom_telem.APPID_LOCAL_CONTROL then
            self._next_appid = elrs_custom_telem.APPID_ARMED
            if self._local_control ~= nil then
                return elrs_custom_telem.APPID_LOCAL_CONTROL, self._local_control
            end
        elseif self._next_appid == elrs_custom_telem.APPID_ARMED then
            self._next_appid = elrs_custom_telem.APPID_BATTERY_MV
            if self._armed ~= nil then
                return elrs_custom_telem.APPID_ARMED, self._armed
            end
        else
            self._next_appid = elrs_custom_telem.APPID_HANDBRAKE
            if self._battery_mv ~= nil and self._battery_mv_pending then
                return elrs_custom_telem.APPID_BATTERY_MV, self._battery_mv
            end
        end
    end

    return nil, nil
end

function elrs_custom_telem:_push_packet(appid, data)
    local ok, pushed = pcall(function()
        return frsky_sport:sport_telemetry_push(
            elrs_custom_telem.SENSOR_ID,
            elrs_custom_telem.SPORT_DATA_FRAME,
            appid,
            data)
    end)

    if not ok then
        if gcs ~= nil and not self._sport_waiting_reported then
            gcs:send_text(elrs_custom_telem.MAV_SEVERITY_WARNING, "ELRS telem waiting for CRSF passthrough")
        end
        self._sport_waiting_reported = true
        return false
    end

    if self._sport_waiting_reported and gcs ~= nil then
        gcs:send_text(elrs_custom_telem.MAV_SEVERITY_INFO, "ELRS telem active")
    end
    self._sport_waiting_reported = false

    if pushed and not self._push_reported and gcs ~= nil then
        gcs:send_text(elrs_custom_telem.MAV_SEVERITY_INFO, "ELRS telem packet queued")
    end
    self._push_reported = self._push_reported or pushed

    return pushed
end

function elrs_custom_telem:update()
    self:_sample_esc_status()

    local appid = nil
    local data = nil

    if self._pending ~= nil then
        appid = self._pending.appid
        data = self._pending.data
    else
        appid, data = self:_get_next_packet()
        if appid == nil then
            return false
        end
    end

    if self:_push_packet(appid, data) then
        self._pending = nil
        self:_mark_packet_sent(appid)
        return true
    end

    self._pending = {
        appid = appid,
        data = data,
    }
    return false
end

function elrs_custom_telem:publish(handbrake, motor_temp_cdeg)
    self:set_state(handbrake, motor_temp_cdeg)
    return self:update()
end

return elrs_custom_telem
