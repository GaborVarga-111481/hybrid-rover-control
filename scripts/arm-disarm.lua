-- Toggle vehicle arming state when RC channel 6 is held high for HOLD_TIME_MS milliseconds.

local RC_CHANNEL = 6
local HIGH_PWM = 1800
local RELEASE_PWM = 1700
local HOLD_TIME_MS = 1000
local RELEASE_TIME_MS = 300
local UPDATE_MS = 50

local MAV_SEVERITY_WARNING = 4
local MAV_SEVERITY_INFO = 6

local high_start_ms
local low_start_ms
local press_consumed = false

local function toggle_arm_state()
    local ok

    if arming:is_armed() then
        ok = arming:disarm()
        if ok then
            gcs:send_text(MAV_SEVERITY_INFO, "RC6: disarmed")
        else
            gcs:send_text(MAV_SEVERITY_WARNING, "RC6: disarm failed")
        end
    else
        ok = arming:arm()
        if ok then
            gcs:send_text(MAV_SEVERITY_INFO, "RC6: armed")
        else
            gcs:send_text(MAV_SEVERITY_WARNING, "RC6: arm failed")
        end
    end
end

function update()
    local pwm = rc:get_pwm(RC_CHANNEL)
    local now_ms = millis()

    if pwm == nil or not rc:has_valid_input() then
        high_start_ms = nil
        low_start_ms = nil
        return update, UPDATE_MS
    end

    if pwm < RELEASE_PWM then
        high_start_ms = nil
        if low_start_ms == nil then
            low_start_ms = now_ms
        elseif now_ms - low_start_ms >= RELEASE_TIME_MS then
            press_consumed = false
        end
        return update, UPDATE_MS
    end

    if pwm < HIGH_PWM then
        high_start_ms = nil
        low_start_ms = nil
        return update, UPDATE_MS
    end

    low_start_ms = nil

    if press_consumed then
        return update, UPDATE_MS
    end

    if high_start_ms == nil then
        high_start_ms = now_ms
        return update, UPDATE_MS
    end

    if now_ms - high_start_ms >= HOLD_TIME_MS then
        toggle_arm_state()
        press_consumed = true
        high_start_ms = nil
    end

    return update, UPDATE_MS
end

return update()
