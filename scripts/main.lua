---@diagnostic disable: need-check-nil

-- CAN joystick failsafe + ELRS custom telemetry
--
--  * Reads joystick / handbrake status frames from the Pi over CAN.
--  * Sends handbrake / go-home status back to the Pi.
--  * If there is no joystick AND no RC link for RC_LOSS_TRIGGER_S, switches to SmartRTL.
--  * Disarmed: while the vehicle is disarmed the handbrake is requested from the Pi
--    (the arm/disarm toggle on RC channel 6 is a separate script). go_home is never
--    sent for a disarmed vehicle.
--  * Hold: while the vehicle is in Hold the handbrake is requested from the Pi too.
--    The request follows the final mode of the tick, so it is never sent together
--    with go_home; when SmartRTL starts the request drops and go_home releases the
--    brake on the Pi.
--  * Handbrake: while a handbrake is engaged (RC latch button or the Pi's joystick
--    handbrake) the vehicle is put in Hold from every mode except MANUAL. That
--    includes SmartRTL however it was started (operator, ArduRover failsafe or this
--    script); this script also does not start SmartRTL while a handbrake is engaged.
--  * While the RC link is lost the RC latch button is ignored: the Pi gets no
--    handbrake request from it, and it does not block SmartRTL, so the vehicle
--    tries to go home. Only the Pi's own joystick handbrake can still block it.
--  * Joystick safety: while the on-board joystick is active the vehicle is forced
--    to Hold on every tick, whatever the mode (Auto and SmartRTL included), and it
--    stays in Hold after release until the RC operator selects another mode.
--    If the joystick took control while RC was lost, this script does not start
--    SmartRTL until RC returns. A hold that predates the RC loss does not block
--    the failsafe: ArduRover's or this script's SmartRTL may start, and nothing
--    puts the vehicle back to Hold.
--  * When the RC link returns the vehicle goes to Hold (not MANUAL); the RC
--    operator then selects the next mode.
--  * The handbrake logic never moves the vehicle out of MANUAL.
--  * Publishes status over ELRS/CRSF passthrough telemetry.

----------------------------------------------------------------------
-- Config
----------------------------------------------------------------------

local BUFFER_SIZE          = 5
local UPDATE_MS            = 300
local PI_STATUS_CAN_ID     = uint32_t(17)
local ARDU_STATUS_CAN_ID   = uint32_t(10)
local CAN_WRITE_TIMEOUT_US = 10000

local RC_LOSS_TRIGGER_S    = 2.0    -- no joystick + no RC for this long -> SmartRTL
local PI_STATUS_TIMEOUT_MS = 1000   -- a joystick flag older than this is treated as stale
local BRAKE_ECHO_MS        = 2500   -- the Pi's brake report is ignored for this long after our
                                    -- last handbrake request (its echo, incl. brake release time)

local MODE_MANUAL   = 0
local MODE_HOLD     = 4
local MODE_SMARTRTL = 12

local CAN_FALSE = 0
local CAN_TRUE  = 255

local RC_HANDBRAKE_CHANNEL     = 9
local RC_HANDBRAKE_PRESS_PWM   = 1700
local RC_HANDBRAKE_RELEASE_PWM = 1000

local GPS_FALLBACK_INSTANCE = 0
local FS_EKF_THRESH_DEFAULT = 0.8

-- Every message is sent at this severity so it always shows up in the GCS.
local MAV_SEVERITY_EMERGENCY = 0

local function notify(text)
    gcs:send_text(MAV_SEVERITY_EMERGENCY, text)
end

----------------------------------------------------------------------
-- Setup
----------------------------------------------------------------------

notify("FAILSAFE and CUSTOM TELEMETRY script loading")

local elrs_telem = nil
local ok, elrs_custom_telem = pcall(require, "elrs_custom_telem")
if ok and elrs_custom_telem ~= nil then
    elrs_telem = elrs_custom_telem.new()
    notify("ELRS custom telem module loaded")
else
    notify("ELRS custom telem module not loaded")
end

local driver = CAN:get_device(BUFFER_SIZE)
if not driver then
    notify("No CAN scripting interface found (protocol 10)")
    return
end

-- Read once at startup; changing FS_EKF_THRESH later needs a script restart.
local fs_ekf_thresh = param:get("FS_EKF_THRESH") or FS_EKF_THRESH_DEFAULT

----------------------------------------------------------------------
-- State
----------------------------------------------------------------------

local pi_joystick_active   = false  -- Pi reports the joystick is in control
local last_joystick_msg_ms = nil    -- when we last got a valid joystick flag (nil = never)
local last_pi_handbrake    = nil    -- last handbrake value the Pi sent, to detect changes
local handbrake_state      = false  -- see read_pi_frames() / update_rc_handbrake() for who sets it
local rc_lost_s            = 0.0    -- counts update ticks (UPDATE_MS each), not wall-clock time,
                                    -- so a late scheduler stretches the nominal RC_LOSS_TRIGGER_S
local prev_rc_ok           = false
local prev_joystick_active = false
local joystick_hold        = false  -- the joystick took control -> vehicle is held in Hold until
                                    -- the RC operator selects another mode
local joystick_hold_pending = false -- joystick just took control, Hold not confirmed yet
local last_brake_request_ms = nil   -- when we last asked the Pi for the handbrake (RC latch,
                                    -- disarmed or Hold); the Pi echoes it back as its real brake state

----------------------------------------------------------------------
-- CAN helpers
----------------------------------------------------------------------

local function byte_to_bool(value)
    if value == CAN_TRUE then return true end
    if value == CAN_FALSE then return false end
    return nil  -- anything else is not a valid flag
end

local function bool_to_byte(value)
    return value and CAN_TRUE or CAN_FALSE
end

local function read_pi_frames(now)
    while true do
        local frame = driver:read_frame()
        if not frame then
            break
        end

        if frame:id() == PI_STATUS_CAN_ID then
            local joystick  = byte_to_bool(frame:data(0))
            local handbrake = byte_to_bool(frame:data(1))

            if joystick ~= nil then
                pi_joystick_active   = joystick
                last_joystick_msg_ms = now
            end

            -- The Pi's handbrake value only applies when it CHANGES, so the RC
            -- channel can override it in between (see update_rc_handbrake).
            if handbrake ~= nil and handbrake ~= last_pi_handbrake then
                last_pi_handbrake = handbrake
                handbrake_state   = handbrake
            end
        end
    end
end

local function send_status_to_pi(handbrake, go_home)
    local msg = CANFrame()
    msg:id(ARDU_STATUS_CAN_ID)
    msg:data(0, bool_to_byte(handbrake))
    msg:data(1, bool_to_byte(go_home))
    msg:dlc(2)
    driver:write_frame(msg, CAN_WRITE_TIMEOUT_US)
end

----------------------------------------------------------------------
-- Vehicle state helpers
----------------------------------------------------------------------

local function try_set_mode(mode, name)
    if vehicle:get_mode() ~= mode and vehicle:set_mode(mode) then
        notify("Switched to " .. name)
    end
end

local function gps_fix_ok()
    if gps:num_sensors() <= 0 then
        return false
    end

    local instance = gps:primary_sensor() or GPS_FALLBACK_INSTANCE
    local fix_type = gps:status(instance)
    return fix_type ~= nil and fix_type >= gps.GPS_OK_FIX_2D
end

local function over_thresh(variance)
    return variance >= fs_ekf_thresh
end

local function ekf_over_threshold()
    if fs_ekf_thresh <= 0.0 then
        return false
    end

    local vel_var, pos_var, _, mag_var = ahrs:get_variances()
    if vel_var == nil or pos_var == nil then
        return true
    end

    local optflow_ok = optical_flow ~= nil and optical_flow:healthy()

    -- Trips when the score reaches 2.
    local score = 0
    if mag_var ~= nil and over_thresh(mag_var:length()) then score = score + 1 end
    if over_thresh(vel_var) then score = score + 1 end
    if over_thresh(pos_var) then score = score + 1 end

    -- Velocity is scored a second time here (so velocity alone can reach 2).
    if not optflow_ok and vel_var >= 2.0 * fs_ekf_thresh then
        score = score + 2
    elseif over_thresh(vel_var) then
        score = score + 1
    end

    return score >= 2
end

-- True when the position estimate is good enough for SmartRTL to work.
local function smartrtl_position_ok()
    return gps_fix_ok()
        and ahrs:initialised() and ahrs:healthy()
        and ahrs:get_origin() ~= nil and ahrs:home_is_set()
        and ahrs:get_location() ~= nil
        and ahrs:get_relative_position_NED_origin() ~= nil
        and ahrs:get_velocity_NED() ~= nil
        and not vehicle:has_ekf_failsafed()
        and not ekf_over_threshold()
end

----------------------------------------------------------------------
-- Per-tick logic
----------------------------------------------------------------------

-- True while the Pi says the joystick is in control AND that message is recent.
local function joystick_in_use(now)
    return pi_joystick_active
        and last_joystick_msg_ms ~= nil
        and (now - last_joystick_msg_ms) <= PI_STATUS_TIMEOUT_MS
end

-- RC channel handbrake with hysteresis: press above PRESS_PWM, release at or
-- below RELEASE_PWM, hold the previous state in between.
local function update_rc_handbrake()
    local pwm = rc:get_pwm(RC_HANDBRAKE_CHANNEL)
    if pwm == nil then
        return
    end

    if pwm > RC_HANDBRAKE_PRESS_PWM then
        handbrake_state = true
    elseif pwm <= RC_HANDBRAKE_RELEASE_PWM then
        handbrake_state = false
    end
end

-- True when a handbrake is engaged: the RC latch button (handbrake_state, driven by
-- update_rc_handbrake() while the joystick is not in use, and forced false while RC is
-- lost) or the Pi's own handbrake flag from PI_STATUS (last_pi_handbrake).
-- The Pi reports its REAL brake state, which echoes our own request (RC latch, the
-- disarmed brake or the Hold brake). So the Pi flag is ignored for BRAKE_ECHO_MS after the
-- last request; otherwise arming, leaving Hold or releasing the latch would briefly look
-- like a brake engaged by someone else. It is also ignored while the Pi's frames are stale.
local function brake_engaged(now)
    local pi_fresh = last_joystick_msg_ms ~= nil
        and (now - last_joystick_msg_ms) <= PI_STATUS_TIMEOUT_MS
    local echo = last_brake_request_ms ~= nil
        and (now - last_brake_request_ms) <= BRAKE_ECHO_MS
    return handbrake_state or (pi_fresh and not echo and last_pi_handbrake == true)
end

-- Safety: while the on-board joystick is active the vehicle is forced to Hold on
-- every tick, whatever the mode (SmartRTL during an RC loss included). After the
-- joystick is released it stays in Hold until the RC operator selects another mode.
--  * RC link up: any mode other than Hold is taken to be the RC operator's choice
--    and ends the hold.
--  * RC link lost: a hold that was already in force when the link dropped is
--    cancelled, so the failsafe (ArduRover's or this script's) may start SmartRTL
--    and nothing puts the vehicle back to Hold. A hold started by the joystick
--    while the link is lost is kept: update_failsafe() will not start SmartRTL
--    again until the RC link returns.
local function update_joystick_hold(joystick_active, rc_ok)
    -- The RC link has just dropped: the failsafe takes over from any earlier hold.
    if prev_rc_ok and not rc_ok then
        joystick_hold         = false
        joystick_hold_pending = false
    end

    if joystick_active and not prev_joystick_active then
        joystick_hold         = true
        joystick_hold_pending = true
    end

    -- Blanket rule: while the joystick is active the mode is forced to Hold on every
    -- tick, whatever it was (Auto, SmartRTL, ...). Nothing can run under the joystick.
    if joystick_active then
        try_set_mode(MODE_HOLD, "Hold (joystick active)")
    end

    if not joystick_hold then
        return
    end

    if vehicle:get_mode() == MODE_HOLD then
        joystick_hold_pending = false
        return
    end

    if joystick_hold_pending then
        try_set_mode(MODE_HOLD, "Hold (joystick active)")
    elseif rc_ok then
        joystick_hold = false  -- RC operator overrode the hold
    end
end

local function update_failsafe(joystick_active, rc_ok, brake_on)
    local rc_reconnected = rc_ok and not prev_rc_ok

    if rc_reconnected then
        -- RC is back: stop whatever the failsafe was doing and wait in Hold until
        -- the RC operator selects the next mode.
        rc_lost_s = 0.0
        try_set_mode(MODE_HOLD, "Hold (RC reconnected)")
    elseif joystick_active then
        -- The joystick is in control; update_joystick_hold() owns the mode.
        rc_lost_s = 0.0
    elseif not rc_ok then
        rc_lost_s = rc_lost_s + UPDATE_MS / 1000.0
        -- The RC latch button is already ignored while RC is lost (see update()),
        -- so only the Pi's own joystick handbrake can hold the vehicle back here.
        -- It is re-checked every tick, so releasing it lets SmartRTL start.
        -- No SmartRTL while a joystick-requested Hold is in force.
        if rc_lost_s >= RC_LOSS_TRIGGER_S and not brake_on and not joystick_hold then
            try_set_mode(MODE_SMARTRTL, "SmartRTL")
        end
    else
        rc_lost_s = 0.0
    end
end

-- A handbrake is engaged -> switch to Hold from every mode except MANUAL (and
-- Hold itself). This also catches an operator-selected SmartRTL or one started by
-- the ArduRover failsafe. MANUAL is never touched.
local function enforce_handbrake_hold(brake_on)
    if not brake_on then
        return
    end

    local mode = vehicle:get_mode()
    if mode ~= MODE_MANUAL and mode ~= MODE_HOLD then
        try_set_mode(MODE_HOLD, "Hold (handbrake on)")
    end
end

local function publish_elrs(joystick_active, armed, brake_request)
    if elrs_telem == nil then
        return
    end

    elrs_telem:set_handbrake(brake_request)
    -- Motor temp is left unset so the helper can fall back to ESC telemetry if available.
    elrs_telem:clear_motor_temp()
    -- The telemetry field is called "gps ok" but reports SmartRTL readiness.
    elrs_telem:set_gps_ok(smartrtl_position_ok())
    elrs_telem:set_local_control(joystick_active)
    elrs_telem:set_armed(armed)
    elrs_telem:update()
end

-- Handbrake request for the Pi: the RC latch / joystick request, always while disarmed,
-- and always while the vehicle is in Hold. (While the joystick is active the Pi ignores
-- it and follows the joystick.)
local function brake_requested(armed)
    return handbrake_state or not armed or vehicle:get_mode() == MODE_HOLD
end

local function update()
    local now = millis()
    read_pi_frames(now)

    local rc_ok           = rc:has_valid_input()
    local joystick_active = joystick_in_use(now)
    local armed           = arming:is_armed()

    if not joystick_active then
        -- The Pi's joystick owns the handbrake while it is in use. Otherwise the RC
        -- latch button decides, but only while the link is up: when RC is lost its
        -- value is stale, so it is dropped and the Pi gets no handbrake request.
        if rc_ok then
            update_rc_handbrake()
        else
            handbrake_state = false
        end
    end

    -- Request based on the mode at the start of the tick; it only feeds the echo timer
    -- used by brake_engaged(). The request actually sent is recomputed below.
    if brake_requested(armed) then
        last_brake_request_ms = now
    end

    local brake_on = brake_engaged(now)

    update_joystick_hold(joystick_active, rc_ok)
    update_failsafe(joystick_active, rc_ok, brake_on)
    enforce_handbrake_hold(brake_on)

    -- The modes above may have changed this tick, so the request sent to the Pi follows
    -- the final mode. Hold requests the brake and SmartRTL does not, hence this request
    -- and go_home are never set together.
    local brake_request = brake_requested(armed)
    if brake_request then
        last_brake_request_ms = now
    end

    -- Tell the Pi to head home only while the vehicle is armed, SmartRTL is really
    -- active, the joystick isn't in control, no handbrake is engaged and no
    -- joystick-requested Hold is in force (set_mode can fail, leaving the mode at
    -- SmartRTL).
    local go_home = armed
        and not joystick_active
        and not brake_on
        and not joystick_hold
        and vehicle:get_mode() == MODE_SMARTRTL
    send_status_to_pi(brake_request, go_home)

    publish_elrs(joystick_active, armed, brake_request)

    prev_rc_ok           = rc_ok
    prev_joystick_active = joystick_active
    return update, UPDATE_MS
end

notify(string.format("CAN joystick FS script started: FS_TRIGGER=%.1fs", RC_LOSS_TRIGGER_S))

return update()
