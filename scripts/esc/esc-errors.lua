--[[
ESC errors: ESC telemetry and RPM monitor

Watches ESC telemetry for every VTOL motor (plus the Volanti pusher) and
reports faults to the GCS as state, not text, so the GCS can always
reconstruct the current picture even after a comm dropout:

  NAMED_VALUE_FLOAT "ESC_ERR"  - fault bitmask
      bits 0-7:  ESC 1-8 telemetry lost (stale data, or debounced nil RPM/PWM)
      bits 8-15: ESC 1-8 RPM drop (commanded to spin but not spinning)
  NAMED_VALUE_FLOAT "ESC_ECNT" - count of fault onsets since boot. Lets the
      GCS catch a fault that set and cleared between packets it received.

ESC n is the motor with the n-th servo function in get_esc_functions(). Its
telemetry is read at the index of the servo output it is assigned to, so
ESC telemetry indices must match servo output indices.

Both are sent immediately on any change and re-sent every SEND_INTERVAL_MS.

Every fault onset and clear is written to the dataflash log as CXES, with the
cause, so a nil reading can be told apart from a true telemetry timeout.

Arming is blocked while any ESC has lost telemetry.

ESCs do not send telemetry while the safety switch is engaged, so all faults
are cleared then, and checks resume DELAY_AFTER_SAFETY_MS after it is released.
--]]

local aircraft_type = require("aircraft")

local SCRIPT_NAME = "CX_ESC"
local MAV_SEVERITY = {CRITICAL=2, ERROR=3, INFO=6}

local LOOP_MS = 200
local SEND_INTERVAL_MS = 1000
local ESC_WARMUP_MS = 1000         -- grace period after a motor is commanded to spin
local ESC_RPM_THRESHOLD = 10       -- below this, a commanded motor counts as stopped
local SERVO_OUT_THRESHOLD = 1010   -- PWM at or below this means "not commanded to spin"
local DELAY_AFTER_SAFETY_MS = 4000 -- ESC telemetry takes a moment to resume after safety
-- A nil RPM or PWM must persist this many loops before it counts as telemetry
-- loss. Works around an unexplained one-loop dropout seen in the past.
local NIL_WARN_THRESHOLD = 3

local RPM_BIT_OFFSET = 8
local TELEM_MASK = (1 << RPM_BIT_OFFSET) - 1

-- Cause codes for the CXES log message
local CAUSE_CLEAR = 0     -- fault cleared
local CAUSE_STALE = 1     -- telemetry timestamp zero or not advancing (true telemetry loss)
local CAUSE_RPM_NIL = 2   -- fresh telemetry, but get_rpm() returned nil
local CAUSE_PWM_NIL = 3   -- get_output_pwm() returned nil
local CAUSE_RPM_LOW = 4   -- motor commanded but RPM below threshold
local CAUSE_RPM_BLIP = 5  -- get_rpm() returned nil; not (yet) a fault, still debouncing
local CAUSE_PWM_BLIP = 6  -- get_output_pwm() returned nil; not (yet) a fault, still debouncing

-- ******************* State *******************
local srv_functions = {} -- servo function for each ESC, indexed by ESC number
local telem_index = {}   -- ESC telemetry index (= servo output, zero based)
local num_esc = 0
local prv_telem_ms = {}
local rpm_nil_count = {}
local pwm_nil_count = {}
local warmup_end_ms = {}

local err_mask = 0
local err_count = 0
local fault_cause = {} -- cause of each active fault bit, indexed by bit
local safety_cooldown_end_ms = 0

local last_sent_mask = nil
local last_sent_count = nil
local last_send_ms = 0
local last_prearm_mask = nil

local auth_id = assert(arming:get_aux_auth_id(), SCRIPT_NAME .. ": could not get prearm check auth id")

-- ******************* Functions *******************
local function send_text(severity, txt)
    gcs:send_text(severity, SCRIPT_NAME .. ": " .. txt)
end

-- Servo functions of the monitored ESCs, in ESC telemetry order
local function get_esc_functions()
    if aircraft_type == "Volanti" then
        return {33, 34, 35, 36, 70}
    elseif aircraft_type == "Ottano" then
        local frame_class = param:get("Q_FRAME_CLASS")
        if frame_class == 1 then
            return {33, 34, 35, 36}
        elseif frame_class == 4 then
            return {33, 34, 35, 36, 37, 38, 39, 40}
        end
        error("unknown Q_FRAME_CLASS " .. tostring(frame_class))
    end
    error("unknown aircraft type " .. tostring(aircraft_type))
end

local function log_event(esc, cause)
    logger:write("CXES", "Esc,Cause,Mask,Cnt", "BBHI", esc, cause, err_mask, err_count)
end

-- Set or clear one fault bit. Only acts on a change: logs onsets, clears, and
-- a change of cause while active, and counts onsets.
local function set_fault(bit, active, esc, cause)
    local bit_mask = 1 << bit
    local was_active = (err_mask & bit_mask) ~= 0
    if active then
        if was_active and fault_cause[bit] == cause then
            return
        end
        if not was_active then
            err_mask = err_mask | bit_mask
            err_count = err_count + 1
        end
        fault_cause[bit] = cause
        log_event(esc, cause)
    elseif was_active then
        err_mask = err_mask & ~bit_mask
        fault_cause[bit] = nil
        log_event(esc, CAUSE_CLEAR)
    end
end

local function reset_esc(i)
    prv_telem_ms[i] = 0
    rpm_nil_count[i] = 0
    pwm_nil_count[i] = 0
    warmup_end_ms[i] = nil
    set_fault(i - 1, false, i)
    set_fault(RPM_BIT_OFFSET + i - 1, false, i)
end

local function check_esc(i, now)
    local telem_bit = i - 1
    local rpm_bit = RPM_BIT_OFFSET + i - 1

    -- No RPM drop while disarmed. Cleared here, before the telemetry checks
    -- can return early, so a drop can't outlive disarm while telemetry is lost.
    if not arming:is_armed() then
        warmup_end_ms[i] = nil
        set_fault(rpm_bit, false, i)
    end

    local last_ms = esc_telem:get_last_telem_data_ms(telem_index[i]):toint()
    local rpm = esc_telem:get_rpm(telem_index[i])
    local pwm = SRV_Channels:get_output_pwm(srv_functions[i])

    rpm_nil_count[i] = rpm and 0 or rpm_nil_count[i] + 1
    pwm_nil_count[i] = pwm and 0 or pwm_nil_count[i] + 1

    local stale = last_ms == 0 or last_ms == prv_telem_ms[i]
    if last_ms ~= 0 then
        prv_telem_ms[i] = last_ms
    end

    -- Telemetry loss. The RPM bit is left alone: with no data we can't say
    -- whether the motor is spinning.
    if stale then
        set_fault(telem_bit, true, i, CAUSE_STALE)
        return
    elseif rpm_nil_count[i] >= NIL_WARN_THRESHOLD then
        set_fault(telem_bit, true, i, CAUSE_RPM_NIL)
        return
    elseif pwm_nil_count[i] >= NIL_WARN_THRESHOLD then
        set_fault(telem_bit, true, i, CAUSE_PWM_NIL)
        return
    elseif not rpm or not pwm then
        -- Nil, but not yet debounced: hold the current state. Log the first
        -- nil of a run so short dropouts are still visible in the log.
        if rpm_nil_count[i] == 1 then
            log_event(i, CAUSE_RPM_BLIP)
        end
        if pwm_nil_count[i] == 1 then
            log_event(i, CAUSE_PWM_BLIP)
        end
        return
    end
    set_fault(telem_bit, false, i)

    -- RPM drop: commanded to spin, past the warmup window, but not spinning
    if not arming:is_armed() or pwm <= SERVO_OUT_THRESHOLD then
        warmup_end_ms[i] = nil
        set_fault(rpm_bit, false, i)
        return
    end
    if not warmup_end_ms[i] then
        warmup_end_ms[i] = now + ESC_WARMUP_MS
        return
    end
    if now < warmup_end_ms[i] then
        return
    end
    set_fault(rpm_bit, rpm < ESC_RPM_THRESHOLD, i, CAUSE_RPM_LOW)
end

-- Block arming while any ESC has lost telemetry. Only touches the arming
-- library when the telemetry fault set changes.
local function update_prearm()
    if arming:is_armed() then
        return
    end
    local telem = err_mask & TELEM_MASK
    if telem == last_prearm_mask then
        return
    end
    last_prearm_mask = telem
    if telem == 0 then
        arming:set_aux_auth_passed(auth_id)
        return
    end
    local escs = {}
    for i = 1, num_esc do
        if telem & (1 << (i - 1)) ~= 0 then
            escs[#escs + 1] = tostring(i)
        end
    end
    arming:set_aux_auth_failed(auth_id, "ESC " .. table.concat(escs, ",") .. " telemetry lost")
end

-- Send the fault state to the GCS on change, and periodically
local function send_state(now)
    if err_mask == last_sent_mask and err_count == last_sent_count
        and now - last_send_ms < SEND_INTERVAL_MS then
        return
    end
    gcs:send_named_float("ESC_ERR", err_mask)
    gcs:send_named_float("ESC_ECNT", err_count)
    last_sent_mask = err_mask
    last_sent_count = err_count
    last_send_ms = now
end

local function update()
    local now = millis():toint()

    if SRV_Channels:get_safety_state() then
        for i = 1, num_esc do
            reset_esc(i)
        end
        safety_cooldown_end_ms = now + DELAY_AFTER_SAFETY_MS
    elseif now >= safety_cooldown_end_ms then
        for i = 1, num_esc do
            check_esc(i, now)
        end
    end

    update_prearm()
    send_state(now)
end

local function init()
    srv_functions = get_esc_functions()
    num_esc = #srv_functions
    for i = 1, num_esc do
        telem_index[i] = SRV_Channels:find_channel(srv_functions[i])
        if not telem_index[i] then
            error("no servo output for function " .. srv_functions[i])
        end
        prv_telem_ms[i] = 0
        rpm_nil_count[i] = 0
        pwm_nil_count[i] = 0
    end
    send_text(MAV_SEVERITY.INFO, "ESC monitor (" .. aircraft_type .. ": " .. num_esc .. " ESCs)")
end

-- wrapper around update(). This calls update() and if update faults
-- then an error is displayed, but the script is not stopped
local function protected_wrapper()
    local success, err = pcall(update)
    if not success then
        send_text(MAV_SEVERITY.ERROR, "Internal Error: " .. err)
        -- We can't trust the ESC state, so block arming until update() runs
        -- cleanly again, then re-evaluate the prearm from scratch
        arming:set_aux_auth_failed(auth_id, SCRIPT_NAME .. " internal error")
        last_prearm_mask = nil
        -- when we fault we run the update function again after 1s, slowing it
        -- down a bit so we don't flood the console with errors
        return protected_wrapper, 1000
    end
    return protected_wrapper, LOOP_MS
end

-- ******************* Main *******************
local success, err = pcall(init)
if not success then
    arming:set_aux_auth_failed(auth_id, SCRIPT_NAME .. " not running")
    send_text(MAV_SEVERITY.CRITICAL, "init failed: " .. tostring(err))
    return
end

return protected_wrapper, 10000
