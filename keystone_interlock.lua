-- NOSEDIVE / KEYSTONE interlock for ArduPilot Copter (4.6+, H743 board, SCR_ENABLE=1)
-- Layer 2 of 3: once ARMED, hold Motor Emergency Stop until KEYSTONE raises ARM_OK.
--  * ArduPilot refuses to ARM while E-stop is active ("Motors Emergency Stopped"), so the hold
--    is applied only after arming (arm on the pad in THROW mode; THROW mode is exempt from auto-disarm).
--  * Wiring: KEYSTONE "FC_GPIO" -> a spare FC output configured as GPIO (SERVOn_FUNCTION = -1);
--    set ARM_OK_PIN to its GPIO number from the board's hwdef.
--  * SITL: set USE_SIM_PARAM = true and drive ARM_OK with parameter SCR_USER1 (0/1).

local USE_SIM_PARAM = false
local ARM_OK_PIN    = 58     -- CHANGE for your board
local AUX_ESTOP     = 31     -- RC aux function: Motor Emergency Stop
local HIGH, LOW     = 2, 0
local RELEASE_DELAY_MS = 150 -- let ESCs see zero-throttle frames once the gate opens
local LOOP_MS       = 20

if not USE_SIM_PARAM then gpio:pinMode(ARM_OK_PIN, 0) end

local estop_on, ok_since = false, nil

local function arm_ok()
  if USE_SIM_PARAM then return (param:get("SCR_USER1") or 0) > 0.5 end
  return gpio:read(ARM_OK_PIN)
end

local function set_estop(on)
  if estop_on ~= on then
    rc:run_aux_function(AUX_ESTOP, on and HIGH or LOW)
    estop_on = on
    gcs:send_text(on and 4 or 6, on and "NOSEDIVE: motors held" or "NOSEDIVE: ARM_OK, motors released")
  end
end

local function update()
  if not arming:is_armed() then
    set_estop(false)           -- never block arming; disarmed motors can't spin anyway
    ok_since = nil
    return update, LOOP_MS
  end
  local now = millis()
  if arm_ok() then
    if ok_since == nil then ok_since = now end
    if (now - ok_since) >= RELEASE_DELAY_MS then set_estop(false) end
  else
    ok_since = nil
    set_estop(true)
  end
  return update, LOOP_MS
end

return update, 1000
