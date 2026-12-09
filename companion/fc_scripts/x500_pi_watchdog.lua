-- X500 companion watchdog. Runs ON THE FLIGHT CONTROLLER, so it still works when the Raspberry Pi has crashed or lost power.
-- While the Pi is flying the drone (mode GUIDED) it sends a HEARTBEAT (type ONBOARD_CONTROLLER) twice a second, and only while its
-- main loop is healthy. If those stop for TIMEOUT_MS, this script switches the drone to FlowHold (position hold on the flow sensor)
-- so the pilot has the sticks back on the transmitter. If FlowHold is refused (flow sensor bad) it tries AltHold, then Stabilize.
-- It only acts when ARMED, in GUIDED, and after it has seen the Pi's heartbeat since the flight controller booted.
-- Keep the throttle stick near the middle when taking over: in FlowHold/AltHold the middle holds height.

local GUIDED       = 4
local FALLBACKS    = { 22, 2, 0 }          -- FlowHold, AltHold, Stabilize (first one the autopilot accepts wins)
local TIMEOUT_MS   = 1500                  -- no Pi heartbeat for this long -> take over (Guided already brakes after GUID_TIMEOUT 1.0 s)
local MAV_TYPE_ONBOARD_CONTROLLER = 18
local PERIOD_MS    = 100

local HEARTBEAT_ID = 0
local COMP_ONBOARD   = 191

mavlink:init(8, 1)
mavlink:register_rx_msgid(HEARTBEAT_ID)

-- Read the Pi's heartbeat straight from the raw packet (no library files needed on the autopilot).
-- The string starts 2 bytes before the MAVLink magic byte: v2 header is 10 bytes, v1 header is 6 bytes.
local function is_pi_heartbeat(msg)
  local magic = string.unpack("<B", msg, 3)
  local compid, mtype
  if magic == 0xFD then                                   -- MAVLink 2
    compid = string.unpack("<B", msg, 9)
    mtype  = string.unpack("<B", msg, 17)                 -- payload byte 4 = type (custom_mode is bytes 0-3)
  elseif magic == 0xFE then                               -- MAVLink 1
    compid = string.unpack("<B", msg, 7)
    mtype  = string.unpack("<B", msg, 13)
  else
    return false
  end
  return mtype == MAV_TYPE_ONBOARD_CONTROLLER and compid == COMP_ONBOARD
end

local last_pi_ms = nil                     -- nil = the Pi has not been seen since boot, so never act
local fired = false                        -- one take-over per loss; re-arms when the Pi is heard again

local function take_over(age_ms)
  for _, mode in ipairs(FALLBACKS) do
    if vehicle:set_mode(mode) then
      gcs:send_text(2, string.format("PIWD: Pi silent %.1f s - mode %d, you have control", age_ms / 1000, mode))
      return
    end
  end
  gcs:send_text(0, "PIWD: Pi silent and NO mode accepted - use the transmitter mode switch")
end

function update()
  local now = millis():toint()
  for _ = 1, 8 do                           -- drain what arrived since the last call
    local msg = mavlink:receive_chan()
    if msg == nil then break end
    if #msg >= 17 and is_pi_heartbeat(msg) then
      if last_pi_ms == nil then gcs:send_text(6, "PIWD: Pi heartbeat heard - watchdog armed") end
      if fired then gcs:send_text(6, "PIWD: Pi heartbeat is back") end
      last_pi_ms = now
      fired = false
    end
  end

  if last_pi_ms ~= nil and not fired and arming:is_armed() and vehicle:get_mode() == GUIDED then
    local age = now - last_pi_ms
    if age > TIMEOUT_MS then
      fired = true
      take_over(age)
    end
  end
  return update, PERIOD_MS
end

gcs:send_text(6, "PIWD: Pi watchdog loaded")
return update, PERIOD_MS
