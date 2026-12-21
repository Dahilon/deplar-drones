-- Gentle end of a landing, in two steps. SAFETY-CRITICAL: step 2 stops the motors. Repeat the bench test
-- (propellers off, aircraft held by hand and lowered to the floor) after any change to this file.
-- 1. STRAIGHTEN: holding against wind the aircraft leans 15 to 25 degrees, but it tips over at 25. In the last centimetres
--    this limits the lean, so it meets the ground nearly upright. (Needs a trusted landing lidar.)
-- 2. MOTORS OFF: without this the autopilot keeps two thirds of hover thrust running for 5 seconds after touchdown, the feet
--    carry almost no weight and a breeze tips the aircraft over. Motors stop only when ALL of this holds for the whole hold
--    time: landing descent, close to the ground, not sinking, nearly upright, and much less thrust than hovering takes.
-- THE LIDAR IS NEVER TRUSTED ALONE. Mud or wet grass can make it read "ground" at 20 m. It counts only after it has watched
-- the ground come closer smoothly during this landing, with no jumps, and while the height above takeoff is under 4 m.
-- If not, the script waits longer and needs the height above takeoff to be under 1 m. Otherwise it does nothing.
local ORIENT = math.floor(param:get('RNGFND_LND_ORNT') or 12)          -- 12 = looks out of the tail
local LOW, FLARE, LEAN = 0.35, 0.32, 8                                 -- m on the lidar (it sits 0.15 m above the feet), degrees
local since, flared, last, steady, tracked, said = nil, false, nil, 0, false, false
local normal = param:get('Q_A_ANGLE_MAX')
-- ArduPilot lands with Q_A_ANGLE_MAX (it ignores Q_P_ANGLE_MAX there). param:set is not saved, so a restart always restores it.
local function limit(deg)
  if deg > 0 then normal = param:get('Q_A_ANGLE_MAX'); param:set('Q_A_ANGLE_MAX', deg); flared = true
  else param:set('Q_A_ANGLE_MAX', normal); flared = false end
end
function update()
  local landing = arming:is_armed() and (vehicle:get_mode() == 20 or quadplane:in_vtol_land_descent())       -- mode 20 is QLAND
  if not landing then
    since, last, steady, tracked, said = nil, nil, 0, false, false
    if flared then limit(0) end
    return update, 100
  end
  local v, d = ahrs:get_velocity_NED(), ahrs:get_relative_position_D_home()
  local h = d and -d or baro:get_altitude() or 999                                            -- height above takeoff, from GPS and air pressure
  local hover = param:get('Q_M_THST_HOVER') or 0.25
  local r, state = nil, rangefinder:status_orient(ORIENT)
  if state == 4 then r = rangefinder:distance_orient(ORIENT)
  elseif state == 2 then r = 0.2 end                                   -- too close to measure: standing on its feet the lidar is only 0.15 m up
  if not r or (last and math.abs(r - last) > 0.3) then steady, tracked = 0, false                            -- lost, or jumped
  elseif r > 0.5 and r < 3 then
    steady = steady + 1
    if steady >= 25 then tracked = true end                            -- half a second of smooth readings on the way down
  elseif r >= 3 then steady, tracked = 0, false end
  last = r
  local trusted = tracked and r and h < (v and 4 or 15)                 -- satellites lost: it lands away from home, where the ground may be higher or lower
  local near, hold, part = h < 1, 600, 0.72
  if trusted then near, hold, part = r < LOW, 160, 0.85 end
  if trusted and r < FLARE and not flared and param:get('Q_A_ANGLE_MAX') > LEAN then limit(LEAN) end       -- gps_lost.lua may already hold it straighter
  if flared and (not trusted or r > 0.8) then limit(0) end             -- bounced, climbing again, or the lidar went bad
  if r and r < LOW and not tracked and h > 4 and not said then gcs:send_text(4, 'Landing lidar ignored: check it is clean'); said = true end
  local upright = math.deg(ahrs:get_pitch_rad()) > 68
  -- satellites lost: no speed reading. Then only a trusted lidar that says "on the feet" for longer counts
  local still = v and math.abs(v:z()) < 0.15
  if not v then still = trusted; hold = 500 end
  if near and upright and still and motors:get_throttle() < part * hover then
    since = since or millis()
    if (millis() - since):tofloat() > hold then
      arming:disarm(); gcs:send_text(5, string.format('Touchdown: motors off (%s)', trusted and 'lidar' or 'height')); since = nil
    end
  else since = nil end
  return update, 20
end
return update()
