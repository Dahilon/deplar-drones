-- Satellites lost: do not let the aircraft wander off. SAFETY-CRITICAL, belongs on the real aircraft too (APM/scripts).
-- Why: in fast flight it can find its way home for a minute or two on compass, airspeed and remembered wind. In hover it cannot: its speed
-- guess goes wrong, it leans over to "correct" a drift that is not there, and flies away. In the simulator it went 5 km and through the fence.
-- What it does, 2.5 s after the satellites are gone:
--   fast flight: turn for home. Close to home, or after 90 s, stand up and land.
--   hover:       land here.
-- It lands UPRIGHT: lean limited to 3 degrees, so it only drifts with the wind. Satellites back for 3 s: home and a normal landing.
local RTL, QLAND, QRTL = 11, 20, 21
local LEAN, NEAR, LATEST = 3, 150, 90                                   -- degrees, metres from home, seconds
local lost, back, turned, down = nil, nil, false, false
local normal = param:get('Q_A_ANGLE_MAX')
local function now() return millis():tofloat() / 1000 end
local function restore() if down then param:set('Q_A_ANGLE_MAX', normal) end; lost, back, turned, down = nil, nil, false, false end
function update()
  if not arming:is_armed() then restore(); return update, 500 end
  if gps:status(gps:primary_sensor()) >= 3 then
    if lost then
      back = back or now()
      if now() - back > 3 then
        local d, was = ahrs:get_relative_position_D_home(), down
        gcs:send_text(5, 'GPS is back'); restore()
        if was and d and -d > 10 then vehicle:set_mode(QRTL) end           -- still high: go home and land there. Low: finish this landing
      end
    end
    return update, 200
  end
  back = nil; lost = lost or now()
  local t = now() - lost
  if t < 2.5 or down then return update, 200 end
  local here, home = ahrs:get_location(), ahrs:get_home()
  local d = here and home and here:get_distance(home) or 0
  if quadplane:in_vtol_mode() or d < NEAR or t > LATEST then
    normal = param:get('Q_A_ANGLE_MAX'); param:set('Q_A_ANGLE_MAX', LEAN); down = true
    gcs:send_text(3, string.format('GPS lost: landing upright, about %.0f m from home', d)); vehicle:set_mode(QLAND)
  elseif not turned then
    turned = true; gcs:send_text(3, 'GPS lost: flying home on compass and airspeed'); vehicle:set_mode(RTL)
  end
  return update, 200
end
return update()
