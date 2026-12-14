--[[
  A scripted path for ArduPlane: circles of a fixed radius at a set airspeed and
  height, flown while a NAV_SCRIPT_TIME mission item is active.

  The stand-in for a Lua path in acdesign's mission work (examples/sitl/sitl_pattern.py):
  acdesign describes it as a Pattern (circles at an airspeed and radius in a
  height band) and its simulator flies that; SITL flies this.

  NAV_SCRIPT_TIME (42702): param1 command (1), param2 timeout (0: none; it is
  8 bits, so at most 255 s), param3 arg1 radius (m; negative anticlockwise),
  param4 arg2 airspeed (m/s, equivalent, as ArduPlane's commands), x arg3
  height above home (m), y arg4 duration (s): the script ends the item then
  (vehicle:nav_script_time_done).

  The centre is the last mission item before it with a location (the waypoint
  it is flown from: ArduPlane starts the item up to WP_RADIUS short of it), or
  where the aircraft is when there is none. Unlike ArduPlane's loiters, the radius is the path's: it is not scaled
  with altitude. The script commands body rates and throttle
  (vehicle:set_target_throttle_rate_rpy):

  - roll: the bank for the course's turn rate (ground speed / radius) plus
    corrections for the course and the distance from the circle, at the
    ground speed (the turn the track needs, in wind), followed at 2.5 /s;
  - pitch: the flight path for the climb rate the height error asks (0.2 /s,
    within 2 m/s), with an integral for the trim angle of attack;
  - throttle: PI on the airspeed, starting from the throttle at the start.
]]

local CMD_ID = 1
local G = 9.80665
local MAX_BANK = math.rad(45)
local K_ROLL = 2.5      -- 1/s, roll angle to roll rate
local K_PITCH = 2.0     -- 1/s, pitch angle to pitch rate
local K_COURSE = 1.0    -- 1/s, turn rate per radian of course error
local K_HEIGHT = 0.2    -- 1/s, climb rate per m of height error
local MAX_CLIMB = 2.0   -- m/s
local KI_CLIMB = 0.02   -- rad per m/s s
local KP_SPEED = 6.0    -- % throttle per m/s
local KI_SPEED = 1.5    -- % throttle per m/s s
local DT = 0.02

local active_id = nil
local start_ms = 0
local centre = nil
local thr_i = 0
local pitch_i = 0

local function wrap_pi(a)
  while a > math.pi do a = a - 2 * math.pi end
  while a < -math.pi do a = a + 2 * math.pi end
  return a
end

local function constrain(v, lo, hi)
  return math.max(lo, math.min(hi, v))
end

local function previous_location()
  -- the last item before the current one with a location
  local i = mission:get_current_nav_index() - 1
  while i > 0 do
    local item = mission:get_item(i)
    if item and mission:cmd_has_location(item:command()) and (item:x() ~= 0 or item:y() ~= 0) then
      local l = ahrs:get_home():copy()  -- only lat and lng are used
      l:lat(item:x())
      l:lng(item:y())
      return l
    end
    i = i - 1
  end
  return nil
end

local function update()
  local id, cmd, radius, eas_d, height, duration = vehicle:nav_script_time()
  if not id or cmd ~= CMD_ID then
    active_id = nil
    return update, 100
  end
  local loc = ahrs:get_location()
  local vel = ahrs:get_velocity_NED()
  local home = ahrs:get_home()
  local eas = ahrs:airspeed_estimate()
  if not loc or not vel or not home or not eas then
    return update, 20
  end
  if active_id ~= id then  -- a new item: centre here, start from the present throttle
    active_id = id
    start_ms = millis():tofloat()
    centre = previous_location() or loc:copy()
    thr_i = SRV_Channels:get_output_scaled(70)  -- k_throttle
    pitch_i = ahrs:get_pitch_rad()
    gcs:send_text(6, string.format("pattern: circles r %.0f m at %.1f m/s, %.0f m for %d s", radius, eas_d, height,
                                   duration))
  end
  if duration > 0 and millis():tofloat() - start_ms > duration * 1000 then
    vehicle:nav_script_time_done(id)
    gcs:send_text(6, "pattern: done")
    return update, 100
  end

  local roll, pitch, yaw = ahrs:get_roll_rad(), ahrs:get_pitch_rad(), ahrs:get_yaw_rad()
  local tas = eas * ahrs:get_EAS2TAS()
  local R = math.abs(radius)
  local s = (radius >= 0) and 1 or -1  -- clockwise for positive

  -- lateral: course to the circle and the turn rate it asks
  local d = centre:get_distance_NE(loc)  -- centre to aircraft, north east
  local r = math.sqrt(d:x() ^ 2 + d:y() ^ 2)
  local beta = math.atan(d:y(), d:x())  -- bearing from the centre
  local chi_d = beta + s * (math.pi / 2 + math.atan(r - R, math.max(R / 3, 20)))
  local vg = math.sqrt(vel:x() ^ 2 + vel:y() ^ 2)
  local chi = math.atan(vel:y(), vel:x())
  local ff = (r < 1.5 * R) and s * vg / R or 0
  local rate = ff + K_COURSE * wrap_pi(chi_d - chi)
  local phi_d = constrain(math.atan(vg * rate / G), -MAX_BANK, MAX_BANK)

  -- vertical: climb rate for the height error, flight path angle, pitch
  local h = (loc:alt() - home:alt()) * 0.01  -- height above home (both absolute, cm)
  local climb_d = constrain(K_HEIGHT * (height - h), -MAX_CLIMB, MAX_CLIMB)
  local climb = -vel:z()
  pitch_i = constrain(pitch_i + KI_CLIMB * (climb_d - climb) * DT, math.rad(-10), math.rad(15))
  local theta_d = constrain(math.asin(constrain(climb_d / math.max(tas, 1), -1, 1)) + pitch_i, math.rad(-20), math.rad(25))

  -- rates: roll and pitch angle errors with the turn's yaw rate, in body axes
  local psi_dot = G * math.tan(roll) / math.max(tas, 1)
  local phi_dot = K_ROLL * (phi_d - roll)
  local theta_dot = K_PITCH * (theta_d - pitch)
  local p = phi_dot - psi_dot * math.sin(pitch)
  local q = theta_dot * math.cos(roll) + psi_dot * math.sin(roll) * math.cos(pitch)
  local rr = psi_dot * math.cos(roll) * math.cos(pitch) - theta_dot * math.sin(roll)

  -- throttle: PI on the airspeed
  local err = eas_d - eas
  thr_i = constrain(thr_i + KI_SPEED * err * DT, 0, 100)
  local thr = constrain(thr_i + KP_SPEED * err, 0, 100)

  vehicle:set_target_throttle_rate_rpy(thr, math.deg(p), math.deg(q), math.deg(rr))
  return update, 20
end

gcs:send_text(6, "pattern_circles.lua loaded")
return update()
