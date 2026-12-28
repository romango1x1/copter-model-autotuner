--[[
  xtune.lua: autotuning from a transmitter switch, like the usual AUTOTUNE.  ArduCopter, Lua scripting.
  It works together with  autotune.py --assist  on a computer, which only computes the model and suggests
  gains. ONLY this script controls the vehicle, so a lost link is safe.

  Switch: RCx_OPTION = 300 (Scripting1).
   * in Loiter or PosHold, switch up -> tuning. The vehicle holds position and flies the maneuvers, all axes at once.
   * sticks moved      -> pause: old gains, Loiter. Sticks centred for 0.5 s -> continue.
   * switch down or a flight mode change -> stop: old gains at once.
   * after "SUCCESS": down for the old gains, up again to fly with the new ones (test).
   * land and disarm with the switch up -> SAVE the new gains. Switch down -> the old ones stay.
   * oscillation or a large tilt during the test -> old gains, the new ones are forgotten and can no longer be saved.

  The new gains act only during the maneuver itself; until they are saved they live in RAM only,
  so a reboot brings the old ones back too.
--]]
local AUX_FUNC, LOITER, POSHOLD, GUIDED = 300, 5, 16, 4
local STEP_MAX, I_STEP_MAX = 1.55, 2.4      -- largest change at a time (the computer asks for up to 1.5; I up to 2.25)
local TOTAL_MAX, I_TOTAL_MAX = 8, 40        -- and in total relative to the initial gains
local ANG_P_MAX = 12                        -- we do not accept more (unless the initial value is higher)
local OSC_SRATE = { 15, 15, 18 }            -- slew rate that means oscillation (see pid_guard.lua)
local OSC_MS, TILT_MAX, DROP_MAX = 200, 45, 5   -- ms; °; m
local MIN_ALT = 8                           -- m above the takeoff point: below this we do not start or resume (> DROP_MAX)
local WAIT_MS = 60000                       -- how long we wait for the computer, then stop
local FILE = "xtune.bin"

local VERSION = 26                          -- increase together with XT_VERSION in autotune.py when the XT_* exchange changes
local KEY = 74
assert(param:add_table(KEY, "XT_", 11), "XT: param table")
local names = { "CMD", "SEQ", "ACK", "RES", "STATE", "P", "I", "D", "ANG_P", "ACC", "VER" }
local X = {}
for i, n in ipairs(names) do
  assert(param:add_param(KEY, i, n, 0), "XT: param " .. n)
  X[n] = Parameter("XT_" .. n)
end
-- CMD: 1..3 trial gains of an axis, 10 maneuver on all axes with trial gains at once,
--      11..13 accept for the axis what has just been flown, 4 success, 5 failure.  SEQ: job number.
-- RES: 1 done, 21..23 oscillation on axis 1..3, 3 interrupted by the pilot, 4 gains rejected, 5 maneuver failed.  STATE: 0 waiting, 1 tuning, 2 pause, 3 done, 4 test
local IDLE, TUNE, PAUSE, DONE, TEST = 0, 1, 2, 3, 4

local CODE, LET = { "RLL", "PIT", "YAW" }, { "R", "P", "Y" }
local KEYS = { "P", "I", "D", "ANG_P", "ACC" }
-- step °, hold s, return s, sweep amplitude °, frequencies Hz, sweep duration s, start s.
-- yaw starts when roll and pitch have finished their steps: their accuracy cannot be measured while the heading turns.
-- The roll sweep goes from low frequencies, the pitch sweep from high ones, so that the axes do not swing alike.
local MAN = { { 15, 1.0, 1.5, 5, 0.5, 12, 10 }, { 15, 1.0, 1.5, 5, 12, 0.5, 10 }, { 20, 2.5, 2.5, 8, 0.3, 6, 6, 3.5 } }
local LEVEL_S = 1.5
-- the old name leaves an error in new ArduPilot that prevents arming; old ArduPilot does not have the new one
local get_roll = ahrs.get_roll_rad or ahrs.get_roll
local get_pitch = ahrs.get_pitch_rad or ahrs.get_pitch
local get_yaw = ahrs.get_yaw_rad or ahrs.get_yaw

local state, sw_old = IDLE, nil
local orig, tuned = nil, nil        -- [axis][key]
local trial, flown = {}, {}         -- trial gains of the next maneuver and those that have already flown a maneuver to the end
local home, yaw0, job, wait_t0, calm_t, armed_old = nil, 0, nil, 0, nil, false
local my_mode_ms, told = 0, nil

local function now() return millis():tofloat() end
local function say(sev, s) gcs:send_text(sev, "XT: " .. s) end
local function set_state(s) state = s; X.STATE:set(s) end

local function pname(a, k)
  if k == "ANG_P" then return "ATC_ANG_" .. CODE[a] .. "_P", 1 end
  if k == "ACC" then
    local n = "ATC_ACC_" .. LET[a] .. "_MAX"
    if param:get(n) then return n, 1 end
    return "ATC_ACCEL_" .. LET[a] .. "_MAX", 100
  end
  return "ATC_RAT_" .. CODE[a] .. "_" .. k, 1
end

local function read_gains()
  local g = {}
  for a = 1, 3 do
    g[a] = {}
    for _, k in ipairs(KEYS) do
      local n, m = pname(a, k)
      local v = param:get(n)
      if not v then return nil end
      g[a][k] = v / m
    end
  end
  return g
end

local function put(a, g, save)
  for _, k in ipairs(KEYS) do
    local n, m = pname(a, k)
    if save then param:set_and_save(n, g[k] * m) else param:set(n, g[k] * m) end
  end
end

local function put_all(g, save) for a = 1, 3 do put(a, g[a], save) end end

local function go_mode(m) my_mode_ms = now(); return vehicle:set_mode(m) end

local function finish_job(res)
  put_all(orig)                                  -- outside the maneuver always the old gains
  if job then X.RES:set(res); X.ACK:set(job.seq) end
  job, wait_t0 = nil, now()
end

local function stop(sev, why)
  if orig then put_all(orig) end
  if job then finish_job(3) end
  if vehicle:get_mode() == GUIDED then go_mode(LOITER) end
  -- sev 2 = danger: forget the new gains, otherwise landing with the switch up would save them
  if (state == DONE or state == TEST) and sev ~= 2 then set_state(DONE) else set_state(IDLE) end
  say(sev, why .. ", old gains")
end

local function sticks_moved()
  for i, n in ipairs({ "RCMAP_ROLL", "RCMAP_PITCH", "RCMAP_YAW", "RCMAP_THROTTLE" }) do
    local c = rc:get_channel(param:get(n) or i)
    if c then
      local v = i == 4 and c:norm_input_ignore_trim() or c:norm_input_dz()
      if math.abs(v) > (i == 4 and 0.2 or 0.05) then return true end
    end
  end
  return false
end

local function take_point()                      -- returns the reason for refusal or nil
  local p = ahrs:get_location()
  if not (p and p:change_alt_frame(1)) then return "no position" end   -- 1: altitude above the takeoff point
  if p:alt() < MIN_ALT * 100 then return string.format("climb above %d m", MIN_ALT) end
  home = p
end

-- ---------- maneuver ----------
local function command(a, t)
  local m = MAN[a]
  t = t - LEVEL_S - (m[8] or 0)
  if t < 0 then return 0 end
  if t < m[2] then return m[1] elseif t < 2 * m[2] then return -m[1] elseif t < 2 * m[2] + m[3] then return 0 end
  t = t - 2 * m[2] - m[3]
  if t < m[7] then                               -- frequency sweep
    local r = math.log(m[6] / m[5])
    return m[4] * math.min(1, t, m[7] - t) * math.sin(2 * math.pi * m[5] * m[7] / r * (math.exp(r * t / m[7]) - 1))
  end
  return nil
end

local function limited(a, g)
  local base = tuned[a]
  for _, k in ipairs(KEYS) do
    local v, b, o = g[k], base[k], orig[a][k]
    if v ~= v or v < 0 then return true end
    if b > 0 or v > 0 then
      local s, tot = k == "I" and I_STEP_MAX or STEP_MAX, k == "I" and I_TOTAL_MAX or TOTAL_MAX
      if b <= 0 or v > b * s or v < b / s or v > o * tot or v < o / tot then return true end
    end
  end
  return g.ANG_P > math.max(ANG_P_MAX, orig[a].ANG_P) * 1.001
end

local function start_job(cmd, seq)
  job = { seq = seq }
  if cmd == 10 then
    if next(trial) then job.phase, job.t0 = "go", now() else finish_job(4) end
  elseif cmd > 10 then
    local a = cmd - 10
    if flown[a] then tuned[a] = flown[a] end
    finish_job(flown[a] and 1 or 4)
  else
    local g = {}
    for _, k in ipairs(KEYS) do g[k] = X[k]:get() end
    if limited(cmd, g) then say(4, "gains rejected"); finish_job(4) else trial[cmd] = g; finish_job(1) end
  end
end

local function i16(x) return math.floor(math.max(-32767, math.min(32767, x)) + 0.5) end

local function run_job(t)
  if job.phase == "go" then
    vehicle:set_target_location(home)
    local loc, v = ahrs:get_location(), ahrs:get_velocity_NED()
    if loc and v and loc:get_distance(home) < 1.0 and v:length() < 0.3 then
      -- on the way to the point the autopilot turns the nose towards it: wait until the turn ends and keep that heading
      local y = math.deg(get_yaw(ahrs))
      if not job.ok or math.abs((y - yaw0 + 180) % 360 - 180) > 2 then job.ok, yaw0 = t, y end
      if t - job.ok > 500 then
        for a = 1, 3 do put(a, trial[a] or tuned[a]) end
        job.phase, job.t0, job.buf, job.rows, job.osc = "fly", t, {}, {}, {}
      end
    else
      job.ok = nil
    end
    if t - job.t0 > 20000 then finish_job(5); say(4, "cannot hold position") end
    return
  end
  -- flight with the trial gains
  local el = (t - job.t0) / 1000
  local sr = { AC_AttitudeControl:get_rpy_srate() }
  local c, busy = {}, false
  for a = 1, 3 do
    c[a] = trial[a] and command(a, el)
    busy, c[a] = busy or c[a], c[a] or 0
    job.osc[a] = sr[a] > OSC_SRATE[a] and (job.osc[a] or t) or nil
    if job.osc[a] and t - job.osc[a] > OSC_MS then
      trial = {}
      finish_job(20 + a)
      say(4, string.format("oscillation %s (%.0f), old gains", CODE[a], sr[a]))
      return
    end
  end
  if not busy then
    if #job.rows > 0 then job.buf[#job.buf + 1] = table.concat(job.rows) end
    local f = io.open(FILE, "wb")
    if f then
      f:write(string.pack("<h", job.seq))
      for _, s in ipairs(job.buf) do f:write(s) end
      f:close()
    end
    if not f then say(3, "cannot write " .. FILE) end
    if f then flown, trial = trial, {} end
    finish_job(f and 1 or 5)
    return
  end
  vehicle:set_target_angle_and_climbrate(c[1], c[2], (yaw0 + c[3]) % 360, 0, false, 0)
  local g = ahrs:get_gyro()
  local v = { el * 1000,
    c[1] * 100, math.deg(get_roll(ahrs)) * 100, g:x() * 3000, (motors:get_roll() + motors:get_roll_ff()) * 30000,
    c[2] * 100, math.deg(get_pitch(ahrs)) * 100, g:y() * 3000, (motors:get_pitch() + motors:get_pitch_ff()) * 30000,
    c[3] * 100, ((math.deg(get_yaw(ahrs)) - yaw0 + 180) % 360 - 180) * 100, g:z() * 3000, (motors:get_yaw() + motors:get_yaw_ff()) * 30000 }
  for i = 1, #v do v[i] = i16(v[i]) end
  job.rows[#job.rows + 1] = string.pack("<hhhhhhhhhhhhh", table.unpack(v))
  if #job.rows >= 50 then job.buf[#job.buf + 1] = table.concat(job.rows); job.rows = {} end
end

-- ---------- main loop ----------
local function switch_on(t)
  if not (arming:is_armed() and vehicle:get_likely_flying()) then say(4, "take off first"); return end
  if state == DONE then
    put_all(tuned); set_state(TEST); say(5, "TESTING new gains")
    return
  end
  local m = vehicle:get_mode()
  if m ~= LOITER and m ~= POSHOLD then say(4, "switch to Loiter first"); return end
  if (param:get("PGRD_ENABLE") or 0) > 0 then say(4, "disable pid_guard (PGRD_ENABLE=0)"); return end
  -- a record of three axes takes ~50 KB; running out of memory would stop the script in mid-flight
  if (param:get("SCR_HEAP_SIZE") or 0) < 150000 then say(4, "set SCR_HEAP_SIZE 200000, reboot"); return end
  local why = take_point()
  if why then say(4, why); return end
  orig, tuned, trial, flown = read_gains(), read_gains(), {}, {}
  if not orig or not go_mode(GUIDED) then say(3, "cannot start"); return end
  X.ACK:set(X.SEQ:get())
  wait_t0 = t
  set_state(TUNE)
  say(5, "tuning, waiting for computer")
end

local function update()
  local t = now()
  local armed, sw = arming:is_armed(), rc:get_aux_cached(AUX_FUNC) == 2
  if sw_old == nil then sw_old = sw end          -- a switch that was already on before the start does not count

  if armed_old and not armed then
    if sw and (state == DONE or state == TEST) then
      put_all(tuned, true); say(5, "new gains SAVED")
    elseif orig then
      put_all(orig); say(5, "old gains kept")
    end
    job, orig, tuned = nil, nil, nil
    set_state(IDLE)
  end
  armed_old = armed

  if sw ~= sw_old then
    sw_old = sw
    if sw then switch_on(t) elseif state ~= IDLE then stop(5, "switch off") end
    return update, 10
  end

  if state == TUNE or state == PAUSE or state == TEST then
    if math.deg(math.max(math.abs(get_roll(ahrs)), math.abs(get_pitch(ahrs)))) > TILT_MAX then
      stop(2, "tilt"); return update, 10
    end
  end

  if state == TUNE then
    local loc = ahrs:get_location()
    if vehicle:get_mode() ~= GUIDED and t - my_mode_ms > 300 then stop(4, "flight mode changed")
    elseif sticks_moved() then
      if job then finish_job(3) end
      put_all(orig); go_mode(LOITER); calm_t, told = nil, nil
      set_state(PAUSE); say(5, "paused by sticks")
    elseif loc and loc:change_alt_frame(1) and home:alt() - loc:alt() > DROP_MAX * 100 then stop(2, "altitude lost")
    elseif job then run_job(t)
    elseif X.SEQ:get() ~= X.ACK:get() then
      local cmd, seq = math.floor(X.CMD:get() + 0.5), math.floor(X.SEQ:get() + 0.5)
      if cmd == 4 then
        X.ACK:set(seq); X.RES:set(1); go_mode(LOITER); set_state(DONE)
        say(5, "SUCCESS. Land with switch up to save")
      elseif (cmd >= 1 and cmd <= 3) or (cmd >= 10 and cmd <= 13) then start_job(cmd, seq)
      else
        X.ACK:set(seq); stop(4, "failed")
      end
    else
      vehicle:set_target_location(home)
      if t - wait_t0 > WAIT_MS then stop(4, "no computer") end
    end
  elseif state == PAUSE then
    local m = vehicle:get_mode()
    if m ~= LOITER and t - my_mode_ms > 300 then stop(4, "flight mode changed")
    elseif sticks_moved() then calm_t = nil
    else
      calm_t = calm_t or t
      local v = ahrs:get_velocity_NED()
      if t - calm_t > 500 and v and v:length() < 0.5 then
        local why = take_point()
        if why then
          if why ~= told then told = why; say(4, why) end
        elseif go_mode(GUIDED) then
          wait_t0 = t; set_state(TUNE); say(5, "continue")
        end
      end
    end
  elseif state == TEST then
    local sr, bad = { AC_AttitudeControl:get_rpy_srate() }, false
    for a = 1, 3 do bad = bad or sr[a] > OSC_SRATE[a] * 1.5 end
    if bad then calm_t = calm_t or t else calm_t = nil end
    if calm_t and t - calm_t > 500 then stop(2, "oscillation") end
  end
  return update, 10
end

-- a Lua error must not leave the vehicle with trial gains
local function safe()
  local ok, a, b = pcall(update)
  if ok then return safe, b end
  say(2, "error: " .. tostring(a))
  if orig then pcall(put_all, orig) end
  if vehicle:get_mode() == GUIDED then vehicle:set_mode(LOITER) end
  return                                          -- the script stops
end

set_state(IDLE)
X.VER:set(VERSION)
X.ACK:set(X.SEQ:get())
say(6, "ready")
return safe()
