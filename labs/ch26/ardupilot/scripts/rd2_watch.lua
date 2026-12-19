-- rd2_watch.lua: RD-2's watch in Lua (Chapter 26, Lab 26.5)
--
-- The same two checks as the PX4 module labs/ch26/px4/src/rd2_watch:
--   1. where RD-2 would stop if it began braking now, against RD2_LIM_HOR;
--   2. whether the downward LiDAR agrees with the height above home.
-- Logs RD2W at 20 Hz and sends one warning per event.

local TABLE_KEY = 26                   -- any unused number from 0 to 199
assert(param:add_table(TABLE_KEY, "RD2_", 5), "rd2_watch: param table")
param:add_param(TABLE_KEY, 1, "LIM_HOR", 500)    -- m, the limit (R13), not the fence
param:add_param(TABLE_KEY, 2, "STOP_TAU", 0.5)   -- s, breach to braking
param:add_param(TABLE_KEY, 3, "STOP_ACC", 2.5)   -- m/s/s, braking
param:add_param(TABLE_KEY, 4, "RNG_TOL", 1.0)    -- m, accepted difference
param:add_param(TABLE_KEY, 5, "RNG_HMAX", 10.0)  -- m, compare only below this

local LIM = Parameter("RD2_LIM_HOR")
local TAU = Parameter("RD2_STOP_TAU")
local ACC = Parameter("RD2_STOP_ACC")
local TOL = Parameter("RD2_RNG_TOL")
local HMAX = Parameter("RD2_RNG_HMAX")

local DOWN = 25                        -- ROTATION_PITCH_270
local disagree, warned_stop, warned_rng = 0, false, false

local function update()
  local pos = ahrs:get_relative_position_NED_home()
  local vel = ahrs:get_velocity_NED()
  if pos == nil or vel == nil then return update, 50 end

  -- 1. stop point (Worked example 25.11)
  local d = math.sqrt(pos:x() ^ 2 + pos:y() ^ 2)
  local v_out = 0
  if d > 1 then v_out = (pos:x() * vel:x() + pos:y() * vel:y()) / d end
  local v = math.max(v_out, 0)
  local stop = d + v * TAU:get() + v * v / (2 * ACC:get())
  local margin = LIM:get() - stop
  local flags = 0
  if margin < 0 then flags = flags | 1 end

  -- 2. LiDAR against the height above home
  local height = -pos:z()
  local rng = -1
  if rangefinder:has_data_orient(DOWN) then
    rng = rangefinder:distance_orient(DOWN)
          * math.cos(ahrs:get_roll_rad()) * math.cos(ahrs:get_pitch_rad())
    if height < HMAX:get() then
      if math.abs(rng - height) > TOL:get() then disagree = disagree + 1
      else disagree = 0 end
      if disagree >= 20 then flags = flags | 2 end        -- 1 s at 20 Hz
    end
  else
    flags = flags | 4
  end

  if (flags & 1) ~= 0 and not warned_stop then
    gcs:send_text(2, string.format("RD2: would stop at %.0f m, limit %.0f m",
                                   stop, LIM:get()))
  end
  if (flags & 2) ~= 0 and not warned_rng then
    gcs:send_text(2, string.format("RD2: LiDAR %.1f m, height %.1f m", rng, height))
  end
  warned_stop = (flags & 1) ~= 0
  warned_rng = (flags & 2) ~= 0

  logger:write("RD2W", "Dist,VOut,Stop,Marg,Rng,Hgt,Flags", "ffffffB",
               d, v_out, stop, margin, rng, height, flags)
  return update, 50
end

gcs:send_text(6, "rd2_watch: started")
return update, 1000
