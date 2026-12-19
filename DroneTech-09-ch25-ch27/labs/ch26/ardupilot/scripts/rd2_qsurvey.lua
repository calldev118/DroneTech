-- rd2_qsurvey.lua: a new flight mode for RD-2 written in Lua (Chapter 26, Lab 26.5)
--
-- "Quick survey" (mode 101, QSRV): from wherever the pilot switches it on, RD-2 flies
-- a lawnmower pattern of LANES lanes, LENGTH m long and SPACING m apart, northwards
-- and to the east, at the height it was at, then stops in Brake. Nothing is planned
-- on the ground: a quick look at a field corner or a damaged roof.
--
-- ArduCopter runs a Lua mode as a second copy of Guided under its own number.
-- In 4.7.3 vehicle:set_target_pos_NED() is accepted but goes to the ordinary Guided
-- copy, so RD-2 did not move (results/ap_qsrv_v1_posfail.json). The copy that flies
-- stays in Guided's velocity sub-mode, so this script steers with velocity commands:
-- its own small guidance law, 10 times a second.

local MODE = 101
local BRAKE = 17                               -- stop and hold; the pilot takes over
local LANES, LENGTH, SPACING = 4, 40.0, 10.0   -- spacing from the camera footprint
local SPEED = 5.0                              -- m/s along a lane
local K_POS = 0.8                              -- 1/s: velocity per metre of error
local REACHED = 1.5                            -- m, when a corner counts as reached

local state = assert(vehicle:register_custom_mode(MODE, "Quick survey", "QSRV"),
                     "QSRV: register")

local plan, idx = nil, 0

local function make_plan(start)
  local p = {}
  for lane = 0, LANES - 1 do
    local e = start:y() + lane * SPACING
    local n0, n1 = start:x(), start:x() + LENGTH
    if lane % 2 == 1 then n0, n1 = n1, n0 end
    for _, n in ipairs({n0, n1}) do
      local v = Vector3f()
      v:x(n); v:y(e); v:z(start:z())        -- NED from the EKF origin, same height
      p[#p + 1] = v
    end
  end
  return p
end

-- velocity towards the target: K_POS x error, at most SPEED (Worked example 26.7)
local function steer(err)
  local v = err:scale(K_POS)                 -- scale() returns a new vector
  local h = math.sqrt(v:x() ^ 2 + v:y() ^ 2)
  if h > SPEED then
    v:x(v:x() * SPEED / h); v:y(v:y() * SPEED / h)
  end
  v:z(math.max(-1.0, math.min(1.0, v:z())))  -- hold height, gently
  return v
end

local function update()
  -- the mode may only be entered by an armed drone that is already flying
  state:allow_entry(arming:is_armed() and vehicle:get_likely_flying())
  if vehicle:get_mode() ~= MODE then
    plan = nil
    return update, 100
  end
  local pos = ahrs:get_relative_position_NED_origin()
  if pos == nil then return update, 100 end
  if plan == nil then
    plan, idx = make_plan(pos), 1
    gcs:send_text(6, string.format("QSRV: %d lanes x %.0f m, %.0f m apart",
                                   LANES, LENGTH, SPACING))
  end
  local target = plan[idx]
  local err = target - pos
  if err:length() < REACHED then
    idx = idx + 1
    if idx > #plan then
      gcs:send_text(6, "QSRV: done")
      vehicle:set_mode(BRAKE)
      return update, 100
    end
    target = plan[idx]
    err = target - pos
  end
  local v = steer(err)
  vehicle:set_target_velocity_NED(v, false)
  logger:write("QSRV", "Idx,TN,TE,N,E,VN,VE", "Bffffff", idx, target:x(), target:y(),
               pos:x(), pos:y(), v:x(), v:y())
  return update, 100
end

gcs:send_text(6, "rd2_qsurvey: mode 101 ready")
return update, 1000
