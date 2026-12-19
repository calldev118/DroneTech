-- rd2_tfmini_v1.lua: the FIRST version of ardupilot/scripts/rd2_tfmini.lua, kept as a
-- test fixture. It parses every byte waiting, so after a pause with 1,024 bytes
-- waiting it needs ~32,000 Lua instructions and ArduPilot stops it (Lab 26.2).
-- Do not fly this one.

-- rd2_tfmini.lua: RD-2's TFmini-S driver in Lua (Chapter 26, Lab 26.2)
--
-- The same sliding-window parser as labs/ch26/px4/src/rd2_tfmini/tf_frame.hpp.
-- Set up:  SERIALn_PROTOCOL 28 (Scripting) on the LiDAR's port, 115200 baud
--          RNGFND1_TYPE 36 (Lua scripting), RNGFND1_ORIENT 25 (down)

local PERIOD_MS = 20                   -- 50 runs a second
local port = assert(serial:find_serial(0), "rd2_tfmini: no Scripting serial port")
port:begin(115200)
port:set_flow_control(0)

local backend = nil                    -- the Lua rangefinder backend, found below
local buf = {}                         -- bytes of the frame being collected
local good, bad, skipped = 0, 0, 0

-- feed one byte; returns the distance in m when it completes a good frame,
-- -1 for a frame with no valid distance, nil otherwise
local function feed(c)
  buf[#buf + 1] = c
  while true do
    if (#buf >= 1 and buf[1] ~= 0x59) or (#buf >= 2 and buf[2] ~= 0x59) then
      table.remove(buf, 1)
      skipped = skipped + 1
    elseif #buf < 9 then
      return nil
    else
      local sum = 0
      for i = 1, 8 do sum = sum + buf[i] end
      if (sum & 0xFF) == buf[9] then
        local dist = buf[3] | (buf[4] << 8)
        local strength = buf[5] | (buf[6] << 8)
        buf = {}
        good = good + 1
        if strength < 100 or dist >= 65500 then return -1 end
        return dist * 0.01
      end
      bad = bad + 1                    -- the real frame may start inside this one
      table.remove(buf, 1)
      skipped = skipped + 1
    end
  end
end

local last_report = 0

local function update()
  if backend == nil then
    backend = rangefinder:get_backend(0)
    if backend == nil or backend:type() ~= 36 then
      gcs:send_text(3, "rd2_tfmini: set RNGFND1_TYPE 36")
      backend = nil
      return update, 1000
    end
  end

  local latest = nil
  local data = port:readstring(64)
  while data and #data > 0 do
    for i = 1, #data do
      local d = feed(data:byte(i))
      if d ~= nil then latest = d end
    end
    data = port:readstring(64)
  end
  if latest ~= nil and latest >= 0 then
    backend:handle_script_msg(latest)  -- the newest valid distance, in metres
  end

  if millis():toint() - last_report > 30000 then
    last_report = millis():toint()
    gcs:send_text(6, string.format("rd2_tfmini: good %d bad %d skipped %d",
                                   good, bad, skipped))
  end
  return update, PERIOD_MS
end

gcs:send_text(6, "rd2_tfmini: started")
return update, 1000
