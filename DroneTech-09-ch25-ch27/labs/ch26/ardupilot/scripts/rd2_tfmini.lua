-- rd2_tfmini.lua: RD-2's TFmini-S driver in Lua (Chapter 26, Labs 26.2 and 26.5)
--
-- The same sliding-window parser as labs/ch26/px4/src/rd2_tfmini/tf_frame.hpp.
-- Set up:  SERIALn_PROTOCOL 28 (Scripting) on the LiDAR's port, 115200 baud
--          RNGFND1_TYPE 36 (Lua scripting), RNGFND1_ORIENT 25 (down)

local PERIOD_MS = 20                   -- 50 runs a second
local KEEP = 64                        -- bytes parsed per run at most (see below)
local port = assert(serial:find_serial(0), "rd2_tfmini: no Scripting serial port")
port:begin(115200)
port:set_flow_control(0)

local backend = nil                    -- the Lua rangefinder backend, found below
local buf = {}                         -- bytes of the frame being collected
local good, bad, skipped, dropped = 0, 0, 0, 0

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

  -- Each byte costs about 32 Lua instructions and ArduPilot stops a script that
  -- uses more than SCR_VM_I_COUNT (10,000) in one run. After a pause up to 1,024
  -- bytes can be waiting, so only the newest KEEP bytes are parsed; older ones are
  -- read and thrown away inside ArduPilot's C++ code, which costs no instructions.
  local waiting = port:available():toint()
  if waiting > KEEP then
    while waiting > KEEP do
      local n = math.min(waiting - KEEP, 512)
      port:readstring(n)
      waiting = waiting - n
      dropped = dropped + n
    end
    buf = {}                           -- the stream was cut: find a new frame
  end
  local latest = nil
  local data = port:readstring(KEEP)
  if data then
    for i = 1, #data do
      local d = feed(data:byte(i))
      if d ~= nil then latest = d end
    end
  end
  if latest ~= nil and latest >= 0 then
    backend:handle_script_msg(latest)  -- the newest valid distance, in metres
  end

  if millis():toint() - last_report > 30000 then
    last_report = millis():toint()
    gcs:send_text(6, string.format("rd2_tfmini: good %d bad %d skipped %d dropped %d",
                                   good, bad, skipped, dropped))
  end
  return update, PERIOD_MS
end

gcs:send_text(6, "rd2_tfmini: started")
return update, 1000
