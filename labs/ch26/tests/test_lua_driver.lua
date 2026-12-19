-- test_lua_driver.lua: host test of rd2_tfmini.lua (Chapter 26, Lab 26.2)
--
-- Runs the real script in ArduPilot's own Lua 5.3.6 on the PC, with small mock
-- objects in place of ArduPilot's serial, rangefinder, gcs and millis bindings.
--   rd2lua test_lua_driver.lua ../ardupilot/scripts/rd2_tfmini.lua [rd2_tfmini_v1.lua]
-- The optional second script is the first version, which test 8 expects to FAIL.
-- Prints one line per test and a last line "lua json {...}" for run_tests.py.

local SCRIPT, OLD_SCRIPT = arg[1], arg[2]
local failures, results = 0, {}

local function check(name, ok, detail)
  io.write(string.format("%-34s %s %s\n", name, ok and "PASS" or "FAIL", detail or ""))
  if not ok then failures = failures + 1 end
end

-- splitmix64, the same random numbers as test_parser.cpp
local state = 0x2645
local function rnd()
  state = state + 0x9E3779B97F4A7C15
  local z = state
  z = (z ~ (z >> 30)) * 0xBF58476D1CE4E5B9
  z = (z ~ (z >> 27)) * 0x94D049BB133111EB
  return z ~ (z >> 31)
end
local function uniform() return (rnd() >> 11) / 9007199254740992.0 end

local function frame(dist_cm, strength)
  local b = {0x59, 0x59, dist_cm & 0xFF, dist_cm >> 8, strength & 0xFF, strength >> 8,
             0x00, 0x09}                                -- temperature raw 2304
  local sum = 0
  for i = 1, 8 do sum = sum + b[i] end
  b[9] = sum & 0xFF
  return string.char(table.unpack(b))
end

-- the mock ArduPilot: one fresh copy for each test
local function load_driver(script)
  local m = {pending = "", sent = {}, texts = {}, now = 0}
  local port = {}
  function port:begin(baud) m.baud = baud end
  function port:set_flow_control(f) end
  function port:available() return {toint = function() return #m.pending end} end
  function port:readstring(n)
    local s = m.pending:sub(1, n)
    m.pending = m.pending:sub(n + 1)
    return s
  end
  local backend = {}
  function backend:type() return 36 end
  function backend:handle_script_msg(d) m.sent[#m.sent + 1] = d; return true end
  serial = {find_serial = function(self, i) return port end}
  rangefinder = {get_backend = function(self, i) return backend end}
  gcs = {send_text = function(self, sev, s) m.texts[#m.texts + 1] = s end}
  millis = function() return {toint = function() return m.now end} end
  -- ArduPilot's Lua has no loadfile, dofile or print; load and io remain
  local fh = assert(io.open(script or SCRIPT, "r"))
  local update, delay = assert(load(fh:read("a"), "@" .. (script or SCRIPT)))()
  fh:close()
  m.update = update
  -- one call of update() with these bytes waiting on the port; with a limit,
  -- counted as ArduPilot does: an error stops the script for good
  function m.step(bytes, limit)
    m.pending = bytes
    local before = #m.sent
    if limit then
      host_vm_limit(limit)
      local i0 = host_icount()
      local ok, u, dl = pcall(m.update)
      m.instructions = host_icount() - i0
      host_vm_limit(-1)
      if not ok then
        m.error = tostring(u)
        return nil, 0
      end
      m.update, delay = u, dl
    else
      m.update, delay = m.update()
    end
    m.now = m.now + delay
    if #m.sent > before then return m.sent[#m.sent], #m.sent - before end
    return nil, 0
  end
  m.step("")                                            -- the first call finds the backend
  return m
end

-- 1. the known frame from the manual's example: 0x019A = 410 cm, strength 300
local m = load_driver()
local d = m.step("\x59\x59\x9A\x01\x2C\x01\x00\x00\x7A")
check("known frame 410 cm", d ~= nil and math.abs(d - 4.10) < 1e-6, tostring(d))

-- 2. a stray 0x59 just before a frame
m = load_driver()
d = m.step("\x59" .. frame(1234, 500))
check("stray 0x59 before a frame", d ~= nil and math.abs(d - 12.34) < 1e-6, tostring(d))

-- 3. a weak return (strength 40) is not passed on; the next frame is
m = load_driver()
local d1 = m.step(frame(300, 40))
local d2 = m.step(frame(301, 800))
check("weak frame dropped", d1 == nil and d2 ~= nil and math.abs(d2 - 3.01) < 1e-6)

-- 4. two frames in one read: only the newer is sent
m = load_driver()
local _, n = m.step(frame(500, 900) .. frame(510, 900))
check("two frames, newest sent once", n == 1 and math.abs(m.sent[1] - 5.10) < 1e-6)

-- 5. a frame split across two reads
m = load_driver()
local f = frame(777, 900)
d1 = m.step(f:sub(1, 4))
d2 = m.step(f:sub(5))
check("frame split across reads", d1 == nil and d2 ~= nil and math.abs(d2 - 7.77) < 1e-6)

-- 6. 20,000 frames, one per read: clean, then with 1 % of reads given an extra
--    random byte and 1 % an extra 0x59 in front
local N = 20000
for _, case in ipairs({"clean", "noise"}) do
  m = load_driver()
  local good, wrong, missing, strays = 0, 0, 0, 0
  local chunks, dists = {}, {}
  for i = 1, N do
    local dist = 10 + rnd() % 1191                     -- 10 to 1200 cm
    local junk = ""
    if case == "noise" then
      local u = uniform()
      if u < 0.01 then junk = string.char(rnd() % 256)
      elseif u < 0.02 then junk = "\x59" end
      if junk == "\x59" then strays = strays + 1 end
    end
    chunks[i], dists[i] = junk .. frame(dist, 1000), dist
  end
  local got = {}
  local t0 = host_clock()                              -- time the driver only
  for i = 1, N do got[i] = m.step(chunks[i]) end
  local cpu = host_clock() - t0
  for i = 1, N do
    if got[i] == nil then missing = missing + 1
    elseif math.abs(got[i] - dists[i] / 100) < 1e-6 then good = good + 1
    else wrong = wrong + 1 end
  end
  results[case] = {frames = N, good = good, wrong = wrong, missing = missing,
                   strays = strays, cpu_us_per_frame = cpu / N * 1e6}
  -- a stray 0x59 makes a 9-byte window that is NOT a frame; its 8-bit checksum
  -- still matches 1 time in 256 (Worked example 26.3), so a few wrong readings
  -- are expected: about strays / 256
  check(case .. " 20,000 frames", wrong <= 2 * strays / 256 + 2 and good >= N * 0.99,
        string.format("good %d wrong %d missing %d (%d stray 0x59), %.2f us per frame",
                      good, wrong, missing, strays, cpu / N * 1e6))
end

-- 7. Lua instructions per run against ArduPilot's limit, SCR_VM_I_COUNT = 10,000
local per = {}
for _, n_frames in ipairs({1, 2, 7, 14, 28, 56, 112}) do
  m = load_driver()
  local s = ""
  for i = 1, n_frames do s = s .. frame(100 + i, 1000) end
  m.step(s, 1000000)
  per[#per + 1] = string.format('"%d": %d', #s, m.instructions)
  io.write(string.format("%4d bytes waiting: %6d instructions\n", #s, m.instructions))
end
results.icount = "{" .. table.concat(per, ", ") .. "}"
if OLD_SCRIPT then                                     -- the same for the first version
  per = {}
  for _, n_frames in ipairs({1, 2, 7, 14, 28, 56, 112}) do
    m = load_driver(OLD_SCRIPT)
    local s = ""
    for i = 1, n_frames do s = s .. frame(100 + i, 1000) end
    m.step(s, 1000000)
    per[#per + 1] = string.format('"%d": %d', #s, m.instructions)
  end
  results.icount_old = "{" .. table.concat(per, ", ") .. "}"
end

-- 8. after a pause, 1,024 bytes are waiting (the UART receive buffer of an H7
--    board): the driver must survive SCR_VM_I_COUNT and send the newest reading
local backlog = ""
for i = 1, 113 do backlog = backlog .. frame(200 + i, 1000) end
backlog = backlog:sub(-1024)                           -- the buffer keeps the newest
for _, case in ipairs({{"driver", SCRIPT, true}, {"first version", OLD_SCRIPT, false}}) do
  if case[2] then
    m = load_driver(case[2])
    local d = m.step(backlog, 10000)
    local survived = m.error == nil
    local ok = (survived == case[3]) and (not survived or (d and math.abs(d - 3.13) < 1e-6))
    results["backlog " .. case[1]] = string.format('{"instructions": %d, "survived": %s}',
                                                  m.instructions, survived)
    check("1,024 bytes waiting: " .. case[1], ok,
          string.format("%d instructions, %s", m.instructions,
                        survived and ("sent " .. tostring(d)) or m.error))
  end
end

results.failures = failures
local parts = {}
for k, v in pairs(results) do
  if k:sub(1, 6) == "icount" or k:sub(1, 7) == "backlog" then
    parts[#parts + 1] = string.format('"%s": %s', k, v)
  elseif type(v) == "table" then
    local f = {}
    for k2, v2 in pairs(v) do f[#f + 1] = string.format('"%s": %s', k2, v2) end
    parts[#parts + 1] = string.format('"%s": {%s}', k, table.concat(f, ", "))
  else
    parts[#parts + 1] = string.format('"%s": %s', k, v)
  end
end
io.write("lua json {" .. table.concat(parts, ", ") .. "}\n")
if failures > 0 then error(failures .. " test(s) failed") end
