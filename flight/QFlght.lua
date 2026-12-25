-- QFlght: in-flight screen for quadcopters, EdgeTX 128x64 B&W radios (Jumper T20 V2)
-- Attitude with the ground edge on a -30 deg cruise line, speed / altitude pointers,
-- vertical speed, pack voltage / current / capacity used, home arrow + distance, heading
-- tape with home, flight mode. Telemetry: ExpressLRS (CRSF), Betaflight or INAV (sensors
-- RQly, Ptch, Roll, GSpd, Alt or GAlt, VSpd, Hdg or Yaw, GPS, Sats, FM, Curr, RxBt, Capa).
-- Every value is the last packet received: the link quality ("LQ 96") while the link is up,
-- "LOST <age>" (inverted) once it drops, "NO DATA" (inverted) before the first.
-- Runs on EdgeTX 2.9/2.10 (Lua 5.2) and 2.11+ (Lua 5.3, 32-bit numbers).

-- ======================= settings =======================
local SAMPLE_T  = 20     -- screen shown: telemetry read every 20 x 10 ms (ELRS sends a few Hz)
local BG_T      = 50     -- screen hidden: link, GPS and arming only (home), every 500 ms
local HOME_SATS = 5      -- satellites needed before a position may become home
local REHOME_M  = 30     -- arming within this of home = new home; farther (turtle) keeps it
local PITCH_DIR = 1      -- -1 if the screen pitches the wrong way (BF and INAV: 1)
local ROLL_DIR  = 1      -- -1 if the screen rolls the wrong way
-- ========================================================

local getValue, getTime, getFieldInfo, getDateTime = getValue, getTime, getFieldInfo, getDateTime
local fmt, byte, sub = string.format, string.byte, string.sub
local sqrt, sin, cos, abs = math.sqrt, math.sin, math.cos, math.abs
local atan2 = math.atan2 or math.atan            -- 5.3 without compat: atan(y, x)
local clear, text, fill, line = lcd.clear, lcd.drawText, lcd.drawFilledRectangle, lcd.drawLine
local TIN, SML, INV, RGT, FRC, ERS, DOT, SOL = TINSIZE or 0x100, SMLSIZE, INVERS, RIGHT, FORCE, ERASE,
  DOTTED, SOLID

-- ---------------------------------------------------------------- telemetry
local idQ, idP, idR, idY, idV, idA, idE, idZ, idH, idG, idS, idF, idC, idB, idM
local tRes, tS, tLive, live, seen, dirty = -1000, -1000, 0, false, false, true
local LQ, P, RL, HDG, VN, REL            -- shown values (rounded); nil = not sent
local sLQ, sSPD, sALT, uALT, sAMP, sVLT, sDST, uDST = "--", "--", "--", "M", "--", "--", "--", ""
local sCAP, sFM, FM = "--", "--"
local SPD, ALT, AMP, VLT, CAP
local LA, LO, HLA, HLO, HA, COSH, CLA, CLO, armed
local oldFix = true

local function fid(n) local f = getFieldInfo(n) return f and f.id end

-- 850 M, 1.25 KM, 12.6 KM (rounded with integers: no %f edge cases at 9.995 km)
local function km(m)
  local s = ""
  if m < 0 then s = "-"; m = -m end
  if m < 999.5 then                   -- x - x % 1 rounds down: exact, no C call
    m = m + 0.5; m = m - m % 1
    return fmt("%s%d", m > 0 and s or "", m), "M"
  end
  if m < 9995 then
    m = m / 10 + 0.5; m = m - m % 1
    return fmt("%s%d.%02d", s, (m - m % 100) / 100, m % 100), "KM"
  end
  m = m / 100 + 0.5; m = m - m % 1
  return fmt("%s%d.%d", s, (m - m % 10) / 10, m % 10), "KM"
end

local function wnum(s)                -- STD / SML width: digits and '-' 5 px, '.' 2 px
  return byte(s, -3) == 46 and 5 * #s - 3 or (byte(s, -2) == 46 and 5 * #s - 3 or 5 * #s)
end

local function setHome(la, lo)
  HLA, HLO, COSH = la, lo, cos(la * 0.01745329)
  HA = idE and getValue(idE) or nil   -- GPS altitude at home (only used without "Alt")
end

-- GPS fix and home: the last 5+ sat fix before arming (FM sensor), else the first one
local function gps(f)
  if idG and oldFix then
    local _, current = getSourceValue(idG)
    oldFix = not current
  end
  local g = idG and getValue(idG)
  if type(g) ~= "table" then return end
  local la, lo = g.lat, g.lon
  if not (la and lo) or (la == 0 and lo == 0) or la > 90 or la < -90 or lo > 180 or lo < -180 then return end
  LA, LO = la, lo
  if oldFix then return end
  local s = idS and getValue(idS) or 0
  if idF then
    -- Disarmed: Betaflight appends '*', '!' or '?'; INAV sends "OK", "WAIT" or "!ERR".
    -- "!FS!" is sent armed or not: failsafe keeps the previous state.
    local arm = armed
    if f ~= "!FS!" then
      local c = type(f) == "string" and byte(f, -1)
      arm = c and c ~= 42 and c ~= 33 and c ~= 63 and f ~= "OK" and f ~= "WAIT" and f ~= "!ERR" or false
    end
    if arm and armed == false then            -- arming seen (never guessed mid-air)
      local cla, clo, r = CLA or la, CLO or lo, REHOME_M / 111195
      if not HLA or (abs(cla - HLA) < r and abs(clo - HLO) * COSH < r) then setHome(cla, clo) end
    end
    if not arm and s >= HOME_SATS then CLA, CLO = la, lo end
    armed = arm
  elseif not HLA and s >= HOME_SATS then
    setHome(la, lo)
  end
end

local function sample(t, full)
  if not (idQ and idP and idR and idY and idV and idA and idE and idZ and idH and idG and idS
      and idF and idC and idB and idM) and t - tRes > 200 then
    tRes = t                                  -- sensors appear once discovered: look again
    idQ = idQ or fid("RQly"); idP = idP or fid("Ptch"); idR = idR or fid("Roll")
    idY = idY or fid("Yaw"); idV = idV or fid("GSpd"); idA = idA or fid("Alt")
    idE = idE or fid("GAlt"); idZ = idZ or fid("VSpd"); idH = idH or fid("Hdg")
    idG = idG or fid("GPS"); idS = idS or fid("Sats"); idF = idF or fid("FM")
    idC = idC or fid("Curr"); idB = idB or fid("RxBt"); idM = idM or fid("Capa")
  end
  local q = idQ and getValue(idQ) or 0
  if q <= 0 then                              -- link gone (sensors read 0): hold the last packet
    oldFix = true
    if live then live, dirty = false, true end
    return
  end
  if not live then                            -- link up: show only what this quad sends
    live, seen, dirty = true, true, true
    P, RL, HDG, VN, REL, SPD, ALT, AMP, VLT, CAP, LA, LO, FM = nil
    sSPD, sALT, uALT, sAMP, sVLT, sDST, uDST, sCAP, sFM = "--", "--", "M", "--", "--", "--", "", "--", "--"
    if armed == false then HLA, HLO, CLA, CLO = nil end   -- lost while disarmed: new flight
  end                                         -- (lost while armed: same flight, home kept)
  tLive = t
  q = q - q % 1                               -- x - x % 1 = floor(x): exact, no C call
  if q ~= LQ then LQ, sLQ, dirty = q, fmt("LQ %d", q), true end
  local f = idF and getValue(idF)             -- flight mode: shown as sent, at most 9 chars
  if f ~= FM then
    FM, dirty = f, true
    sFM = type(f) == "string" and f ~= "" and (#f > 9 and sub(f, 1, 9) or f) or "--"
  end
  gps(f)
  if not full then return end
  local v
  if idP then                                 -- attitude: radians -> whole degrees
    v = getValue(idP) * -57.29578 * PITCH_DIR + 0.5; v = v - v % 1   -- BF, INAV send + = nose down
    if v ~= P then P, dirty = v, true end
    v = getValue(idR) * 57.29578 * ROLL_DIR + 0.5; v = v - v % 1
    if v ~= RL then RL, dirty = v, true end
  end
  if idV then
    v = getValue(idV) + 0.5; v = v - v % 1
    if v ~= SPD then SPD, sSPD, dirty = v, fmt("%d", v), true end
  end
  v = idA and getValue(idA) or (idE and HA and getValue(idE) - HA)
  if v then
    v = v + 0.5; v = v - v % 1
    if v ~= ALT then ALT, dirty = v, true; sALT, uALT = km(v) end
  end
  if idZ then                                 -- vertical speed -> chevron length, sqrt scale
    v = getValue(idZ) * 10 + 0.5; v = v - v % 1   -- 0.1 m/s; 20 px at 10 m/s, at least 4
    local n = 0
    if v >= 1 or v <= -1 then
      n = v < 0 and -v or v
      n = n < 100 and 20 * sqrt(n / 100) + 0.5 or 20; n = n - n % 1
      if n < 4 then n = 4 end
      if v < 0 then n = -n end
    end
    if n ~= VN then VN, dirty = n, true end
  end
  if idC then
    v = getValue(idC) * 10 + 0.5; v = v - v % 1
    if v ~= AMP then AMP, sAMP, dirty = v, fmt("%.1f", v / 10), true end
  end
  if idB then
    v = getValue(idB) * 10 + 0.5; v = v - v % 1
    if v ~= VLT then VLT, sVLT, dirty = v, fmt("%.1f", v / 10), true end
  end
  if idM then                                 -- capacity used: mAh -> Ah, 2 decimals
    v = getValue(idM) / 10 + 0.5; v = v - v % 1
    if v > 999999 then v = 999999 elseif v < -999999 then v = -999999 end
    if v ~= CAP then
      CAP, dirty = v, true
      local a = v < 0 and -v or v
      sCAP = fmt("%s%d.%02d", v < 0 and "-" or "", (a - a % 100) / 100, a % 100)
    end
  end
  v = idH and getValue(idH) or (idY and getValue(idY) * 57.29578)
  if v then
    v = (v + 0.5 - (v + 0.5) % 1) % 360
    if v ~= HDG then HDG, dirty = v, true end
  end
  if LA and HLA then                          -- home: distance, and direction off the nose
    local dy = (HLA - LA) * 111195
    local dl = HLO - LO
    if dl > 180 then dl = dl - 360 elseif dl < -180 then dl = dl + 360 end
    local dx = dl * 111195 * COSH
    local d = sqrt(dx * dx + dy * dy)
    local s, u = km(d)
    if s ~= sDST then sDST, uDST, dirty = s, u, true end
    v = nil                                   -- under 10 m the direction is GPS noise
    if HDG and d >= 10 then v = (atan2(dx, dy) * 57.29578 - HDG + 540.5) % 360; v = v - v % 1 - 180 end
    if v ~= REL then REL, dirty = v, true end
  end
end

-- ---------------------------------------------------------------- drawing
local function fage(s)                        -- at most 5 chars: the flag never reaches the clock
  if s < 60 then return fmt("%ds", s) end
  local m = (s - s % 60) / 60                 -- s is whole: exact
  if s < 600 then return fmt("%dm%02ds", m, s % 60) end
  if s < 3600 then return fmt("%dm", m) end
  local h = (s - s % 3600) / 3600
  if s < 36000 then return fmt("%dh%02dm", h, m % 60) end
  return fmt("%dh", h < 9999 and h or 9999)
end

-- Home arrow (9 px delta) in 16 directions: 3 shapes as rows of spans (y, x from, x to);
-- the other 13 are the same pixels turned by 90 deg and/or mirrored (checked by the tests).
local SPR = {
  [0] = { -4, 0, 0, -3, 0, 0, -2, -1, 1, -1, -1, 1, 0, -2, 2, 1, -2, 2, 2, -3, -1, 2, 1, 3,
    3, -3, -3, 3, 3, 3 },
  { -3, 1, 1, -2, 0, 1, -1, -1, 1, 0, -2, 2, 1, -3, 2, 2, -4, -4, 2, 0, 2, 3, 1, 2, 4, 2, 2 },
  { -2, 0, 2, -1, -2, 2, 0, -4, 2, 1, -2, 1, 2, -1, 1, 3, 0, 0, 4, 0, 0 },
}
local function delta(cx, cy, ang)
  local q = ang / 22.5 + 0.5; q = (q - q % 1) % 16
  local r, n, m = q % 4, (q - q % 4) / 4, false
  if r == 3 then r, n, m = 1, n + 1, true end
  if n > 3 then n = 0 end
  local s = SPR[r]
  for i = 1, #s, 3 do
    local y, a, b = s[i], s[i + 1], s[i + 2]
    if m then a, b = -b, -a end
    if n == 0 then fill(cx + a, cy + y, b - a + 1, 1, FRC)
    elseif n == 1 then fill(cx - y, cy + a, 1, b - a + 1, FRC)
    elseif n == 2 then fill(cx - b, cy - y, b - a + 1, 1, FRC)
    else fill(cx + y, cy - b, 1, b - a + 1, FRC) end
  end
end

local function house(x, y)                    -- 5x5 home glyph, top left at x, y
  fill(x + 2, y, 1, 1, FRC); fill(x + 1, y + 1, 3, 2, FRC); fill(x, y + 2, 5, 1, FRC)
  fill(x + 1, y + 3, 1, 2, FRC); fill(x + 3, y + 3, 1, 2, FRC); fill(x + 2, y + 4, 1, 1, FRC)
end

local function chev(x, y, d)                  -- 3x5 < or > (the TIN font has neither)
  for j = 0, 4 do
    local i = j < 2 and 2 - j or j - 2
    fill(d < 0 and x + i or x + 2 - i, y + j, 1, 1, FRC)
  end
end

-- speed / altitude: STD number + TIN unit on a black patch ending in a point at the aircraft
local function pointer(x, num, unit, right)
  local nw = wnum(num)
  local w = nw + 2 + 4 * #unit
  local bx = right and x - w + 1 or x
  local x0, x1 = bx - 1, bx + w + 1
  fill(x0, 26, x1 - x0 + 1, 11, ERS)
  for i = 1, 5 do fill(right and x0 - i or x1 + i, 26 + i, 1, 11 - 2 * i, ERS) end
  text(bx, 28, num, 0)
  text(bx + nw + 2, 30, unit, TIN)
end

local function small(y, num, unit)            -- SML number + TIN unit (bottoms aligned) on a black patch
  local nw = wnum(num)
  fill(0, y - 2, nw + 6 + 4 * #unit, 9, ERS)
  text(1, y, num, SML)
  text(nw + 4, y + 1, unit, TIN)
end

local LBL = { [-90] = "-90", [-60] = "-60", [30] = "30", [60] = "60", [90] = "90" }
local CMP = { [0] = "N", "3", "6", "E", "12", "15", "S", "21", "24", "W", "30", "33" }
local tClk, sClk = -1, ""

local function draw(t)
  clear()
  -- status strip: link quality (or how long lost), radio clock, flight mode
  if live then text(0, 1, sLQ, SML)
  elseif seen then text(1, 1, "LOST " .. fage((t - tLive - (t - tLive) % 100) / 100), SML + INV)
  else text(1, 1, "NO DATA", SML + INV) end
  local d = getDateTime()
  if d.min ~= tClk then tClk, sClk = d.min, fmt("%02d:%02d", d.hour, d.min) end
  text(53, 1, sClk, SML)
  text(127, 1, sFM, SML + RGT)

  -- attitude in x 0..121, y 9..53 (centre 60.5, 31): ground edge = -30 deg cruise line,
  -- 0.5 px/deg. In aircraft axes (u right, v down) ground is v >= v0.
  if P then
    local a = RL * 0.017453293
    local ca, sa = cos(a), sin(a)
    local v0 = (P + 30) * 0.5
    -- ground, one span per row; consecutive rows with the same span = one rectangle
    -- (one fill per step of the edge: the fewest rectangles that cover the ground)
    local yb, pa, pb = 9, 1, 0
    for y = 9, 53 do
      local r = v0 - (y - 31) * ca            -- ground where (x - 60.5) * sa >= r
      local xa, xb = 0, 121
      if sa > 0 then xa = 60.5 + r / sa; xa = xa + (-xa) % 1     -- ceil, floor: exact
      elseif sa < 0 then xb = 60.5 + r / sa; xb = xb - xb % 1    -- without a C call
      elseif r > 0 then xb = -1 end
      if xa < 0 then xa = 0 end
      if xb > 121 then xb = 121 end
      if xa > xb then xa, xb = 1, 0 end       -- empty row
      if xa ~= pa or xb ~= pb then
        if pa <= pb then fill(pa, yb, pb - pa + 1, y - yb, FRC) end
        yb, pa, pb = y, xa, xb
      end
    end
    if pa <= pb then fill(pa, yb, pb - pa + 1, 54 - yb, FRC) end
    -- true horizon (dotted, 15 px above the cruise line), clipped to the window's pixels
    local v = P * 0.5
    if v < 44 and v > -44 then
      local hx, hy = 60.5 + v * sa, 31 + v * ca      -- line: (hx + u ca, hy - u sa)
      local u0, u1 = -120, 120
      if ca ~= 0 then
        local p, q = (-0.49 - hx) / ca, (121.49 - hx) / ca
        if p > q then p, q = q, p end
        if p > u0 then u0 = p end
        if q < u1 then u1 = q end
      elseif hx < -0.49 or hx > 121.49 then u1 = -200 end
      if sa ~= 0 then
        local p, q = (hy - 53.49) / sa, (hy - 8.51) / sa
        if p > q then p, q = q, p end
        if p > u0 then u0 = p end
        if q < u1 then u1 = q end
      elseif hy < 8.51 or hy > 53.49 then u1 = -200 end
      if u0 <= u1 then                        -- x - x % 1 = floor(x), exact, no C call
        local x1, y1, x2, y2 = hx + u0 * ca + 0.5, hy - u0 * sa + 0.5, hx + u1 * ca + 0.5, hy - u1 * sa + 0.5
        line(x1 - x1 % 1, y1 - y1 % 1, x2 - x2 % 1, y2 - y2 % 1, DOT, FRC)
      end
    end
    -- ladder every 15 deg (black on the ground), labelled every 30, kept in y 10..41
    for th = -90, 90, 15 do
      v = (P - th) * 0.5
      if th ~= -30 and th ~= 0 and v <= 24 and v >= -24 then
        local px, py = 60.5 + v * sa, 31 + v * ca
        local e = 9 * sa
        if py - (e < 0 and -e or e) >= 10 and py + (e < 0 and -e or e) <= 38 then
          local hw = th % 30 == 0 and 9 or 4
          local x1, y1, x2, y2 = px - hw * ca + 0.5, py + hw * sa + 0.5, px + hw * ca + 0.5, py - hw * sa + 0.5
          line(x1 - x1 % 1, y1 - y1 % 1, x2 - x2 % 1, y2 - y2 % 1, SOL, th < -30 and ERS or FRC)
          local s = LBL[th]
          if s then
            local lx, ly = px + 12 * ca + 0.5, py - 12 * sa - 1.5
            lx, ly = lx - lx % 1, ly - ly % 1
            if lx >= 1 and lx + 4 * #s <= 121 and ly >= 10 and ly <= 48 then
              fill(lx - 1, ly - 1, 4 * #s + 2, 7, ERS)
              text(lx, ly, s, TIN)
            end
          end
        end
      end
    end
    -- cruise line label, right end
    local lx, ly = 61 + 45.5 * ca + v0 * sa, 24.5 - 45.5 * sa + v0 * ca
    lx, ly = lx - lx % 1, ly - ly % 1
    if lx >= 1 and lx <= 109 and ly >= 10 and ly <= 48 then
      fill(lx - 1, ly - 1, 14, 7, ERS)
      text(lx, ly, "-30", TIN)
    end
  end
  -- aircraft symbol: thick wings with stubs, black outline, centre square
  fill(44, 29, 14, 4, ERS); fill(55, 29, 3, 6, ERS); fill(45, 30, 12, 2, FRC); fill(56, 32, 1, 2, FRC)
  fill(65, 29, 14, 4, ERS); fill(65, 29, 3, 6, ERS); fill(66, 30, 12, 2, FRC); fill(66, 32, 1, 2, FRC)
  fill(59, 29, 5, 5, ERS); fill(60, 30, 3, 3, FRC)

  -- home: arrow (direction off the nose) + distance, centred on x 62, just above the tape
  local nw, uw = wnum(sDST), 4 * #uDST
  local w = 11 + nw + 2 + uw
  local bx = 63 - (w - w % 2) / 2
  fill(bx - 2, 42, w + 4, 12, ERS)
  if REL then delta(bx + 4, 47, REL) end
  text(bx + 10, 44, sDST, SML)
  if uDST ~= "" then text(bx + 12 + nw, 45, uDST, TIN) end

  -- heading tape y 54..63: ticks every 10 deg, N 3 6 E .. every 30, home house, lubber
  fill(0, 54, 128, 1, FRC)
  if HDG then
    for dd = (62 - HDG) % 10 - 62, 61, 10 do
      local hd, x = (HDG + dd) % 360, 62 + dd
      if hd % 30 == 0 then
        if (dd > 5 or dd < -5) and x > 2 and x < 121 then
          local s = CMP[hd / 30]
          text(x + 1 - 2 * #s, 58, s, TIN)
        end
        fill(x, 55, 1, 1, FRC)
      else
        fill(x, 55, 1, 2, FRC)
      end
    end
  end
  if REL then
    if REL <= 55 and REL >= -55 then
      fill(59 + REL, 56, 7, 7, ERS); house(60 + REL, 58)
    elseif REL < 0 then
      fill(0, 56, 11, 8, ERS); chev(1, 58, -1); house(5, 58)
    else
      fill(113, 56, 11, 8, ERS); house(113, 58); chev(120, 58, 1)
    end
  end
  fill(62, 54, 1, 10, FRC); fill(61, 55, 3, 1, FRC)

  -- pack voltage over the speed, current and capacity used under it; altitude pointer
  small(19, sVLT, "V")     -- patch y 17..25 touches the speed pointer (y 26)
  pointer(1, sSPD, "KMH", false)
  pointer(120, sALT, uALT, true)
  small(38, sAMP, "A")
  small(46, sCAP, "AH")   -- TIN has no lowercase

  -- vertical speed, x 123..127: zero level with the altitude (y 31), full at 10 m/s.
  -- Chevrons every 3 px up to the value: solid climbing, hollow sinking.
  fill(123, 9, 5, 45, ERS)
  if VN then
    fill(121, 31, 7, 1, FRC)
    local sg, k = VN < 0 and 1 or -1, VN < 0 and -VN or VN
    while k >= 3 do
      local y = 31 + sg * k
      fill(125, y, 1, 1, FRC)
      if sg < 0 then fill(124, y + 1, 3, 1, FRC)
      else fill(124, y - 1, 1, 1, FRC); fill(126, y - 1, 1, 1, FRC) end
      k = k - 3
    end
  end
end

-- ---------------------------------------------------------------- scheduler
local tDraw, tRun = -1000, -1000

local function run(event)
  local t = getTime()
  local back = t - tRun > 20                  -- screen (re)opened
  if back or t - tS >= SAMPLE_T then tS = t; sample(t, true) end
  if back or event ~= 0 or dirty or t - tDraw >= 100 then
    draw(t); tDraw = t; dirty = false
  end
  tRun = t
  return 0
end

local function background()
  local t = getTime()
  if t - tS >= BG_T then tS = t; sample(t, false) end
end

return { run = run, background = background }
