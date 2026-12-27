-- Recovr: crash-recovery QR code for EdgeTX 128x64 B&W radios (Jumper T20 V2)
-- Scan the QR with a phone camera -> Google Maps pin on the last known position.
-- Telemetry: ExpressLRS + Betaflight or INAV (sensors GPS, GAlt/Alt, Sats, FM).
-- (generated from a template: edit the settings below, not the tables)
-- Runs on EdgeTX 2.9/2.10 (Lua 5.2) and 2.11+ (Lua 5.3, 32-bit numbers).

-- ======================= settings =======================
local OLED      = true   -- true: OLED (lit pixel = white). false: classic LCD
local SAVE_FILE = "/SCRIPTS/TELEMETRY/recovr.dat" -- last fix, shown after a radio reboot (nil = off)
local SAVE_T    = 500    -- while live, the file is rewritten at most every 5 s (if moved)
local HOME_SATS = 5      -- satellites needed before a position may become "home"
local REENC_M   = 3      -- live QR is rebuilt only if the drone moved more than this (m)
local REENC_T   = 500    -- ...and at most every 500 x 10 ms = 5 s
local SAMPLE_T  = 40     -- telemetry sampling period, 10 ms ticks (must stay < 100)
local REHOME_M  = 30     -- lost within this of home = landed: a new link clears the position, arming = new home
-- ========================================================

local getValue, getTime, getFieldInfo = getValue, getTime, getFieldInfo
local byte, find, fmt, match = string.byte, string.find, string.format, string.match
local floor, sqrt, cos, abs = math.floor, math.sqrt, math.cos, math.abs
local bxor = bit32.bxor
local clear, text, fill, line = lcd.clear, lcd.drawText, lcd.drawFilledRectangle, lcd.drawLine
local TIN, SML, MID, DBL, INV, RGT, BLD = TINSIZE or 0x100, SMLSIZE, MIDSIZE, DBLSIZE, INVERS, RIGHT, BOLD
local FRC, ERS, DOT = FORCE, ERASE, DOTTED
local QBG, QFG = FRC, ERS                -- QR light background / dark modules
if not OLED then QBG, QFG = ERS, FRC end

-- ---------------------------------------------------------------- QR tables
-- V3 (29x29), ECC M (repairs 13 of 70 codewords), byte mode, mask 2, baked by tools/build.py.
-- Payload "maps.google.com/?q=" .. "lat,lon": the URL part never changes, so its 19
-- codewords are already in BASE and the RS state after them is in RS0.
local ORD  = "\200\009\199\000\192\009\191\000\184\009\183\000\176\009\175\000\133\016~\009}\016v\009u\016n\009m\016f\009e\016^\009]\016V\009U\016N\009M\016F\009E\016>\009=\016.\009-\016&\009%\016\030\009\029\016\022\009\021\016\014\009\013\016\006\009\005\016\005\004\005\010\013\004\013\010\021\004\021\010\029\004\029\010%\004%\010-\004-\010=\004=\010E\004E\010M\004M\010U\004U\010]\004]\010e\004e\010m\004m\010u\004u\010}\004}\010\133\004\133\010\141\004\141\010\149\004\149\010\157\004\157\010\165\004\165\010\173\004\173\010\181\004\181\010\189\004\189\010\197\004\197\010\205\004\205\010\213\004\213\010\221\004\221\010\229\004\229\010\229\009\228\000\221\009\220\000\213\009\212\000\205\009\204\000\197\009\196\000\189\009\188\000\181\009\180\000\173\009\172\000\165\009\164\000\157\009\156\000\149\009\148\000\141\009\140\000\133\009\132\000}\009|\000u\009t\000m\009l\000e\009d\000]\009\092\000U\009T\000M\009L\000E\009D\000=\009<\000-\009,\000%\009$\000\029\009\028\000\021\009\020\000\013\009\012\000\005\009\004\000\004\012\004\010\012\012\012\010\020\012\020\010\028\012\028\010$\012$\010,\012,\010<\012<\010D\012D\010L\012L\010T\012T\010\092\012\092\010d\012d\010l\012l\010t\012t\010|\012|\010\132\012\132\010\140\012\140\010\148\012\148\010\156\012\156\010\164\012\164\010\172\012\172\010\180\012\180\010\188\012\188\010\196\012\196\010\204\012\204\010\212\012\212\010\220\012\220\010\228\012\228\010\228\007\227\016\220\007\219\016\212\007\211\016\204\007\203\016\196\007\195\016\188\007\187\016\180\007\179\016\172\007\171\016\164\007\163\016\156\007\155\016\148\007\147\016\140\007\139\016\132\007\131\016|\007{\016t\007s\016l\007k\016d\007c\016\092\007[\016T\007S\016L\007K\016D\007C\016<\007;\016,\007+\016$\007#\016\028\007\027\016\020\007\019\016\012\007\011\016\004\007\003\016\003\012\003\006\011\012\011\006\019\012\019\006\027\012\027\006#\012#\006+\012+\006;\012;\006C\012C\006K\012K\006S\012S\006[\012[\006c\012c\006k\012k\006s\012s\006{\012{\006\131\012\131\006\139\012\139\006\147\012\147\006\155\012\155\006\163\012\163\006\171\012\171\006\179\012\179\006\187\012\187\006\195\012\195\006\203\012\203\006\211\012\211\006\219\012\219\006\227\012\227\006\163\009\162\016\155\009\154\016\147\009\146\016\139\009\138\016\131\009\130\016{\009z\016s\009r\016k\009j\016c\009b\016[\009Z\016S\009R\016K\009J\016J\010J\009R\010R\009Z\010Z\009b\010b\009j\010j\009r\010r\009z\010z\009\130\010\130\009\138\010\138\009\146\010\146\009\154\010\154\009\162\010\162\009\161\000\161\012\153\000\153\012\145\000\145\012\137\000\137\012\129\000\129\012y\000y\012q\000q\012i\000i\012a\000a\012Y\000Y\012Q\000Q\012I\000I\012I\010I\007Q\010Q\007Y\010Y\007a\010a\007i\010i\007q\010q\007y\010y\007\129\010\129\007\137\010"   -- 51 codewords x 8 bits x (nibble index, value+8)
local BASE = "\015\007\002\009\004\012\015\001\001\004\002\009\004\004\000\001\013\005\003\009\004\004\007\001\013\005\003\009\004\004\007\001\013\005\003\009\004\004\007\001\001\004\003\009\004\004\000\001\015\007\005\005\005\013\015\001\000\000\003\009\004\000\000\000\013\007\002\009\004\012\007\000\009\000\002\009\004\014\001\001\009\004\002\009\004\002\006\000\009\000\002\009\004\012\008\000\009\004\002\009\004\000\012\000\009\000\002\009\004\006\007\001\009\004\002\009\004\012\005\000\009\000\002\009\004\012\003\000\009\004\002\009\004\001\012\000\009\000\002\009\012\014\011\001\009\004\002\009\004\005\007\000\009\000\002\009\004\008\002\000\009\004\002\009\004\015\005\001\000\000\003\009\012\001\015\000\015\007\002\009\012\005\015\000\001\004\003\009\012\001\011\000\013\005\003\009\004\015\013\000\013\005\003\009\012\003\014\001\013\005\003\009\012\015\015\000\001\004\002\009\012\013\010\000\015\007\003\009\004\012\005\000"  -- 29 rows x 8 nibbles: function patterns, format, mask, URL
local EXPS = "\001\002\004\008\016 @\128\029:t\232\205\135\019&L\152-Z\180u\234\201\143\003\006\012\0240`\192\157'N\156%J\1485j\212\181w\238\193\159#F\140\005\010\020(P\160]\186i\210\185o\222\161_\190a\194\153/^\188e\202\137\015\030<x\240\253\231\211\187k\214\177\127\254\225\223\163[\182q\226\217\175C\134\017\034D\136\013\0264h\208\189g\206\129\031>|\248\237\199\147;v\236\197\1513f\204\133\023.\092\184m\218\169O\158!B\132\021*T\168M\154)R\164U\170I\1469r\228\213\183s\230\209\191c\198\145?~\252\229\215\179{\246\241\255\227\219\171K\1501b\196\1497n\220\165W\174A\130\0252d\200\141\007\014\0288p\224\221\167S\166Q\162Y\178y\242\249\239\195\155+V\172E\138\009\018$H\144=z\244\245\247\243\251\235\203\139\011\022,X\176}\250\233\207\131\0276l\216\173G\142\001\002\004\008\016 @\128\029:t\232\205\135\019&L\152-Z\180u\234\201\143\003\006\012\0240`\192\157'N\156%J\1485j\212\181w\238\193\159#F\140\005\010\020(P\160]\186i\210\185o\222\161_\190a\194\153/^\188e\202\137\015\030<x\240\253\231\211\187k\214\177\127\254\225\223\163[\182q\226\217\175C\134\017\034D\136\013\0264h\208\189g\206\129\031>|\248\237\199\147;v\236\197\1513f\204\133\023.\092\184m\218\169O\158!B\132\021*T\168M\154)R\164U\170I\1469r\228\213\183s\230\209\191c\198\145?~\252\229\215\179{\246\241\255\227\219\171K\1501b\196\1497n\220\165W\174A\130\0252d\200\141\007\014\0288p\224\221\167S\166Q\162Y\178y\242\249\239\195\155+V\172E\138\009\018$H\144=z\244\245\247\243\251\235\203\139\011\022,X\176}\250\233\207\131\0276l\216\173G\142"  -- GF(256) antilog, doubled
local LOGS = "\000\001\025\0022\026\198\003\2233\238\027h\199K\004d\224\0144\141\239\129\028\193i\248\200\008Lq\005\138e/\225$\015!5\147\142\218\240\018\130E\029\181\194}j'\249\185\201\154\009xM\228r\166\006\191\139bf\2210\253\226\152%\179\016\145\034\1366\208\148\206\143\150\219\189\241\210\019\092\1318F@\030B\182\163\195H~nk:(T\250\133\186=\202^\155\159\010\021y+N\212\229\172s\243\167W\007p\192\247\140\128c\013gJ\222\2371\197\254\024\227\165\153w&\184\180|\017D\146\217# \137.7?\209[\149\188\207\205\144\135\151\178\220\252\190a\242V\211\171\020*]\158\132<9SGmA\162\031-C\216\183{\164v\196\023I\236\127\012o\246l\161;R)\157U\170\251`\134\177\187\204>Z\203Y_\176\156\169\160Q\011\245\022\235zu,\215O\174\213\233\230\231\173\232t\214\244\234\168PX\175"  -- GF(256) log
local RS0  = "wE\140\163\151\209\1583h\165\232\176\160Q\0301\156\136\246 \249h\128\002\023z3R\013dC\173\186\021\189\166[fOZ\2257v\026-\146\025\251%9f\246\2427\173\011U\196F\231\172\175e~\248k&%\218\195\022\171\131%y\152,u\182 ,\204\129\184b\193y\172\214\168\023`\217#0Q\205\025c\182\220\163]\249z\025\178\152\224<\014\171\027\169\030\207;}\197)\019\250\189\210^\030.\238\206p>\0143_4@*\141\206\170\173\025\212v:/\249hf`\190\141\139\213\191\252"   -- RS register after the URL, for 15..20 coordinate chars
local NS = {[0]="0000","1000","0100","1100","0010","1010","0110","1110",
            "0001","1001","0101","1101","0011","1011","0111","1111"}

local V, B = {}, nil             -- variable codewords, nibble matrix
local Q, nQ = {}, 0              -- packed rectangles (x + 64y + 4096w + 262144h)
local SS, SE, SI, gen, sC = {}, {}, {}, 0, 0   -- vertical merge state (array part, keys 1..31)
for i = 1, 31 do SS[i], SE[i], SI[i] = 0, 0, 0 end

-- phase 1: "lat,lon" -> the 25 variable data codewords -> 26 Reed-Solomon codewords
local function encA(c)
  local m = #c                            -- 15..20 chars, payload = 19 + m bytes
  V[1] = (m + 3) % 16 * 16 + 6            -- codeword 1: low length nibble + 'm' high nibble
  local prev = 13                         -- low nibble of '='
  for i = 1, m do
    local b = byte(c, i)
    local lo = b % 16
    V[i + 1] = prev * 16 + (b - lo) / 16
    prev = lo
  end
  V[m + 2] = prev * 16                    -- low nibble + 4-bit terminator
  local pad = 236
  for i = m + 3, 25 do V[i] = pad; pad = 253 - pad end
  local o = (m - 15) * 26                 -- precomputed register after the URL
  V[26],V[27],V[28],V[29],V[30],V[31],V[32],V[33],V[34],V[35],V[36],V[37],V[38] = byte(RS0, o + 1, o + 13)
  V[39],V[40],V[41],V[42],V[43],V[44],V[45],V[46],V[47],V[48],V[49],V[50],V[51] = byte(RS0, o + 14, o + 26)
end

-- phase 1b, 1c: Reed-Solomon over data codewords i0..i1 (half each frame: halves the peak)
local function encR(i0, i1)
  local e1,e2,e3,e4,e5,e6,e7,e8,e9,e10,e11,e12,e13,e14,e15,e16,e17,e18,e19,e20,e21,e22,e23,e24,e25,e26 = V[26],V[27],V[28],V[29],V[30],V[31],V[32],V[33],V[34],V[35],V[36],V[37],V[38],V[39],V[40],V[41],V[42],V[43],V[44],V[45],V[46],V[47],V[48],V[49],V[50],V[51]
  for i = i0, i1 do
    local f = bxor(V[i], e1)
    if f == 0 then
      e1,e2,e3,e4,e5,e6,e7,e8,e9,e10,e11,e12,e13,e14,e15,e16,e17,e18,e19,e20,e21,e22,e23,e24,e25,e26 = e2,e3,e4,e5,e6,e7,e8,e9,e10,e11,e12,e13,e14,e15,e16,e17,e18,e19,e20,e21,e22,e23,e24,e25,e26,0
    else
      local l = byte(LOGS, f) + 1
      e1 = bxor(e2, byte(EXPS, l + 173))
      e2 = bxor(e3, byte(EXPS, l + 125))
      e3 = bxor(e4, byte(EXPS, l + 158))
      e4 = bxor(e5, byte(EXPS, l + 2))
      e5 = bxor(e6, byte(EXPS, l + 103))
      e6 = bxor(e7, byte(EXPS, l + 182))
      e7 = bxor(e8, byte(EXPS, l + 118))
      e8 = bxor(e9, byte(EXPS, l + 17))
      e9 = bxor(e10, byte(EXPS, l + 145))
      e10 = bxor(e11, byte(EXPS, l + 201))
      e11 = bxor(e12, byte(EXPS, l + 111))
      e12 = bxor(e13, byte(EXPS, l + 28))
      e13 = bxor(e14, byte(EXPS, l + 165))
      e14 = bxor(e15, byte(EXPS, l + 53))
      e15 = bxor(e16, byte(EXPS, l + 161))
      e16 = bxor(e17, byte(EXPS, l + 21))
      e17 = bxor(e18, byte(EXPS, l + 245))
      e18 = bxor(e19, byte(EXPS, l + 142))
      e19 = bxor(e20, byte(EXPS, l + 13))
      e20 = bxor(e21, byte(EXPS, l + 102))
      e21 = bxor(e22, byte(EXPS, l + 48))
      e22 = bxor(e23, byte(EXPS, l + 227))
      e23 = bxor(e24, byte(EXPS, l + 153))
      e24 = bxor(e25, byte(EXPS, l + 145))
      e25 = bxor(e26, byte(EXPS, l + 218))
      e26 = byte(EXPS, l + 70)
    end
  end
  V[26],V[27],V[28],V[29],V[30],V[31],V[32],V[33],V[34],V[35],V[36],V[37],V[38],V[39],V[40],V[41],V[42],V[43],V[44],V[45],V[46],V[47],V[48],V[49],V[50],V[51] = e1,e2,e3,e4,e5,e6,e7,e8,e9,e10,e11,e12,e13,e14,e15,e16,e17,e18,e19,e20,e21,e22,e23,e24,e25,e26
end

-- phase 2: place the 408 variable bits (XOR with the mask is pre-folded into ORD)
local function encB()
  B = {}
  for o = 0, 224, 8 do                    -- 8 at a time: keeps the Lua stack small
    B[o+1], B[o+2], B[o+3], B[o+4], B[o+5], B[o+6], B[o+7], B[o+8] = byte(BASE, o + 1, o + 8)
  end
  local p = 1
  for i = 1, 51 do
    local b = V[i]
    local k1,v1,k2,v2,k3,v3,k4,v4,k5,v5,k6,v6,k7,v7,k8,v8 = byte(ORD, p, p + 15)
    p = p + 16
    if b > 127 then B[k1] = B[k1] + v1 - 8; b = b - 128 end
    if b > 63 then B[k2] = B[k2] + v2 - 8; b = b - 64 end
    if b > 31 then B[k3] = B[k3] + v3 - 8; b = b - 32 end
    if b > 15 then B[k4] = B[k4] + v4 - 8; b = b - 16 end
    if b > 7 then B[k5] = B[k5] + v5 - 8; b = b - 8 end
    if b > 3 then B[k6] = B[k6] + v6 - 8; b = b - 4 end
    if b > 1 then B[k7] = B[k7] + v7 - 8; b = b - 2 end
    if b > 0 then B[k8] = B[k8] + v8 - 8 end
  end
end

-- phase 3: dark runs per row, identical runs on consecutive rows merged.
-- Rows o0/8..o1/8, in two calls (halves the peak); n and the row stamp carry over.
local function encC(o0, o1)
  local n, st = nQ, sC
  if o0 == 0 then gen = gen + 1; n, st = 0, gen * 32 end
  for o = o0, o1, 8 do
    local s = NS[B[o+1]]..NS[B[o+2]]..NS[B[o+3]]..NS[B[o+4]]..NS[B[o+5]]..NS[B[o+6]]..NS[B[o+7]]..NS[B[o+8]]
    local i, y = 1, o * 16                -- y = 2 px * row * 64
    while true do
      local p, q = find(s, "1+", i)
      if not p then break end
      if SS[p] == st - 1 and SE[p] == q then
        local j = SI[p]
        Q[j] = Q[j] + 524288              -- one more row: h += 2 px
      else
        n = n + 1
        Q[n] = 2 * p - 2 + y + 8192 * (q - p + 1) + 524288
        SI[p], SE[p] = n, q
      end
      SS[p] = st
      i = q + 2
    end
    st = st + 1
  end
  nQ, sC = n, st
end

local function drawQR(x0, y0)
  fill(x0 - 3, y0 - 3, 64, 64, QBG)
  for i = 1, nQ do
    local v = Q[i]
    local x = v % 64; v = (v - x) / 64
    local y = v % 64; v = (v - y) / 64
    local w = v % 64
    fill(x0 + x, y0 + y, w, (v - w) / 64, QFG)
  end
end

-- ---------------------------------------------------------------- telemetry
local idG, idA, idS, idF, idQ, tRes = nil, nil, nil, nil, nil, -1000
local LA, LO, DALT, SATS = nil, nil, nil, 0   -- last fix, alt above home, sats
local HLA, HLO, HA, COSH                      -- home
local CLA, CLO                                -- home candidate (while disarmed)
local live, armed, dirty = false, nil, true   -- armed: nil until the FM sensor tells
local noFix, flew = false, false
local tFix, tS, saved = 0, -1000, nil         -- saved: "hh:mm" while showing the SD file
local oldFix = true
local tSv, SLA, SLO = -100000, nil, nil       -- last save: time, position
local ph, PAY, PLA, PLO, QLA, QLO, tEnc = 0, nil, nil, nil, nil, nil, -100000

local function fid(n) local f = getFieldInfo(n) return f and f.id end

local function fcoord(v)                      -- 5 decimals (~1 m), no %f needed
  local s = ""
  if v < 0 then s = "-"; v = -v end
  local d = v - v % 1                         -- x - x % 1 rounds down: exact, no C call
  local f = (v - d) * 100000 + 0.5; f = f - f % 1
  if f > 99999 then d = d + 1; f = 0 end
  return fmt("%s%d.%05d", s, d, f)
end

local function save()
  if not (SAVE_FILE and LA) or noFix then return end
  local f = io.open(SAVE_FILE, "w")
  if not f then return end
  local d = getDateTime()
  io.write(f, fcoord(LA).." "..fcoord(LO).." "..(HLA and fcoord(HLA).." "..fcoord(HLO) or "0 0")
    .." "..floor((DALT or 0) + 0.5)..fmt(" %02d:%02d", d.hour, d.min))
  io.close(f)
  tSv, SLA, SLO = getTime(), LA, LO
end

local function setHome(la, lo, a)
  HLA, HLO, HA = la, lo, a
  COSH = cos(la * 0.01745329)
end

local function nearHome(la, lo)
  local r = REHOME_M / 111195
  return HLA and abs(la - HLA) < r and abs(lo - HLO) * COSH < r
end

local function sample(t)
  if not (idG and idA and idS and idF and idQ) and t - tRes > 200 then
    tRes = t
    idG = idG or fid("GPS"); idA = idA or fid("GAlt") or fid("Alt")
    idS = idS or fid("Sats"); idF = idF or fid("FM"); idQ = idQ or fid("RQly")
  end
  if not idG then return end
  if oldFix then
    local _, current = getSourceValue(idG)
    oldFix = not current
  end
  local g = getValue(idG)
  if type(g) ~= "table" then                  -- link lost: freeze last packet
    oldFix = true
    if live then live = false; dirty = true; save() end
    return
  end
  if not live then                            -- a quad is linked: show only what it sends
    live, dirty, CLA, CLO, ph = true, true, nil, nil, 0
    local landed = LA and (armed == false and not flew or nearHome(LA, LO))
    if saved or armed == false then           -- SD fix, or link lost while disarmed (new pack,
      HLA, HLO, HA, DALT = nil                -- new quad, radio off between flights): new
    end                                       -- flight. Lost while armed: same flight, home kept
    if landed then LA, LO, QLA, saved = nil end
    noFix, flew = true, LA and flew
  end
  local s = idS and getValue(idS) or 0
  if s ~= SATS then SATS, dirty = s, true end
  local la, lo = g.lat, g.lon
  if oldFix or not la or (la == 0 and lo == 0) or la > 90 or la < -90 or lo > 180 or lo < -180 then return end
  if noFix then QLA, saved, noFix, ph = nil, nil, false, 0 end
  local a = idA and getValue(idA) or 0
  if la ~= LA or lo ~= LO then dirty = true end
  LA, LO, tFix = la, lo, t
  if idF then
    local f = getValue(idF)
    -- Disarmed: Betaflight appends '*' (4.4: always; newer: ready to arm), '!' (arming
    -- disabled) or '?' (GPS rescue not ready); INAV sends "OK", "WAIT" or "!ERR". Newer BF
    -- sends "!FS!" armed or not, so failsafe keeps the previous state.
    local c = type(f) == "string" and byte(f, -1)
    local arm = armed
    if f ~= "!FS!" then
      arm = c and c ~= 42 and c ~= 33 and c ~= 63 and f ~= "OK" and f ~= "WAIT" and f ~= "!ERR" or false
    end
    if arm and armed == false then            -- arming seen (never guessed mid-air)
      local cla, clo = CLA or la, CLO or lo
      if not HLA or nearHome(cla, clo) then
        setHome(cla, clo, a)                  -- last 5+ sat fix before arming; FC zeroes alt now
      else
        HA = a - (DALT or 0)                  -- re-arm (turtle): keep home, FC re-zeroed alt
      end
    end
    if arm then
      if HA then DALT = a - HA end
    elseif s >= HOME_SATS then
      CLA, CLO = la, lo
    end
    if armed ~= arm then                      -- arm: new home; disarm (landed or
      dirty = true                            -- crashed): store it now
      if armed then save() end
    end
    armed, flew = arm, flew or arm
  elseif not HA then                           -- no FM sensor: first good fix of this session is home
    if s >= HOME_SATS then setHome(la, lo, a); dirty = true end
  else
    DALT = a - HA
  end
  if t - tSv >= SAVE_T and (LA ~= SLA or LO ~= SLO) then save() end
end

-- ---------------------------------------------------------------- formatting
local function fdist(d)
  local k                                     -- whole k: (k - k % n) / n is exact
  if d < 999.5 then k = d + 0.5; return fmt("%dm", k - k % 1) end
  if d < 9995 then k = d / 10 + 0.5; k = k - k % 1 return fmt("%d.%02dkm", (k - k % 100) / 100, k % 100) end
  if d < 99950 then k = d / 100 + 0.5; k = k - k % 1 return fmt("%d.%dkm", (k - k % 10) / 10, k % 10) end
  k = d / 1000 + 0.5
  return fmt("%dkm", k - k % 1)
end

local function fage(s)                        -- at most 5 chars, same as preflt
  if s < 60 then return fmt("%ds", s) end
  local m = (s - s % 60) / 60                 -- s is whole: exact
  if s < 600 then return fmt("%dm%02ds", m, s % 60) end
  if s < 3600 then return fmt("%dm", m) end
  local h = (s - s % 3600) / 3600
  if s < 36000 then return fmt("%dh%02dm", h, m % 60) end
  return fmt("%dh", h < 9999 and h or 9999)
end

local qLQ, sLQ                                -- last LQ shown and its text
local function draw(t)
  clear()
  local fix, qr = LA ~= nil, QLA ~= nil
  local lost = fix and not live
  local lat, lon, dist, brg, alt, age = "--", "--", "--", "", "--", ""
  local st = saved and "SAVED" or (fix and "LOST" or "NO DATA")
  if live then                                -- linked: the link quality, as preflt and flight
    local q = idQ and getValue(idQ) or 0
    if q ~= qLQ then qLQ, sLQ = q, fmt("LQ %d", q - q % 1) end   -- a new string only on change
    st = sLQ
  end
  if fix then
    lat, lon = fcoord(LA), fcoord(LO)
    local s = (t - tFix - (t - tFix) % 100) / 100
    age = saved or (live and s == 0 and "" or fage(s))   -- LIVE: hidden while the fix is current
  end
  if fix and HLA then
    local dy = (LA - HLA) * 111195
    local dl = LO - HLO
    if dl > 180 then dl = dl - 360 elseif dl < -180 then dl = dl + 360 end
    local dx = dl * 111195 * COSH
    local d = sqrt(dx * dx + dy * dy)
    dist = fdist(d)
    if d >= 10 and d < 1000000 then           -- no bearing past 1000 km (no room)
      local ax, ay = abs(dx), abs(dy)
      local ns, ew = dy >= 0 and "N" or "S", dx >= 0 and "E" or "W"
      brg = ax < 0.4142 * ay and ns or (ay < 0.4142 * ax and ew or ns .. ew)
    end
  end
  if DALT then
    local h = DALT + 0.5; h = h - h % 1
    local sg = h > 0 and "+" or (h < 0 and "-" or "")
    h = abs(h)
    if h < 1000 then alt = fmt("%s%dm", sg, h)
    else h = h / 100 + 0.5; h = h - h % 1; alt = fmt("%s%d.%dk", sg, (h - h % 10) / 10, h % 10) end
  end
  local sats = (live and oldFix or saved and not live) and "--" or fmt("%d", SATS - SATS % 1)   -- sats are not in the file
  local distb = brg == "" and dist or dist .. " " .. brg
  local aged = age ~= ""
  if qr then drawQR(67, 3) else
    if not fix then
      text(84, 25, "NO", SML)
      if live then
        text(85, 33, "FIX", SML)
      else
        text(83, 33, "GPS", SML)
      end
    end
  end
  if live then
    text(0, 1, st, SML)
    if aged then
      text(61, 1, age, SML+RGT)
    end
  else
    if fix then
      text(1, 1, st.." "..age, SML+INV)
    else
      text(1, 1, st, SML+INV)
    end
  end
  text(0, 12, "LAT", TIN)
  text(61, 11, lat, SML+RGT)
  text(0, 21, "LON", TIN)
  text(61, 20, lon, SML+RGT)
  line(0, 30, 61, 30, DOT, FRC)
  text(0, 35, "DIST", TIN)
  text(61, 34, distb, SML+RGT)
  text(0, 45, "ALT", TIN)
  text(61, 44, alt, SML+RGT)
  text(0, 55, "SATS", TIN)
  text(61, 54, sats, SML+RGT)
end

-- ---------------------------------------------------------------- QR scheduler
local tDraw, tRun = -1000, -1000

local function run(event)
  local t = getTime()
  if t - tS >= SAMPLE_T then tS = t; sample(t) end
  local due = event ~= 0 or t - tRun > 20 or t - tDraw >= 100 or (dirty and t - tDraw >= 50)
  tRun = t
  -- A QR phase runs alone in its call: a due redraw goes first and the phase waits a call,
  -- except encC's second half (Q is half built until it ends): the redraw then waits a call.
  if ph == 5 or (ph > 0 and not due) then
    if due then tDraw = t - 100 end
    if ph == 1 then encA(PAY); encR(2, 13); ph = 2
    elseif ph == 2 then encR(14, 25); ph = 3
    elseif ph == 3 then encB(); ph = 4
    elseif ph == 4 then encC(0, 112); ph = 5
    else encC(120, 224); B = nil; ph = 0; QLA, QLO = PLA, PLO; dirty = true end
    return 0
  end
  if ph == 0 and LA and (LA ~= QLA or LO ~= QLO) then
    local go = not QLA or not live or noFix
    if not go and t - tEnc >= REENC_T then
      local dy = abs(LA - QLA) * 111195
      local dx = abs(LO - QLO) * 111195 * cos(LA * 0.01745329)
      go = dx > REENC_M or dy > REENC_M
    end
    if go then
      PLA, PLO, tEnc = LA, LO, t
      PAY = fcoord(LA)..","..fcoord(LO)
      ph = 1
    end
  end
  if due then draw(t); tDraw = t; dirty = false end
  return 0
end

local function background()
  local t = getTime()
  if t - tS >= SAMPLE_T then tS = t; sample(t) end
end

local function init()                         -- radio (re)boot: show the last saved fix
  local f = SAVE_FILE and io.open(SAVE_FILE, "r")
  if not f then return end
  local s = io.read(f, 96)
  io.close(f)
  if not s then return end
  local a, b, c, d, e, hm = match(s, "(%S+) (%S+) (%S+) (%S+) (%S+) (%S+)")
  local function ok(v, m) v = tonumber(v) return v and v >= -m and v <= m and v end  -- nil, NaN, inf out
  a, b, c, d, e = ok(a, 90), ok(b, 180), ok(c, 90), ok(d, 180), ok(e, 99999)
  if a and b and (a ~= 0 or b ~= 0) then
    flew = true
    LA, LO, DALT, saved = a, b, e or nil, match(hm, "^%d%d:%d%d$") and hm or "--:--"
    if c and d and (c ~= 0 or d ~= 0) then setHome(c, d, nil) end  -- for distance only
  end
end

return { init = init, run = run, background = background }
