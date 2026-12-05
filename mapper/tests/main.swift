// Round-trip check for Config.swift: make -C mapper test
let sample = """
# comment
channel = 3
button 1 = toggle cc 20
button 2 = hold cc 21 long 30 time 400   # trailing comment
button 3 = tap cc 22 long 31
button 4 = off
pedal treadle = cc 11 calibMin 40 calibMax 270 switch 9 son 5 soff 3
pedal exp1 = off calibMin 10 calibMax 900
bogus line
"""
let c = RK3Config.parse(sample)
assert(c.channel == 3)
assert(c.buttons[0] == ButtonMap(mode: .toggle, cc: 20))
assert(c.buttons[1] == ButtonMap(mode: .hold, cc: 21, longCC: 30, timeMs: 400))
assert(c.buttons[2] == ButtonMap(mode: .tap, cc: 22, longCC: 31, timeMs: 350))
assert(c.buttons[3].mode == .off)
assert(c.buttons[4] == ButtonMap(cc: 24))   // untouched lines keep defaults
assert(c.pedals[.treadle]! == PedalMap(cc: 11, calibMin: 40, calibMax: 270, switchCC: 9))
assert(c.pedals[.exp1]!.enabled == false && c.pedals[.exp1]!.calibMax == 900)
assert(RK3Config.parse(c.serialized()) == c, "serialize/parse round trip")
assert(RK3Config.parse("") == RK3Config())
var bad = RK3Config(); bad.pedals[.exp2]!.calibMin = 500; bad.pedals[.exp2]!.calibMax = 100
assert(RK3Config.parse(bad.serialized()).pedals[.exp2]!.calibMax > 500, "min >= max is fixed on write")
print("config tests passed")
