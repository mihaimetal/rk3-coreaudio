// Round-trip check for Config.swift: make -C mapper test
import Foundation

let sample = """
# comment
channel = 3
output = both
button 1 = toggle cc 20
button 2 = hold cc 21 long 30 time 400   # trailing comment
button 3 = tap cc 22 long 31
button 4 = off
button 6 = toggle note 60 ch 5 value 100 rest 1 up led in
button 7 = trigger program value 7
button 8 = inc cc 30 min 2 max 4 step -1 wrap
button 9 = start
pedal treadle = cc 11 calibMin 40 calibMax 270 switch 9 son 5 soff 3
pedal exp1 = off calibMin 10 calibMax 900
pedal exp2 = pitchbend ch 2 min 16383 max 0 dead 5 calibMin 0 calibMax 1023
bogus line
"""
let c = RK3Config.parse(sample)
assert(c.channel == 3 && c.output == .both)
assert(c.buttons[0] == ButtonMap(mode: .toggle, cc: 20))
assert(c.buttons[1] == ButtonMap(mode: .hold, cc: 21, longCC: 30, timeMs: 400))
assert(c.buttons[2] == ButtonMap(mode: .tap, cc: 22, longCC: 31, timeMs: 350))
assert(c.buttons[3].type == .off)
assert(c.buttons[4] == ButtonMap(cc: 24))   // untouched lines keep defaults
assert(c.buttons[5] == ButtonMap(mode: .toggle, type: .note, cc: 60, channel: 5, value: 100, rest: 1, onUp: true, ledIn: true))
assert(c.buttons[6].mode == .trigger && c.buttons[6].type == .program && c.buttons[6].value == 7)
assert(c.buttons[7].mode == .inc && c.buttons[7].min == 2 && c.buttons[7].max == 4 && c.buttons[7].step == -1 && c.buttons[7].wrap)
assert(c.buttons[8].type == .start && c.buttons[8].mode == .trigger)   // no value to gate or toggle
assert(c.pedals[.treadle]! == PedalMap(cc: 11, calibMin: 40, calibMax: 270, switchCC: 9))
assert(c.pedals[.exp1]!.enabled == false && c.pedals[.exp1]!.calibMax == 900)
let e2 = c.pedals[.exp2]!
assert(e2.type == .pitchbend && e2.channel == 2 && e2.outMin == 16383 && e2.outMax == 0 && e2.dead == 5)
assert(RK3Config.parse(c.serialized()) == c, "serialize/parse round trip")
assert(RK3Config.parse("") == RK3Config())
assert(RK3Config().serialized().contains("button 1 = cc 20\n"), "a default mapping stays in the old short form")
var bad = RK3Config(); bad.pedals[.exp2]!.calibMin = 500; bad.pedals[.exp2]!.calibMax = 100
assert(RK3Config.parse(bad.serialized()).pedals[.exp2]!.calibMax > 500, "min >= max is fixed on write")

// A Controller Editor template, cut down to one of each kind.
let ni = """
<?xml version="1.0" encoding="UTF-8" standalone="no" ?>
<ni-controller-midi-map version="1">
  <midi-map name="Default" port="internal" type="Guitar Rig">
    <controls>
      <pedal id="Pedal"><controller>4</controller><channel>0</channel><min>0</min><max>127</max><default>0</default></pedal>
      <pedal id="PedalPlug1"><controller>16</controller><channel>0</channel><min>127</min><max>0</max></pedal>
      <footswitch id="Fsw1"><controller>80</controller><channel>0</channel><off>0</off><on>127</on><behavior>toogle</behavior><reaction>ondown</reaction></footswitch>
      <footswitch id="Fsw2"><note>36</note><channel>0</channel><off>0</off><on>100</on><behavior onIfDown="on">gate</behavior><reaction>onup</reaction></footswitch>
      <footswitch id="Fsw3"><disabled/><controller>82</controller><channel>0</channel></footswitch>
      <footswitch id="PedalSwitch"><controller>64</controller><channel>0</channel><off>0</off><on>127</on><behavior>toogle</behavior><reaction>ondown</reaction></footswitch>
    </controls>
  </midi-map>
</ni-controller-midi-map>
"""
var base = RK3Config(); base.pedals[.treadle]!.calibMin = 55
let n = RK3Config.importNI(Data(ni.utf8), base: base)!
assert(n.channel == 1 && n.buttons[0].channel == nil, "one shared channel becomes the global one")
assert(n.buttons[0].mode == .toggle && n.buttons[0].cc == 80 && n.buttons[0].ledIn)
assert(n.buttons[1].type == .note && n.buttons[1].cc == 36 && n.buttons[1].value == 100 && !n.buttons[1].ledIn && n.buttons[1].onUp)
assert(n.buttons[2].type == .off)
assert(n.buttons[8].cc == 64 && n.buttons[8].mode == .toggle)
assert(n.pedals[.treadle]!.cc == 4 && n.pedals[.treadle]!.calibMin == 55 && n.pedals[.treadle]!.outMax == nil)
assert(n.pedals[.exp1]!.cc == 16 && n.pedals[.exp1]!.outMin == 127 && n.pedals[.exp1]!.outMax == 0)
assert(RK3Config.importNI(Data("not xml".utf8)) == nil)

// a footswitch in a jack, the display setting, and NI's factory mapping
let j = RK3Config.parse("display = program\njack exp2 = toggle cc 50 ch 3 calibMin 5 calibMax 900\npedal exp1 = cc 12 calibMin 0 calibMax 1023\n")
assert(j.display == .program)
assert(j.jackSwitch[.exp2] == ButtonMap(mode: .toggle, cc: 50, channel: 3) && j.jackSwitch[.exp1] == nil)
assert(j.pedals[.exp2]!.calibMin == 5 && j.pedals[.exp2]!.calibMax == 900)
assert(j.serialized().contains("jack exp2 = toggle cc 50 ch 3 calibMin 5 calibMax 900\n") && !j.serialized().contains("pedal exp2"))
assert(RK3Config.parse(j.serialized()) == j)
let d = RK3Config.niDefaults(base: base)
assert(d.buttons[0] == ButtonMap(mode: .toggle, cc: 80, ledIn: true) && d.buttons[4].cc == 76 && d.buttons[8].cc == 64)
assert(d.pedals[.treadle]!.cc == 4 && d.pedals[.treadle]!.calibMin == 55 && d.pedals[.exp2]!.cc == 17)
assert(RK3Config.parse(d.serialized()) == d)
print("config tests passed")
