# Complete AASD-15A Pn/Fn register checklist

Updated 16 November 2026. All 220 Pn identifiers (Pn000-Pn219), including reserved slots, and all 13 Fn actions (Fn000-Fn012). Actual M0-M5 readbacks are unknown until recorded. This is a catalogue and audit worksheet, not a full-drive preset.

See [firmware requirements and homing](AASD15A_DRIVE_SETTINGS.md) and [editable six-drive readback CSV](AASD15A_PARAMETER_READBACK.csv). Names are normalized from the vendor's cncdrive manual (not in the repository), PDF pages 38-45, with critical meanings checked against individual detail pages. Factory defaults/ranges are intentionally not copied from its inconsistent summary table. Fn list is PDF page 28. Page numbers are PDF viewer pages, starting at 1.

| Parameter | Function | Firmware setting / reference | Disposition | PDF page |
|---|---|---|---|---|
| Pn000 | Parameter initialization permission |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn001 | Motor model code |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn002 | Control mode | 2 | Required: external STEP/DIR position control | 38 |
| Pn003 | Servo-enable source | 0 | Required R14 design: external SON; verify drive enable polarity before use | 38 |
| Pn004 | Servo-disable stopping mode |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn005 | Servo-disable deceleration time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn006 | Forward/reverse travel-limit enable |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn007 | Travel-limit stop deceleration time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn008 | Internal around are torque limit (CCW) |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn009 | Around inside the torque limit (the CW) |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn010 | External around are torque limit (CCW) |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn011 | Around outside the torque limit (the CW) |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn012 | Forward (CCW) torque overload alarm level 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn013 | Inversion (the CW) torque overload alarm level 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn014 | Torque overload alarm detection 1 time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn015 | Overload 2 testing time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn016 | Encoder-output divider numerator DA |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn017 | Encoder-output divider denominator DB |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn018 | Encoder-output AB phase logic |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn019 | Rated-current setting |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn020 | Rated-speed setting |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn021 | Speed-reached threshold |  | Preserve and record existing motor-matched value; no firmware-specific value established | 38 |
| Pn022 | Speed-reached hysteresis |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn023 | Speed-reached detection direction |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn024 | Torque-reached threshold |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn025 | Torque-reached hysteresis |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn026 | Torque-reached detection direction |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn027 | Zero-speed detection threshold |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn028 | Zero-speed detection hysteresis |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn029 | Brake zero-speed threshold |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn030 | Brake delay at standstill |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn031 | Brake waiting time while running |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn032 | Brake operating-speed threshold |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn033 | Drive origin-return trigger mode | 0 | Required: disable drive autonomous homing | 39 |
| Pn034 | Drive origin reference-point search mode |  | Drive-side homing inactive with Pn033=0; preserve/read back; not controller Hall calibration | 39 |
| Pn035 | Drive final-origin selection mode (manual enum inconsistent) |  | Drive-side homing inactive with Pn033=0; preserve/read back; not controller Hall calibration | 39 |
| Pn036 | Drive home offset high word |  | Drive-side homing inactive with Pn033=0; preserve/read back; not controller Hall calibration | 39 |
| Pn037 | Drive home offset low word |  | Drive-side homing inactive with Pn033=0; preserve/read back; not controller Hall calibration | 39 |
| Pn038 | Drive first homing speed |  | Drive-side homing inactive with Pn033=0; preserve/read back; not controller Hall calibration | 39 |
| Pn039 | Drive second homing speed |  | Drive-side homing inactive with Pn033=0; preserve/read back; not controller Hall calibration | 39 |
| Pn040 | Drive homing acceleration time |  | Drive-side homing inactive with Pn033=0; preserve/read back; not controller Hall calibration | 39 |
| Pn041 | Drive homing deceleration time |  | Drive-side homing inactive with Pn033=0; preserve/read back; not controller Hall calibration | 39 |
| Pn042 | Drive home settling delay |  | Drive-side homing inactive with Pn033=0; preserve/read back; not controller Hall calibration | 39 |
| Pn043 | Drive HOME output duration/delay |  | Drive-side homing inactive with Pn033=0; preserve/read back; not controller Hall calibration | 39 |
| Pn044 | Command acceptance after drive homing |  | Drive-side homing inactive with Pn033=0; preserve/read back; not controller Hall calibration | 39 |
| Pn045 | Gain-switch selection |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn046 | Gain-switch threshold |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn047 | Gain-switch hysteresis |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn048 | Gain-switch detection delay |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn049 | Gain transition time 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn050 | Gain transition time 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn051 | Maximum motor speed limit | 3000 | Project requirement and 25 Oct captured baseline; do not lower as a substitute for firmware bounds | 39 |
| Pn052 | SigIn1 port functional allocation | 1 | Required R14 CN2 pin 6: positive-logic SON; verify actual contact/polarity | 39 |
| Pn053 | SigIn2 function assignment |  | Preserve and record existing motor-matched value; no firmware-specific value established | 39 |
| Pn054 | SigIn 3 port functional allocation |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn055 | SigIn 4 port functional allocation |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn056 | SigIn 1 port filtering time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn057 | SigIn 2 port filtering time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn058 | SigIn 3 port filtering time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn059 | SigIn 4 port filtering time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn060 | SigOut1 function assignment |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn061 | SigOut2 function assignment | 1 | Required interface: positive Alarm/no-alarm function on CN2 pin 23; verify fault/off/open behavior | 40 |
| Pn062 | SigOut3 function assignment |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn063 | SigOut4 function assignment |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn064 | Drive communications interface |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn065 | Drive communications station address |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn066 | Drive communications baud rate |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn067 | Drive communications framing |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn068 | Input-function communication-control mask 1 | 0 | External input ownership; no drive Modbus control in this firmware | 40 |
| Pn069 | Input-function communication-control mask 2 | 0 | External input ownership; no drive Modbus control in this firmware | 40 |
| Pn070 | Communication-controlled input logic register 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn071 | Communication-controlled input logic register 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn072 | Reserved / internal use |  | Reserved; do not change | 40 |
| Pn073 | Reserved / internal use |  | Reserved; do not change | 40 |
| Pn074 | Fan function temperature |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn075 | Fan operation mode |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn076 | Drive EMG reset behavior |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn077 | Travel-limit alarm detection mode |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn078 | Undervoltage detection enable |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn079 | Default monitor display |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn080 | Encoder selection |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn081 | Parameter permanent-write control |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn082 | Forced SigOut output register | 0 | No forced output states | 40 |
| Pn083 | Drive DC-bus undervoltage threshold |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn084 | Drive DC-bus overvoltage threshold |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn085 | Motor pole-pair setting |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn086 | Regenerative discharge-cycle setting |  | Preserve and record existing motor-matched value; no firmware-specific value established | 40 |
| Pn087 | Reserved / internal use |  | Reserved; do not change | 40 |
| Pn088 | Reserved / internal use |  | Reserved; do not change | 40 |
| Pn089 | Reserved / internal use |  | Reserved; do not change | 40 |
| Pn090 | Reserved / internal use |  | Reserved; do not change | 40 |
| Pn091 | Reserved / internal use |  | Reserved; do not change | 40 |
| Pn092 | Reserved / internal use |  | Reserved; do not change | 40 |
| Pn093 | Reserved / internal use |  | Reserved; do not change | 40 |
| Pn094 | Reserved / internal use |  | Reserved; do not change | 40 |
| Pn095 | Reserved / internal use |  | Reserved; do not change | 40 |
| Pn096 | Pulse input mode | 0 | Required: pulse + direction | 41 |
| Pn097 | Pulse-command direction polarity | 0 baseline; calibrated sign | Direction must be measured; do not flip without recalibration | 41 |
| Pn098 | Electronic-gear numerator 1 | 2 | 25 Oct captured electronic gear; firmware default 2:1 | 41 |
| Pn099 | Electronic-gear numerator 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 41 |
| Pn100 | Electronic-gear numerator 3 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 41 |
| Pn101 | Electronic-gear numerator 4 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 41 |
| Pn102 | Electronic-gear denominator | 1 | 25 Oct captured denominator | 41 |
| Pn103 | Position-deviation alarm threshold (1000 pulses) | 20 historical trial | Not a measured R14 tuned value; verify encoder-count units before selecting | 41 |
| Pn104 | Position-complete window |  | Preserve and record existing motor-matched value; no firmware-specific value established | 41 |
| Pn105 | Position-complete hysteresis |  | Preserve and record existing motor-matched value; no firmware-specific value established | 41 |
| Pn106 | Near-position window |  | Preserve and record existing motor-matched value; no firmware-specific value established | 41 |
| Pn107 | Near-position hysteresis |  | Preserve and record existing motor-matched value; no firmware-specific value established | 41 |
| Pn108 | Position-deviation clear mode |  | Preserve and record existing motor-matched value; no firmware-specific value established | 41 |
| Pn109 | Position-command filter mode | 2 historical trial | S-curve mode; record alongside firmware trajectory filtering | 41 |
| Pn110 | First-order position-command filter time | 50 historical value | Only used when Pn109=1; not a current recommendation | 41 |
| Pn111 | Position-command S-curve Ta | 20 ms historical trial | Not physically qualified on current loaded arm | 41 |
| Pn112 | Position-command S-curve Ts | 10 ms historical trial | Not physically qualified on current loaded arm | 41 |
| Pn113 | Position-loop feedforward gain | 0 historical trial | Do not apply prior proposed 50-80 percent tuning as a requirement | 41 |
| Pn114 | Position-loop feedforward filter time | 5 ms historical/default | Read back; not a measured current value | 41 |
| Pn115 | Position-loop gain 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 41 |
| Pn116 | Position-loop gain 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 41 |
| Pn117 | Position-command source | 0 | Required: external pulses, not internal position tables | 42 |
| Pn118 | Internal-position resume mode |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn119 | Internal-position stop deceleration time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn120 | Internal position 0 high pulse word |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn121 | Internal position 0 low pulse word |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn122 | Internal position 1 high pulse word |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn123 | Internal position 1 low pulse word |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn124 | Internal position 2 high pulse word |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn125 | Internal position 2 low pulse word |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn126 | Internal position 3 high pulse word |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn127 | Internal position 3 low pulse word |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn128 | Internal position 0 speed |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn129 | Internal position 1 speed |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn130 | Internal position 2 speed |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn131 | Internal position 3 speed |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn132 | Torque/speed to position transition mode |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn133 | Torque/speed to position transition deceleration time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 42 |
| Pn134 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn135 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn136 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn137 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn138 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn139 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn140 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn141 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn142 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn143 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn144 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn145 | Reserved / internal use |  | Reserved; do not change | 43 |
| Pn146 | Speed-command acceleration/deceleration mode |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn147 | Speed S-curve rounding time Ts |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn148 | Speed S-curve acceleration time Ta |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn149 | Speed S-curve deceleration time Td |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn150 | Speed-command acceleration time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn151 | Speed-command deceleration time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn152 | Speed-detection filter time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn153 | Speed-loop proportional gain 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn154 | Speed-loop integral time 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn155 | Speed-loop proportional gain 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn156 | Speed-loop integral time 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn157 | Analog-speed input filter time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn158 | Analog-speed input gain |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn159 | Analog-speed input offset |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn160 | Analog-speed direction |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn161 | Analog-speed zero-clamp upper range |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn162 | Analog-speed zero-clamp lower range |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn163 | Zero-speed clamp mode |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn164 | Zero-speed clamp trigger |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn165 | Zero-speed clamp threshold |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn166 | Zero-speed clamp deceleration time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn167 | Internal position-loop gain |  | Preserve and record existing motor-matched value; no firmware-specific value established | 43 |
| Pn168 | Speed-command source |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn169 | Internal speed command 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn170 | Internal speed command 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn171 | Internal speed command 3 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn172 | Internal speed command 4 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn173 | Internal speed command 5 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn174 | Internal speed command 6 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn175 | Internal speed command 7 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn176 | Internal speed command 8 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn177 | Drive panel JOG speed |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn178 | Drive panel JOG acceleration time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn179 | Drive panel JOG deceleration time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn180 | Reserved / internal use |  | Reserved; do not change | 44 |
| Pn181 | Reserved / internal use |  | Reserved; do not change | 44 |
| Pn182 | Reserved / internal use |  | Reserved; do not change | 44 |
| Pn183 | Reserved / internal use |  | Reserved; do not change | 44 |
| Pn184 | Reserved / internal use |  | Reserved; do not change | 44 |
| Pn185 | Reserved / internal use |  | Reserved; do not change | 44 |
| Pn186 | Torque-command acceleration/deceleration mode |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn187 | Torque-command linear ramp time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn188 | Analog-torque input filter time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn189 | Analog-torque input gain |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn190 | Analog-torque input offset |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn191 | Analog-torque direction |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn192 | Q-axis torque-loop proportional gain 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn193 | Q-axis torque-loop integral time 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn194 | Q-axis torque-loop proportional gain 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn195 | Q-axis torque-loop integral time 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn196 | Q-axis torque filter time 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn197 | Q-axis torque filter time 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 44 |
| Pn198 | Torque-mode speed limit |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn199 | Torque-mode speed-limit source |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn200 | Internal torque command 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn201 | Internal torque command 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn202 | Internal torque command 3 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn203 | Internal torque command 4 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn204 | Torque-command source |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn205 | D-axis torque-loop proportional gain |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn206 | D-axis torque-loop integral time |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn207 | Speed-feedback adjustment coefficient |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn208 | Torque tracking-error window 1 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn209 | Torque tracking-error window 2 |  | Preserve and record existing motor-matched value; no firmware-specific value established | 45 |
| Pn210 | Reserved / internal use |  | Reserved; do not change | 45 |
| Pn211 | Reserved / internal use |  | Reserved; do not change | 45 |
| Pn212 | Reserved / internal use |  | Reserved; do not change | 45 |
| Pn213 | Reserved / internal use |  | Reserved; do not change | 45 |
| Pn214 | Reserved / internal use |  | Reserved; do not change | 45 |
| Pn215 | Reserved / internal use |  | Reserved; do not change | 45 |
| Pn216 | Reserved / internal use |  | Reserved; do not change | 45 |
| Pn217 | Reserved / internal use |  | Reserved; do not change | 45 |
| Pn218 | Reserved / internal use |  | Reserved; do not change | 45 |
| Pn219 | Reserved / internal use |  | Reserved; do not change | 45 |
| Fn000 | Alarm history query | action, not persistent setting | Read-only diagnostic | 28 |
| Fn001 | Save Pn parameters to EEPROM | action, not persistent setting | Use after deliberate Pn changes; allow completion before power-off | 28 |
| Fn002 | Panel JOG / trial operation | action, not persistent setting | Not part of controller commissioning; can move independently of the controller | 28 |
| Fn003 | Clear resettable drive alarms | action, not persistent setting | Only after finding cause, with motion inhibited; not a controller re-arm | 28 |
| Fn004 | Factory parameter initialization | action, not persistent setting | Do not execute for this setup; destroys calibrated setup | 28 |
| Fn005 | Clear position deviation | action, not persistent setting | Not controller homing; do not clear following error during motion | 28 |
| Fn006 | Force SigOut outputs | action, not persistent setting | Do not use to simulate healthy alarm outputs | 28 |
| Fn007 | Analog torque-input offset calibration | action, not persistent setting | Not used by external pulse position control | 28 |
| Fn008 | Analog speed-input offset calibration | action, not persistent setting | Not used by external pulse position control | 28 |
| Fn009 | DC-bus voltage calibration | action, not persistent setting | Factory/service calibration only | 28 |
| Fn010 | Temperature calibration | action, not persistent setting | Factory/service calibration only | 28 |
| Fn011 | Clear alarm history | action, not persistent setting | Preserve history during bring-up | 28 |
| Fn012 | Encoder-zero calibration | action, not persistent setting | Factory/service encoder alignment; not Hall homing; do not execute | 28 |
