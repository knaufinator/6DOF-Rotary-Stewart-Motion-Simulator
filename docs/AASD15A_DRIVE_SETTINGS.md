# AASD-15A settings for the current R14 firmware

Updated **16 November 2026**. This is the current setup authority; the [older R13 trial](history/AASD15A_DRIVE_SETTINGS_PRE_20261116.md) is retained for history and must not override it.

**Full list:** [all Pn000-Pn219 and Fn000-Fn012](AASD15A_PARAMETER_REFERENCE.md). **Record actual values:** [six-drive parameter worksheet](AASD15A_PARAMETER_READBACK.csv). Reserved Pn slots are included so no identifier is silently omitted.

## What is actually known

The 25 October recovered R13 capture records **Pn098=2, Pn102=1 and Pn051=3000**. That is historical one-axis evidence, not a new readback of today's R14-connected drive. Pn033=0 was recorded during the earlier no-Hall bench preparation. Other earlier trial values are labelled below. We do not have a complete current M0-M5 parameter dump or verified motor model code; the worksheet intentionally leaves all current readback columns blank.

The ESP32 firmware controls STEP/DIR and R14 servo enable. It does **not** read/write AASD Pn/Fn registers over the current USB link. `CONFIG?` / `DRIVE:` report the controller's own geometry/scaling, not the drive's actual stored settings. Saving settings in the PC app or changing the fixture defines does not program the drive.

Installed board last queried 14 November: old locked R14 image, version 1.0.0/protocol 2, build 13 November 14:01:22. Prepared but unflashed fixture-handshake image: SHA-256 `b4d221cc884cb3c05590cc738f4e8d080d08e326054a252033e71aeab997f6f7`. Both retain the R14 motion qualification lock. Firmware base is `daebf15b583b5e30bad6037ec6179f78f0cd3af7` plus the documented local changes.

## Settings required by the R14 interface

These are required design settings or explicit reference values, **not claims that they have been entered/read back on this drive**. Match the actual drive's manual/firmware variant before writing.

| Pn | Setting / disposition | Reason |
|---|---|---|
| Pn000 | Preserve; do not initialize | Governs factory initialization. No reset is part of this setup. |
| Pn001 | Match the physical motor nameplate; current code unknown | Motor codes vary with drive/motor revision. Do not copy a generic motor code. |
| Pn002 | **2** | Position control. |
| Pn003 | **0** for R14 external SON | R14 uses its latch-controlled SRV-ON. Historical R13 value 1 automatically enables at power-on and is not the R14 design setting. Qualify actual enable behavior. |
| Pn033 | **0** | Disable all drive-autonomous origin return, including power-on homing. |
| Pn051 | **3000 rpm** | Owner requirement; retained captured baseline. Bound commissioning speed/pulses in firmware instead of silently changing this setting. |
| Pn052 | **+1: SON** | SigIn1 is CN2 pin 6 / SRV-ON. Positive assignment means low-level asserted. Historical value 22 assigned GOH and must not be retained on this R14 enable input. |
| Pn053-Pn055 | Record existing assignments | SigIn2-4 are not commanded by the current R14 drive connector. Audit for unintended functions/logic; do not assume defaults. |
| Pn056-Pn059 | Record actual input-filter times | Pn056 affects SON response. Needed for enable/stop timing; no tuned value established. |
| Pn061 | **+1: Alarm** | SigOut2 / CN2 pin 23. The manual defines Alarm ON as no alarm; positive output function sinks low when ON. This matches optocoupler LOW healthy / HIGH fault-or-open at the MCU. Qualify off, fault and cable-open behavior. |
| Pn060, Pn062, Pn063 | Record existing assignments | Other SigOut contacts are not the R14 alarm input. |
| Pn064-Pn067 | Record existing communications setup | Current controller does not use drive Modbus. Drive baud/framing are unrelated to ESP32 USB settings. |
| Pn068, Pn069 | **0** for external input ownership | Prevent an unreviewed communication-control mask from overriding SON, GOH, INH or gear select. |
| Pn070, Pn071 | Record; not an external-input configuration substitute | Input state registers for functions assigned to communication control. |
| Pn082 | **0**, no forced outputs | Do not force the alarm output healthy. Also leave Fn006 output forcing cancelled. |
| Pn096 | **0** | Pulse + direction. Not CW/CCW or quadrature. |
| Pn097 | **0 reference**, final sign calibrated | Reference forward command is CCW in this manual. Gearbox/camera sign must be measured; changing polarity invalidates direction/home calibration. |
| Pn098 | **2** | Electronic-gear numerator 1, captured baseline. |
| Pn099-Pn101 | Record; do not select alternate numerators | Pn098 is selected only when Gn1/Gn2 are OFF. Audit input assignments/communication masks that could select another gear. |
| Pn102 | **1** | Electronic-gear denominator, captured baseline. |
| Pn117 | **0** | External pulse command source. Value 1 selects the drive's internal position commands. |

Drive manual cross-checks: PDF page 18 CN2 pin roles; 47 Pn002/Pn003; 53-54 drive homing; 55-58 input/output assignments and masks; 61-64 pulse mode, gear, following error, filtering and source; 77-78 Gn1/Gn2 and Alarm semantics. The full catalogue references the 1-based PDF pages of the owner-provided cncdrive manual.

## Homing: controller-owned, drive automatic return disabled

The Hall array connects to the **controller**, not to the drive's REF input. Intended controller homing uses bounded STEP/DIR seeks, a measured Hall edge, backoff/reapproach and a signed offset to the desired arm reference. It does not require enabling the drive's internal origin-return program.

| Pn | Drive-side homing function | Current firmware disposition |
|---|---|---|
| Pn033 | Origin trigger: 0 disabled; 1 GOH level; 2 GOH rising edge; 3 automatic at power-on | **0 required**. Never use 3 for this setup. |
| Pn034 | Reference search direction/source: REF, travel-limit input, or encoder Z | Inactive with Pn033=0; preserve and record. Not controller seek-direction calibration. |
| Pn035 | Final-origin method relative to the reference/Z | Inactive. Manual table says 0-2 while prose enumerates 1-3; do not resolve by guessing. |
| Pn036 | High portion of drive home offset | Inactive. Not the controller arm-horizontal offset. |
| Pn037 | Low portion of drive home offset | Inactive. Manual describes combined offset as 10000*Pn036 + Pn037. |
| Pn038 | First drive homing speed | Inactive; not the controller's bounded seek pulse frequency. |
| Pn039 | Second drive homing speed | Inactive; not controller slow-edge speed. |
| Pn040 | Drive homing acceleration time | Inactive; preserve/read back. |
| Pn041 | Drive homing deceleration time | Inactive; preserve/read back. |
| Pn042 | Drive home settling delay | Inactive; preserve/read back. |
| Pn043 | Drive HOME output timing | Inactive; HOME is not the Hall signal sampled by R14. |
| Pn044 | Acceptance of commands after drive homing | Inactive; preserve/read back. |

Relevant input assignments are SON=1, GOH=22 and REF=23; Pn052-Pn055 choose functions, while Pn068/Pn069 choose input versus communication ownership. Pn006/Pn007/Pn077 govern the drive's own travel-limit handling, not software arm-angle limits. Do not disable real wired travel-limit protection. No numeric controller seek envelope or horizontal offset has been physically established for the attached arm.

**Implementation status:** production `StepDirRuntime.cpp` uses `MotionAdmission<false>`. Its arm/home requests are rejected; `normal_motion_permitted()` remains false. Host-tested seek guards exist but do not constitute working/qualified physical homing. With Hall absent, automatic homing remains unavailable. `FIXTURE_HALL_MASK=0` declares absence to the PC; it does not create a home reference or enable motion. `FIXTURE_ESTOP_PRESENT=0` also does not release the PCB E-stop circuit. Firmware-selectable drive participation is the owner's intended requirement; the current PCB all-six latch gate remains an unresolved hardware mismatch. No Pn setting fixes it.

## Filtering, gains, stopping and motor-specific settings

| Parameters | Established disposition |
|---|---|
| Pn004/Pn005 | Servo-disable stop behavior and deceleration. Record and qualify against gravity/load and actual stop architecture. There is no universal value established here. |
| Pn008-Pn015 | Torque limits and overload detection. Preserve motor-matched setup and record; do not copy generic limits or defeat alarms for a motion test. |
| Pn019/Pn020/Pn085 | Motor-dependent current, speed and pole pairs. Verify against the correct motor/drive variant. |
| Pn029-Pn032 | Brake sequencing, if a compatible mechanical brake is fitted. Do not assume a brake exists. |
| Pn076 | Drive EMG-reset behavior; not the controller PCB E-stop-loop configuration. |
| Pn078/Pn083/Pn084/Pn086 | Drive DC-bus supervision and regenerative braking. These concern the drive power stage, not PCB 12 V. No generic replacements specified. |
| Pn103 | Following-error alarm. Earlier trial proposed 20 in units of 1000 pulses. This is not a measured R14 value; verify counter units before converting it to motor/arm angle. It is not a travel limit. |
| Pn109 | Earlier trial used 2, S-curve. No loaded-R14 tuning established. |
| Pn110 | Earlier recorded 50 ms; used only for first-order mode Pn109=1. |
| Pn111/Pn112 | Earlier trial 20 ms / 10 ms (Ta/Ts); not current verified readbacks or mandatory values. |
| Pn113/Pn114 | Earlier trial 0 percent feedforward / 5 ms filter. Prior proposed 50-80 percent tuning was not an accepted required setting. |
| Pn115/Pn116, Pn152-Pn156, Pn167, Pn192-Pn197, Pn205/Pn206 | Position, speed and current-loop gains/filters. Preserve and capture the matched baseline; tune only from measured response. |
| Pn118-Pn133 | Internal position program parameters: not the selected external-pulse command path. |
| Pn146-Pn151, Pn157-Pn176, Pn186-Pn191, Pn198-Pn204 | Primarily speed/torque command paths: not commanded by this position-mode firmware. Some common loop/protection settings still apply; not a blanket permission to change them. |
| Pn177-Pn179 | Panel JOG speed/ramps. Not firmware pulse-speed settings and not used for controller homing. |

## All Fn auxiliary functions

Fn entries are **actions**, not a bank of persistent settings to copy.

| Fn | Action | Use for this firmware |
|---|---|---|
| Fn000 | Read alarm history | Diagnostic; retain history in the run evidence. |
| Fn001 | Save Pn parameters to EEPROM | Run after deliberate changes; wait for successful completion (manual approximately 3 seconds). |
| Fn002 | Panel JOG / trial operation | Can move independently of the ESP32; not part of this controller test procedure. |
| Fn003 | Clear resettable drive alarms | Diagnose cause first with motion inhibited. Does not establish controller home or grant re-arm. |
| Fn004 | Initialize factory parameters according to Pn000 | Do not execute for this setup. |
| Fn005 | Clear position deviation | Not Hall homing or an arm reference; do not mask a following-error fault during motion. |
| Fn006 | Force SigOut states: 0 cancel, 1 high, 2 low | Leave forcing cancelled; never use to make an alarm look healthy. |
| Fn007 | Analog torque-command calibration | Not used by STEP/DIR position commands. |
| Fn008 | Analog speed-command calibration | Not used by STEP/DIR position commands. |
| Fn009 | Drive DC-bus voltage calibration | Factory/service function; no setup operation specified. |
| Fn010 | Temperature calibration | Factory/service function. |
| Fn011 | Clear alarm history | Preserve history during bring-up instead. |
| Fn012 | Encoder-zero calibration | Factory/service encoder alignment; **not controller Hall homing**. Do not execute as a home command. |

## Save, audit and scaling

For each drive record nameplate, motor model, drive software version, firmware image/hash, parameter before/after values and readback photos. Use the CSV's M0-M5 columns and evidence/date columns. Blank means unknown, not zero or factory default. Reserved/internal parameters must remain untouched.

Use the drive panel Pn menu to edit/confirm the intended parameter, then Fn001 to save, wait for completion, and read back after a controlled power cycle. Secure the arm/load before removing power because torque may be lost. Power-cycle requirements vary by parameter; check the individual manual entry and actual drive revision. Do not run Fn004 as a preliminary step.

At encoder 2500 lines counted x4, Pn098/Pn102=2/1 and a 50:1 gearbox:

- Input pulses/motor revolution = 2500*4*1/2 = **5000**.
- Input pulses/arm degree = 5000*50/360 = **694.444**.
- 50000 input pulses = 72 arm degrees mathematically; **this is not a verified travel permission**.
- 250 kHz = 3000 motor rpm = 360 arm degrees/s mathematically; this is not an approved test speed.

Controller NVS drive overrides can supersede compiled defaults. Save `CONFIG?`/`DRIVE:` together with physical Pn098/Pn102 readbacks and the actual gearbox/encoder identification before relying on those conversions.

## Sources and status

Primary source is the owner's local [cncdrive technical manual](<G:/My Drive/projects/6dof/docs/AASD_Servo_Drive_Technical_Manual_cncdrive.pdf>). Cross-check translation: [local aqtronic manual](<G:/My Drive/projects/6dof/docs/AASD-15A_manual_aqtronic.pdf>). The separately named installation guide has differing parameter numbering and is not the numbering authority for this sheet. Exact local source hash is in [source metadata](AASD15A_PARAMETER_SOURCES.json). The public [aqtronic-hosted drive manual](https://aqtronic.com/wp-content/uploads/2025/04/AASD-15A-manual.pdf) is an additional access link, not proof of a matching physical drive revision.

Firmware sources: [scaling initialization](../controller/main/StepDirRuntime.cpp), [motion admission](../controller/include/R14MotionAdmission.h), [fixture declarations](../controller/include/FixtureConfig.h), and the [R14 ordered-board decisions](../hardware/pcb/6dof2_r14/DECISIONS.md). The earlier R13 setup and historical values are retained in the linked history file. This documentation update changes no parameters, firmware, wiring or motor state.
