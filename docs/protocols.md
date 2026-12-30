# Supported protocols

All frame construction lives in `can-bus-core/src/protocol`. The table below is the contract the
GUI and firmware share; a change here is a change to both.

## DJI

| Model | Modes | Command frame | Feedback | Notes |
|---|---|---|---|---|
| GM6020 | current, voltage | 0x1FE (ID 1-4), 0x2FE (ID 5-7) for current; 0x1FF / 0x2FF for voltage | 0x204 + ID | current: ±16384 = ±3 A; voltage: ±25000 = the supply's full range, mapped to ±24 V |
| M3508 + C620 | current | 0x200 (ID 1-4), 0x1FF (ID 5-8) | 0x200 + ID | ±16384 = ±20 A; the feedback's rotor rpm is divided by the 3591/187 gearbox |
| M2006 + C610 | current | 0x200 (ID 1-4), 0x1FF (ID 5-8) | 0x200 + ID | ±10000 = ±10 A; gear 36; no temperature byte |

All DJI frames are 8 bytes, big-endian, classic CAN. The C620 and C610 keep the last current they
were sent, so the firmware sends zeros while stopped.

ID rules the slot table enforces:

- GM6020 ID 1-7; M3508/M2006 ID 1-8.
- GM6020 `0x204 + ID` overlaps an M3508's `0x200 + ESC ID` for four pairs: GM ID 1 and M3508 ID 5,
  GM 2 and M3508 6, GM 3 and M3508 7, GM 4 and M3508 8.
- GM6020 voltage's 0x1FF shares slots with the M3508's IDs 5-8. The two cannot be mixed at those
  IDs; the GUI rejects the combination before it is sent.

## DAMIAO

| Mode | Command frame | Payload |
|---|---|---|
| MIT | `CAN_ID` | p u16, v/kp/kd/t packed into 12-bit fields |
| position-velocity | `0x100 + CAN_ID` | p f32 LE rad, cruise speed f32 LE rad/s |
| velocity | `0x200 + CAN_ID` | speed f32 LE rad/s, 4-byte frame |
| force-position | `0x300 + CAN_ID` | p f32 LE, speed u16 LE (rad/s × 100), current u16 LE (per unit × 10000) |
| one-to-four | 0x3FE (ID 1-4), 0x4FE (ID 5-8) | ±16384 = model current range, little-endian |

The fixed nine-joint arm expects `MST_ID = CAN_ID + 0x10`. For example, J5 uses
command ID 7 and feedback ID 0x17 (23 decimal). The general bench uses the configured master ID.

Feedback arrives on the motor's `MST_ID` (set with the DAMIAO tool), 8 bytes:

| Byte | Meaning |
|---|---|
| 0 | state high nibble, low nibble = CAN ID |
| 1-2 | position u16 |
| 3-4 | velocity 12 bits |
| 4-6 | torque 12 bits |
| 6 | MOSFET °C |
| 7 | rotor °C |

Position, velocity and torque are scaled by the motor's PMAX, VMAX and TMAX registers. The slot
carries its own copy (`p_max_rad`, `v_max_rad_s`, `t_max_nm`), and the GUI sends the model defaults
for each motor; edit them if the motor's registers differ.

Special frames, on the mode's command ID, are `FF FF FF FF FF FF FF tail`:

| Tail | Command |
|---|---|
| 0xFC | enable |
| 0xFD | disable |
| 0xFE | set zero |
| 0xFB | clear faults |

For the standard DAMIAO feedback layout, the GUI interprets states 0 and 1 as disabled and
enabled. Fault codes are 0x8 overvoltage, 0x9 undervoltage, 0xA overcurrent, 0xB MOSFET
overtemperature, 0xC winding overtemperature, 0xD communication loss and 0xE overload.
See the [DM-J4310-2EC manual](https://docs.openarm.dev/assets/files/dm4310-5d089e0b013d8e2fc203c5b670008a66.pdf#page=4).
The experimental one-to-four layout does not provide these codes.

On the general bench, START begins an enable check for standard DAMIAO slots. The START reply
and running flag mean the session is active, including this check. Neither confirms torque
output. The bench does not automatically clear faults on these slots. Resolve latched faults
before restarting. STOP cancels startup and sends disable frames.

- All enabled buses withhold setpoints until each monitored motor returns fresh state 1 after
  START. The bench sends zero commands where safe (MIT uses zero gains and torque) and omits
  position and force-position setpoints while waiting.
- Each bus schedules at most one enable every 5 ms in round-robin order. It replaces that
  slot's normal command for the tick. Confirmed slots receive no further enables.
  A successful TX enqueue alone does not count as confirmation.
- Missing confirmation within 1 s, a fault or unknown state, or a confirmed motor reporting
  disabled or losing feedback for over 20 ms stops all enabled buses. A USB notice identifies
  the bus and motor ID. The communication watchdog can stop a silent bus earlier.
  A new START is required. The experimental one-to-four mode has no enable acknowledgement.
- The dedicated arm uses the same acknowledgement gate and stops all nine on an active feedback age of 10 ms.

The nine-joint arm computes all nine MIT commands at 1 kHz. Each millisecond it schedules
five commands at the start and four at 400 µs, with a retry at 700 µs if needed. Startup adds
at most one special frame per millisecond. Stop takes priority over pending commands.
Actual delivery depends on CAN2 capacity. See [arm bus load](../robot-arm-test-firmware/README.md#bus-load).

The one-to-four layout is undocumented; it is kept because the fleet's bench work uses it, and is
marked experimental.

## LingKong

Single-motor commands and replies both use `0x140 + ID`, IDs 1-32, 8 bytes, little-endian. The
reply's first byte repeats the command. A command and its reply share one ID, so the loop keeps one
command in flight per motor; at 1 kHz the reply's 0.25 ms fits.

| Command | Mode | Payload |
|---|---|---|
| 0xA1 | torque current | iq i16 at bytes 4-5, ±2048 |
| 0xA2 | speed | iq limit i16 at 2-3; speed i32 at 4-7, 0.01 dps |
| 0xA3 | multi-turn position | angle i32 at 4-7, 0.01° |
| 0xA4 | multi-turn, speed limited | max speed u16 at 2-3, 1 dps; angle i32 at 4-7 |
| 0xA5 / 0xA6 | single-turn position | direction at byte 1; angle u32 at 4-7, 0.01° |
| 0xA7 / 0xA8 | incremental position | increment i32 at 4-7, 0.01°; A8 also has a speed limit |
| 0xA0 | MS open loop | power i16 at 4-5, ±850 |
| 0x280 | broadcast torque | four i16 slots, IDs 1-4; ±2047 |

Enable is 0x88; off is 0x80; clear errors is 0x9B.

Replies to 0xA0-0xA8 use the 0x9C layout: temperature i8, current/power i16, speed i16 in dps,
encoder u16. The driver reports speed as output-shaft rad/s; on a geared motor the command is
rotor-side, so the driver multiplies by the gear ratio on the way out. The reply side has no
documented shaft; the fleet's reading is output-side and still needs a bench check.

Current scale:

| Family | 0xA1 / reply | Broadcast 0x280 |
|---|---|---|
| MG | ±2048 = ±33 A | ±2047 |
| MF | ±2048 = ±16.5 A | ±2047 |
| MS | use 0xA0 | open-loop voltage |

The GUI's per-motor output limit defaults to 20% of the scale, capped at 4 A for MG/MF. Change it
before running a large motor.

MS motors do not offer broadcast torque: 0x280 carries open-loop voltage on an MS, not a torque
current, so the catalogue uses 0xA0 open loop instead.

## Custom

A user-defined motor is one command value and up to four feedback fields. See
[custom-protocol.md](custom-protocol.md). It runs in the same 1 kHz loop, so it gets the same PID,
loss rate and bus counters as a built-in motor. A protocol with a multi-field command needs a driver
in `can-bus-core/src/protocol`, not a descriptor.

## USB protocol

Commands are ASCII lines, one per `\n`; the firmware ignores case. Replies start with `$R,` and
notices with `#`. A command may start with `CAN1`, `CAN2` or `CAN3`; without a prefix it addresses
CAN1. Slot indices are per bus and zero based.

| Command | Meaning |
|---|---|
| `CAPS` | `$R,caps,2,3,1,CLASSIC,64,2,FD,32,3,FD,32` |
| `STATUS` | one line per bus, or one bus with a `CANn` prefix |
| `CHECK <request_id>` | read-only start check for every enabled bus, with a decimal u32 request ID |
| `BUS <n\|CANn\|ALL> ON\|OFF` | enable or disable a bus; no argument queries all |
| `[CANn] CFG CLEAR` | empty that bus's motor list; refused while running |
| `[CANn] CFG ADD <model> <mode> <can_id> <master_id> <limit> <kp> <ki> <kd> <p_max> <v_max> <t_max> [hex]` | append one motor; refused while running |
| `[CANn] CFG END` | `$R,cfg,<bus>,<config version>,<count>` |
| `[CANn] TARGET [slot] <rpm>` | one slot, or every slot without a slot |
| `[CANn] OPEN ALL\|slot <value>` | open-loop output |
| `[CANn] LOOP CLOSED\|OPEN <value>` | loop state; `OPEN` resets every slot's open value first |
| `[CANn] PID <slot> <kp> <ki> <kd>` | replace one speed loop's gains |
| `[CANn] MIT <slot> <kp> <kd>` | MIT position/damping gains |
| `START` `STOP` `ZERO` `CLEAR` | test control over every enabled bus |
| `PING` `HELP` | liveness and help |

The GUI waits for `$R,cfg,<bus>,<version>` after `CFG CLEAR` and `$R,add,<bus>,<slot>,<model>`
after each `CFG ADD`. Each successful addition increments the clear version by one modulo 2³².
`CFG END` must report this final version and the requested count. Each reply has a 2 s deadline.

Before sending `START`, the GUI polls `CHECK` at most once per 100 ms for up to 5 s. The reply is
`$R,check,<request_id>,<mask>,<version>,<count>,<ready>,...`. Bits 0–2 enable CAN1–CAN3.
Each enabled bus contributes one triple in bus order. Empty buses report 1 for ready. Other buses
report 1 only when stopped, outside the disable window and with feedback from every motor within
200 ms. The GUI verifies the request ID, mask, versions and counts. A timeout, error, disconnect
or configuration edit cancels the pending start. The firmware checks readiness again on `START`.

CAN2/CAN3 accept only the DAMIAO DM3507, DM4310, DM4310P, DM4340, DM4340P, DM6248P, DM8009 and
DM8009P in MIT, position-velocity, velocity and force-position; DJI, LingKong, custom and the shared
one-to-four current mode are classic-CAN only. `STOP`, `ZERO`, disconnect, timeout and disabling a running bus start a 500 ms stop
window on each affected nonempty bus. The firmware retries the original disable frames every 50 ms
and sends the original zero commands every 20 ms, even after `CFG CLEAR` or `BUS OFF`. A new
configuration can be loaded during this window. Its idle commands wait until the window ends.
`START` during the window is rejected and must be sent again.

`TARGET` accepts exactly one finite RPM value or a zero-based decimal slot followed by a finite
RPM value. A missing slot in the motor list, an empty list, invalid values or extra arguments
leave all targets and the command timeout unchanged.

`CFG ADD` for a custom motor appends its 86-byte descriptor as hex; see
[custom-protocol.md](custom-protocol.md).

Telemetry is one line per sample:

```text
$S,seq,t_ms,cfg,count,running,load,attempt,tx_ok,tx_fail,rx,budget,dt_max_us,work_max_us,overruns,total_loss_permille,telemetry_drop,total_lost,total_expected,tec,rec,lec,bus_off,error_passive,error_warning,bus,target,actual,current,torque,temp,age,loss,accuracy,mae,state,...
```

There are 25 fields after `$S`; `bus` is 1, 2 or 3. Then ten fields per configured motor in
slot order. A parser may also accept the older 24-field form and treat it as CAN1:

| Motor field | Unit |
|---|---|
| target | rpm |
| actual | rpm |
| current | A |
| torque | Nm |
| temp | °C |
| age | ms since the last reply, including while stopped. 65535 means never received or saturated |
| loss | per mille |
| accuracy | per mille |
| mae | rpm |
| state | the vendor's state code, 0 when none |

`count > 16` switches the sample period from 10 ms to 20 ms so the line still fits the USB pipe.

## Test semantics

- The test target is always a speed in output rpm, except a MIT slot with an absolute position
  target: that clears the speed target and sends the slewed angle with the slot's MIT kp/kd and no
  torque feedforward. The GUI sets speed targets; the dedicated
  [robot-arm-test-firmware/](../robot-arm-test-firmware/) runs a staged MIT speed test with zero position gain, per-model Kd and zero torque feedforward.
- Current, voltage and torque modes close a speed PID in the firmware; open loop sends each
  motor's own value instead.
- Speed modes send the target straight to the motor's own speed loop.
- Position modes integrate the target speed into a position setpoint at 1 kHz; MIT and force-position
  expose their gains, and MIT's torque feedforward comes from the same speed PID.
- Expected feedback is one reply per control tick. A DJI motor replies unasked; a DAMIAO or
  LingKong motor replies to each command. The firmware counts expected replies per slot while
  running.
- Bus load uses `(tx_ok + rx) * frame_bits / window / 1 Mbit/s`. A classic 8-byte frame uses a
  conservative 120 bits including stuffing and the inter-frame space; an 8-byte FD frame with
  bit-rate switching uses a conservative 60 nominal-bit equivalent.
