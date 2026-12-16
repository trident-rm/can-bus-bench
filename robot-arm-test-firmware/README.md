# robot-arm-test-firmware

A dedicated DM-MC-02 image for one nine-joint arm. It is separate from the general
[`firmware/`](../firmware/) image because the joint table is compiled in: the board boots with
these nine DAMIAO motors already configured, all in **MIT position mode**, and a single `START`
holds the arm where it is.

The motor bytes still come from [`can-bus-core`](../can-bus-core/); this crate only wires USB, CAN2
and the 1 kHz loop together. See [../docs/protocols.md](../docs/protocols.md) for the DAMIAO layout.

## Wiring

All nine motors are on **CAN2 (P8)**, CAN FD at 1 Mbit/s nominal and 5 Mbit/s data. CAN1 and CAN3
are not opened.

- Every node shares ground; 120 Ω at both ends of the bus.
- Every motor must use the same FD data rate; a classic-only device must not share this bus.
- The probe's USB port is not used; the host opens the board's USB-C port.

## Motor setup

Before the firmware can control the arm, each motor must be configured with the DAMIAO tool:

| Setting | Value |
|---|---|
| CAN ID | 1-9, as in the table below |
| MST_ID (feedback ID) | **same as CAN ID** (1-9) |
| PMAX | π rad |
| VMAX / TMAX | match the table below |
| CAN FD | enabled, 1 Mbit/s nominal / 5 Mbit/s data |

The firmware uses the catalogue's model defaults: PMAX = π and the VMAX/TMAX in the table below. If
a motor's registers differ, the positions, speeds and torques on that joint are scaled wrongly even
though the frames are valid.

## Joint table

| Name | CAN ID | Model | VMAX | TMAX | MIT kp | MIT kd |
|---|---|---|---|---|---|---|
| Upright | 1 | DM6248P | 7 rad/s | 30 N·m | 50 | 2.0 |
| J0 | 2 | DM6248P | 7 rad/s | 30 N·m | 50 | 2.0 |
| J1 | 3 | DM6248P | 7 rad/s | 30 N·m | 50 | 2.0 |
| J2 | 4 | DM4340 | 10 rad/s | 28 N·m | 40 | 1.5 |
| J3 | 5 | DM4340 | 10 rad/s | 28 N·m | 40 | 1.5 |
| J4 | 6 | DM4340 | 10 rad/s | 28 N·m | 40 | 1.5 |
| J5 | 7 | DM4310 | 30 rad/s | 10 N·m | 30 | 1.0 |
| J6 | 8 | DM3507 | 48 rad/s | 3 N·m | 12 | 0.4 |
| J7 | 9 | DM3507 | 48 rad/s | 3 N·m | 12 | 0.4 |


## Control

- `START` waits until every joint has fresh feedback, records each joint's current angle, and
  starts the loop. The arm holds its pose; it does not jump to zero.
- `POS <slot> <rad>` sets one absolute angle while the loop is running. The loop slews the
  commanded angle at 2 rad/s and sends it with the slot's MIT `kp`/`kd`; the velocity field carries
  the slew rate and torque feedforward is zero. `HOLD` re-captures the current angles.
- There are no per-joint soft limits yet: the only bound is MIT's ±PMAX (±π here). Add limits in
  `console.rs` before moving a joint near its mechanical stop.
- `MIT <slot> <kp> <kd>` changes a joint's gains while running.
- The loop stops and disables the motors on `STOP`, on 100 ms without feedback, on USB disconnect,
  or when no command has arrived for 3 s. Send `PING` (or any command) at least every 3 s while the
  arm is running.

## USB protocol

USB CDC ACM, VID/PID `0xC0DE:0xCAFE`. Commands are ASCII lines; replies start with `$R,` and
notices with `#`. The general GUI is not this image's host: it expects to upload a motor list with
`CFG` commands that this console does not implement. Use a serial terminal or your own client; the
`$S` line is still the standard telemetry format.

| Command | Meaning |
|---|---|
| `START` | hold the current angles and enable the motors |
| `STOP` | stop and disable every motor. Wait 500 ms before sending `START` again |
| `HOLD` | set every target to its current angle |
| `POS <slot> <rad>` | absolute MIT position target for slot 0-8 |
| `MIT <slot> <kp> <kd>` | change a joint's MIT gains |
| `STATUS` | bus line plus one `$R,joint` line per slot |
| `CAPS` | `$R,caps,2,1,2,FD,32` |
| `PING` | liveness; also resets the 3 s command timeout |
| `HELP` | command list |

Two telemetry lines are sent every 10 ms:

```text
$S,<seq>,<t_ms>,<config>,<count>,<running>,...      standard bus telemetry, see docs/protocols.md
$P,<seq>,<t_ms>,<count>,<target0>,<angle0>,...      radians, one pair per slot
```

`$S` is the same line the general firmware and GUI use. `$P` is specific to this image; the GUI
does not parse it.

## Bus load

The loop computes a fresh MIT command for each of the nine joints every millisecond. It
submits five commands at the start of the tick and four at 400 µs. The CAN2 software queue holds
eight frames. A full queue pauses the batch until the next opportunity, with a final retry at
700 µs. The next tick replaces stale setpoints and resumes with the first unsent joint.

Startup adds at most one clear-fault or enable frame per millisecond. Stop discards pending
motion and startup frames in the scheduler and prioritizes disable frames.

Nine commands and nine replies per millisecond cost about 108% of nominal capacity under the
repository's conservative estimate of 60 µs per frame, before startup traffic. The 1 kHz
schedule requires a measured bus time below 1 ms for all nine exchanges. Check `tx_fail` in
`$S` and measure command and reply intervals for every ID with a CAN FD analyzer. Successful
enqueueing alone does not establish a 1 kHz rate at the motors.

## Build and flash

```sh
./build_flash.command      # macOS/Linux
.\build_flash.ps1          # Windows
```

or

```sh
cargo build --release
probe-rs download --chip STM32H723VGTx --verify \
  target/thumbv7em-none-eabihf/release/robot-arm-test-firmware
probe-rs reset --chip STM32H723VGTx
```

Checks:

```sh
cargo fmt --check
cargo clippy --release -- -D warnings
cargo build --release
```

No firmware in this repository has run on hardware: no probe or motor was available while it was
built. Check the joint directions and gains with the arm unloaded before attaching a payload.
