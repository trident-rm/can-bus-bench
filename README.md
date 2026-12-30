# CAN bus bench

English version | [中文版](README.zh-CN.md)

This bench measures real-time CAN bus load with multiple motors connected across three buses.

The Rust GUI (`can-bus-bench`) lets you select motor models and set CAN IDs for each bus. It
displays bus load, packet loss, and motor speed curves in real time.

The bench uses DAMIAO’s DM-MC-02 controller board. Its three CAN ports map directly to CAN1,
CAN2, and CAN3 in the firmware. CAN1 uses classic CAN, and CAN2 and CAN3 use CAN FD.

The `firmware/` directory contains example firmware for the DM-MC-02. It implements CAN and CAN FD
protocols for motors commonly used in RoboMaster competitions. The protocol implementations were
last updated on November 28, 2026. Check them against your motor documentation before use.

The `robot-arm-test-firmware/` directory contains dedicated firmware for testing CAN communication
with the nine motors on the heavy-duty robotic arm built by Team DragonPass (过岗龙). You can
skip this directory for general bench testing.

- Firmware: Rust + Embassy, `thumbv7em-none-eabihf`, STM32H723VGTx.
- GUI: Rust + eframe/egui + serialport, one binary for Windows, Linux and macOS.
- Host link: the board's USB-C port, USB CDC ACM. 
- Buses: CAN1 classic at 1 Mbit/s; CAN2/CAN3 CAN FD at 1 Mbit/s nominal and 5 Mbit/s data.
- Data: 100 Hz telemetry per bus (50 Hz above 16 motors), 1 kHz control and counters, CSV log.





## Supported motors

| Vendor | Models | Modes |
|---|---|---|
| DJI | GM6020 | current, voltage |
| DJI | M3508 + C620, M2006 + C610 | current |
| DAMIAO | J3507, J4310, J4310P, J4340, J4340P, J6248P, J8009, J8009P | MIT, position-velocity, velocity, force-position, one-to-four current (experimental) |
| LingKong | MG4005, MG4010, MG5010, MG6010, MG8016, MG10015, MF9015, MF9025, MS9015, MS9025 | torque, speed, multi-turn position, speed-limited multi-turn, single-turn, incremental, MS open loop, MG/MF broadcast torque |

CAN1 accepts every model in the table. CAN2/CAN3 are CAN FD buses and only offer the confirmed
DAMIAO FD models: DM3507, DM4310, DM4310P, DM4340, DM4340P, DM6248P, DM8009 and DM8009P, with MIT,
position-velocity, velocity and force-position; the shared one-to-four current mode stays on CAN1.
DJI, LingKong and custom motors are classic-only here. DAMIAO's FD application layer is still the
8-byte protocol; the frame is sent as a true FD frame with bit-rate switching.

 **If the motor you used is not in the supported list, you may check its CAN protocol and set it in “Custom CAN protocol” (CAN1 only).** 


The Frame layouts, scales and the points where the code departs from a manual are in
[docs/protocols.md](docs/protocols.md). 

The custom descriptor is in
[docs/custom-protocol.md](docs/custom-protocol.md).

## Repository layout

```text
can-bus-test/
├── can-bus-core/             no_std protocol catalogue, slot table, PID, statistics, telemetry
├── firmware-common/          shared DM-MC-02 startup, timing, USB CDC, CAN FD and telemetry
├── firmware/                 the DM-MC-02 image; USB, CAN and 1 kHz loop, no motor protocol
├── robot-arm-test-firmware/  fixed nine-joint arm image; MIT speed sequence on CAN2
├── gui/                      the eframe/egui serial console
├── vendor/                   vendored fleet-2027 crates: can-frame, validate, devices, dm-mc02
├── docs/                     protocols, custom descriptor, wiring
└── .github/workflows/        host and firmware checks, release artifacts
```


## Prerequisites

- Rust 1.100.0, as pinned by `rust-toolchain.toml`; `rustfmt`, `clippy`, and the
  `thumbv7em-none-eabihf` target.
- `probe-rs` and a CMSIS-DAP, ST-Link or J-Link probe.
- No separate checkout: `can-frame`, `validate`, `devices` and `dm-mc02` are vendored under
  `vendor/` at the revision recorded in [vendor/UPSTREAM.md](vendor/UPSTREAM.md).

Linux GUI packages: `libudev-dev`, `libxkbcommon-dev`, `libwayland-dev`, `libx11-dev`,
`libgl1-mesa-dev`, `pkg-config`. macOS and Windows need no extra package.

## Build and flash the firmware

```sh
cd firmware
./build_flash.command        # macOS/Linux
```

```powershell
cd firmware
.\build_flash.ps1            # Windows
```

Equivalent commands:

```sh
cargo build --release
probe-rs download --chip STM32H723VGTx --verify \
  target/thumbv7em-none-eabihf/release/can-bus-test
probe-rs reset --chip STM32H723VGTx
```

The probe and the board's USB-C port are two different USB devices. The GUI connects to the board's
USB-C port, not the probe's serial port.

## Download a prebuilt app

Each GitHub Release carries native packages:

| System | Asset | How to open |
|---|---|---|
| Windows | `can-bus-gui-<version>-windows-x64.zip` | Unzip and run `CAN Bus Bench.exe` |
| macOS | `can-bus-gui-<version>-macos-universal.zip` | Unzip and open `CAN Bus Bench.app` |
| Linux | `can-bus-gui-<version>-linux-amd64.deb` | `sudo apt install ./can-bus-gui-*.deb`; add the user to `dialout` if the serial port is denied |

The app looks for the board's USB identity (`0xC0DE:0xCAFE`), selects that port and connects on
startup. If you plug in the board later, please click `Refresh` and then `Connect`. The first launch may
be blocked by SmartScreen or Gatekeeper because the packages are not code-signed; see `USAGE.txt`
inside the archive.

## Run the GUI from source

```sh
cd gui
./run.command                 # macOS/Linux
```

```powershell
cd gui
.\run.ps1                     # Windows
```

Or, from the repository root:

```sh
cargo run --release -p can-bus-gui
```

The Theme selector in the top-right follows the system appearance by default and can be set to
System, Dark or Light. The bottom Board messages log can be collapsed with its Collapse/Expand
button.

## Use

1. Power the board from USB or the external supply, and connect the board's USB-C port to the
   computer.
2. In the GUI, press `Refresh`, choose the board's `usbmodem`/`ttyACM`/`COM` port, then `Connect`.
   Tick the buses to enable in the top `Buses` row. The firmware answers with `CAPS` and `STATUS`;
   the motor lists of the enabled buses are sent automatically.
3. Open `Motors...` and choose the bus tab. For each motor choose its CAN ID, model and control
   mode. CAN2/CAN3 only list the confirmed DAMIAO FD models and modes. `Apply config` sends the
   lists; it is refused while the test is running.
4. Set each target, or use `Target all` for the bus shown in the metrics tab. Choose closed loop or
   open loop, then `START` (all enabled buses).
5. Watch `Bus load`, `Session loss`, each motor's `Age`/`Loss`, TEC/REC and the speed plot. `STOP`
   and `ZERO` send the mode's disarm or zero command.
6. `Clear stats` resets the counters while stopped. `Save`/`Load` keep a named JSON profile under
   `profiles/`.
7. A test that runs while connected writes `logs/can-bus_<epoch>.csv`, one row per telemetry line.

Both firmware images share the GUI's `Diagnostics` panel. It keeps the latest 600 messages with
elapsed timestamps. Filter by level or bus and choose `Export log` to save the visible entries
under `logs/`. Persistent telemetry faults are logged on change and recovery. A bus without
telemetry for 1 s raises a link error. Motor feedback warnings use 20 ms while running and
200 ms while stopped. Update the board firmware to see feedback age while stopped.

The GUI requires bench firmware with `CHECK` support. It verifies configuration replies before
sending `START` and waits up to 5 s for all enabled buses to be ready. A failed configuration,
timeout or disconnect cancels the request. Press `START` again after resolving the issue.

The firmware starts only when every configured motor has replied within 200 ms. While running, it
stops on three seconds without a host command, 100 ms without any feedback, or the host
disconnecting. A motor whose feedback is missing is commanded to zero; position and hybrid modes
drop the setpoint.

## Verification

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo build --release -p can-bus-gui

cd firmware
cargo clippy --release -- -D warnings
cargo build --release
```

CI runs the host checks on Windows, Linux and macOS, and the firmware build on Linux. The project has been built on macOS and passed all host tests there.
