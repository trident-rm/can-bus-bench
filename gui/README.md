# can-bus-gui

The serial console. eframe/egui on the host, `serialport` for the board's USB CDC port. One binary
for Windows, Linux and macOS.

The top `Buses` row selects any mix of CAN1 (classic) and CAN2/CAN3 (CAN FD). Motor setup has one
tab per bus; CAN2/CAN3 only offer the confirmed DAMIAO FD models and modes. Metrics and the speed
plot follow a bus tab, while the motor table shows every enabled bus.

At startup the GUI looks for the board's USB identity (`0xC0DE:0xCAFE`) and connects automatically.
`Refresh` also prefers that port; the port combo and `Connect` remain available when detection fails.

Connecting to the dedicated arm image (`Robot arm test platform` product string) switches to a
read-only `Robot arm analysis` window. The nine joints are hardcoded (3× DM6248P, 3× DM4340,
DM4310, 2× DM3507); it shows the same `$S` bus metrics and per-joint fields as the main view, the
`$P` target/angle pairs and a 30 s angle plot, and logs `$S` to CSV. It sends `PING` every second and
never downloads a `CFG` list.

```sh
./run.command               # macOS/Linux
.\run.ps1                   # Windows
```

