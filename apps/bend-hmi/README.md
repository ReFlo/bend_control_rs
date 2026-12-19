# bend-hmi (`bend-control`)

Operator application of the bend control: Slint GUI (1280×800, layout and
images of the Python version), settings in `Settings.INI`, machine backend
`gpio` (Raspberry Pi GPIO), `mcu` (STM32 over a serial link) or `sim`
(simulator).

## Build

| Target | Command |
|---|---|
| Development PC (window) | `cargo run -p bend-hmi -- --simulate` |
| Raspberry Pi, KMS/DRM, no window system | `cargo build -p bend-hmi --release --no-default-features --features kms` |
| Raspberry Pi, KMS with libseat (no root) | `... --features kms-libseat` |

Features: `desktop` (default: winit window, FemtoVG + software renderer),
`kms` (linuxkms + libinput, FemtoVG + software renderer). If OpenGL does not
work on the display, start with `SLINT_BACKEND=linuxkms-software`.

## Command line

```
bend-control [--config PFAD] [--simulate | --backend gpio|mcu|sim]
             [--serial-port GERÄT] [--fullscreen] [--relays-off]
```

* `--config`: default `/var/lib/bend-control/Settings.INI` on Linux,
  `./Settings.INI` elsewhere (created with defaults if missing).
* `--simulate` or `BEND_SIMULATE=1`: simulator backend; with the `desktop`
  feature a simulator panel (beam speed, stop position, remote START/STOP,
  fault injection) is shown next to the machine screen.
* `--backend` overrides `backend` from the INI file; `--serial-port`
  overrides `serial_port` (default `/dev/ttyAMA0`, 921600 Bd).
* `--relays-off`: switch the GPIO relays off and exit (systemd
  `ExecStopPost`).

## Behaviour

* Start-up: zeroing dialogs for the beam and the stop.
* Main page: target ("Soll"), current angle ("Ist"), stop position
  ("Anschlag"), keypad, four stop buttons, Start/Stop, message banner
  (result, rejected start, latched fault with "Quittieren"), status line.
* `CCCCC` opens the settings page: zeroing, "Fertig", diagnosis panel.
* Start inhibit: while the settings page or a zeroing dialog is open
  (including a dialog that reopens by itself), the machine refuses every
  start, also the hard-wired remote START (`Cmd::InhibitStart`, derived
  from the page in `UiModel::start_inhibited`). Stop is never affected; a
  running bend keeps running when the settings page is opened.
* Length and angle show the current value rounded to 0.1; a field is
  redrawn only when its text changes. The length display has a hysteresis
  of one encoder count around the rounding boundary, so a stop resting on
  a boundary does not flicker when its encoder dithers by one count.
* `set_angle` and `stop_offset` (selected stop button) are saved like the
  Python version did (debounced, atomic). A stop position typed on the
  keypad changes the offset in memory only, as in Python.
* Under systemd (`Type=notify`): `READY=1`, and `WATCHDOG=1` only while the
  machine's snapshot advances.
* Panic hook: relays off through an independent path (`gpio`) and `Stop`
  to the machine before aborting.

All decisions live in `src/ui_model.rs` (unit-tested without Slint);
`ui/app.slint` only binds properties and callbacks.
