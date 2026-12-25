# Wiimote tracking viewer

Standalone Linux framebuffer diagnostic. Launch `wiimote_viewer.sh` from
MiSTer's **Scripts** menu with `fb_terminal=1` (or `2`). Connect a Wiimote first,
or connect it while the viewer is open. Turn on the sensor bar.

The display shows all four IR slots, including additional lights that are not
selected for aiming. Colours identify slots, not physical LEDs: the camera can
reassign slots. A white line marks the pair selected by the same `wiimote_ir.h`
code used in MiSTer. A cross marks its midpoint. Rotation uses the matching
accelerometer when available. Coordinates are raw camera coordinates, not
calibrated screen coordinates. No aim filter or gyro prediction is applied.

The tracking plot targets 60 frames per second. Numeric readouts and status
text refresh at 10 Hz so the moving points take priority. Mirroring and device
selection update the relevant text immediately.

- **Q**, **Escape**, or Wiimote **Home**: exit.
- **N** or **Tab**: select the next connected Wiimote.
- **R**: reset pair tracking.
- **M**: mirror the camera view horizontally; coordinate readouts remain raw.

This program reads input without grabbing devices, changing calibration, or
changing camera sensitivity. The Scripts menu handles display/input switching;
the viewer restores terminal mode and framebuffer contents on normal exit and
handled termination signals. Do not start it over SSH while playing a core:
MiSTer's input grab would prevent live event delivery. `--probe` and `--headless`
do not touch the display and can be run over SSH.

Build on the development machine:

```sh
make -C tools/wiimote_viewer CXX=/opt/gcc-arm-10.2-2020.11-x86_64-arm-none-linux-gnueabihf/bin/arm-none-linux-gnueabihf-g++
```

Install `bin/wiimote_viewer/wiimote_viewer` as
`/media/fat/Scripts/.wiimote_viewer` and the launcher alongside it as
`wiimote_viewer.sh`. The hidden executable stays out of the Scripts menu.
No MiSTer binary or kernel replacement is needed.

Diagnostic options:

```sh
.wiimote_viewer --probe
.wiimote_viewer --headless --seconds 3
.wiimote_viewer --demo --snapshot /tmp/wiimote-viewer.ppm
```

`--probe` lists compatible IR devices and framebuffer geometry. `--headless`
prints a final point/pair summary. `--demo --snapshot` renders synthetic points
to a PPM image without needing a framebuffer or Wiimote.
