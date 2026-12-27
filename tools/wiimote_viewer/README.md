# Wiimote tracking viewer

Standalone Linux framebuffer diagnostic. Launch `wiimote_viewer.sh` from
MiSTer's **Scripts** menu with `fb_terminal=1` (or `2`). Connect a Wiimote first,
or connect it while the viewer is open. Turn on the sensor bar.

The display shows all four IR slots, including additional lights that are not
selected for aiming. Colours identify slots, not physical LEDs: the camera can
reassign slots. A white line marks the pair selected by the same `wiimote_ir.h`
code used in MiSTer. A cross marks its midpoint. Rotation uses the matching
accelerometer when available. Coordinates are raw camera coordinates, not
calibrated screen coordinates. No aim filter is applied; gyro predictions appear
only in the optional diagnostic overlay.

The tracking plot targets 60 frames per second. Numeric readouts and status
text refresh at 10 Hz so the moving points take priority. Mirroring and device
selection update the relevant text immediately.

- **Q**, **Escape**, or Wiimote **Home**: exit.
- **N** or **Tab**: select the next connected Wiimote.
- **R**: reset pair tracking.
- **M**: mirror the camera view horizontally; coordinate readouts remain raw.
- **G**: toggle gyro analysis and direction overlays.
- **C**: restart the viewer's gyro zero calibration and clear its estimates.
- **S**: save a diagnostic report to `Scripts/wiimote_gyro_<remote-MAC>.txt`.

For gyro analysis, press **G**, put the remote still on a table for about a
second, then aim at the powered sensor bar. Rotate gently around your wrist,
first left/right (yaw), then up/down (pitch), then twist (roll). Exercise each
axis separately and in both directions while keeping both LEDs visible. Avoid
sliding the remote or changing distance. Repeat until each row has enough
evidence; **S** saves the current estimates and raw/zero sensor values for review.
The report is overwritten on the next save for that remote.

The signed bars show bias-corrected **RX/yaw, RY/roll, RZ/pitch** in nominal
degrees/second. Yellow crosses show the **current position estimated using
Main's gyro mapping**, overlaid on the live IR points. They start together and
should overlap during rotation when the direction and sensitivity agree. The
yellow arrow shows the discrepancy from the current IR midpoint. Visible IR
re-anchors the gyro once per second (and immediately on reacquisition) to bound
drift; **R** also requests a new anchor.
The blue arrow shows midpoint movement over the last roughly 0.1-second IR
window. These overlays remain in camera coordinates and follow the mirror
setting. Roll is also visible as a rotation of the yellow pair, even when its
midpoint stays still. Without IR, the gyro overlay continues only until one
second after its last anchor, then hides until IR returns. No learned gains are
applied to the overlay: its purpose is to reveal disagreements with Main.

Each axis reports a signed **gain relative to Main**, an uncentered correlation,
and accepted window counts for positive/negative sensor movement. A negative
gain indicates reversal relative to Main. For example, `-1.5` suggests reversing
that axis and multiplying its current contribution by 1.5. `CONSISTENT` requires
at least 24 usable windows, at least six in each direction and strong agreement.
Mixed-axis movements, large jumps, changing LED separation and strong
acceleration are rejected. Learning pauses when IR is lost or samples are stale.

These are **approximate IR-derived estimates, not factory sensitivities**.
Translation can resemble rotation, and the assumed camera focal length (1280
pixels, matching Main) can affect gains. A consistent fit is evidence of agreement
under the tested movements, not proof of correct factory calibration. The viewer
does not apply these estimates to Main or alter saved aiming calibration.

During graphical operation the viewer exclusively captures the selected
Wiimote's button node. A/B are ignored, and Home exits. This prevents Main from
translating the controller's Back button into a keyboard Escape that would close
the viewer. The capture is released on exit, disconnect or device selection.
Keyboard Q/Escape still exit normally. Headless checks do not capture buttons.
No saved calibration or camera sensitivity is changed.
The Scripts menu handles display/input switching;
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
.wiimote_viewer --demo --gyro --snapshot /tmp/wiimote-gyro-demo.ppm
```

`--probe` lists compatible IR devices and framebuffer geometry. `--headless`
prints a final point/pair summary. `--demo --snapshot` renders synthetic points
to a PPM image without needing a framebuffer or Wiimote.
`--gyro` starts in gyro analysis view; `--probe` also lists the MotionPlus node.
