# TDM Acquisition

Hologram acquisition software for Tomographic Diffraction Microscopy (TDM).
Controls a GenICam-compatible camera and LabJack U3 (LV or HV) with LJTick-DAC for automated beam steering
during off-axis holographic tomography experiments.

Adapted from the acquisition module of [MTD_transmission](https://github.com/madeba/MTD_transmission) by Matthieu Debailleul (IRIMAS, Université de Haute-Alsace). Ported from the Pleora eBUS SDK to [Aravis](https://github.com/AravisProject/aravis) for multi-vendor camera support without vendor CTI files.

## Changes from upstream

Key differences from the original [MTD_transmission](https://github.com/madeba/MTD_transmission) acquisition module:

- **SDK migration**: From Pleora eBUS SDK to Aravis; supports any GenICam-compatible camera (GigE Vision, USB3 Vision) without vendor SDK or CTI files
- **DAC settling fix**: Reference acquisition now waits for DAC settling (100 ms) before image capture, rather than after
- **Configurable pixel format**: Camera pixel format is configurable (Mono8, Mono12, Mono16) via config file, defaulting to Mono8
- **Signal handling**: SIGINT (Ctrl+C) and SIGTERM request cooperative shutdown, restoring free run and parking the DAC in normal program context
- **Error handling**: Structured exception handling with proper camera cleanup on failure
- **Codebase cleanup**: Translated from French to English; removed unused functions and dead code

## Hardware

- GenICam-compatible area-scan camera (GigE Vision or USB3 Vision)
- LabJack U3 (LV or HV) with LJTick-DAC on FIO4/FIO5
- Tip-tilt mirror (galvanometric or piezo)

Cameras are looked for on USB3 Vision first; GigE Vision cameras are found when no USB3 Vision camera is connected, or when the requested `--CAMERA_ID` is absent from the USB3 list (Aravis's GigE discovery waits about a second on every search). `--CAMERA_ID identity` matches the serial number or Aravis device id, and never substitutes another camera. Without that option, CLI mode prompts when several cameras are found; session mode requires an identity unless exactly one camera is found.

## Dependencies

- [Aravis](https://github.com/AravisProject/aravis) (0.8.x)
- LabJack driver libraries
- OpenCV >= 4.x
- libtiff
- libjxl (JPEG XL; `sudo apt install libjxl-dev`, found through `pkg-config libjxl`; tested with 0.7.0 and 0.11.1)

### Installing Aravis

On Ubuntu/Debian:

```bash
sudo apt install libaravis-dev
```

On other distributions, or to build from source, see the [Aravis documentation](https://aravisproject.github.io/aravis/aravis-stable/building.html).

### Device access

Without these a normal user cannot open the devices. No vendor camera SDK is needed.

- **Basler camera (USB3 Vision)**, as `/etc/udev/rules.d/69-basler-cameras.rules`:

  ```
  SUBSYSTEM=="usb", ATTRS{idVendor}=="2676", MODE:="0666", TAG+="uaccess", TAG+="udev-acl"
  ```

- **LabJack U3**: the LabJack exodriver (`liblabjackusb`) and, as `/etc/udev/rules.d/90-labjack.rules`:

  ```
  SUBSYSTEM!="usb_device", ACTION!="add", GOTO="labjack_rules_end"
  ATTRS{idVendor}=="0cd5", MODE="0666", GROUP="adm"
  LABEL="labjack_rules_end"
  ```

  `libLjack` and `libmsleep` are loaded from `/opt/lib_tomo`, which must be listed in `/etc/ld.so.conf.d/`.

Then run `sudo udevadm control --reload` and replug the devices.

## Build

```bash
make
make test
```

## Configuration

Paths are read from `~/.config/gui_tomo.conf`:

| Key | Description |
|-----|-------------|
| CHEMIN_CONFIG | Configuration directory |
| CHEMIN_ACQUIS | Hologram output directory for a session `RUN` without `--CHEMIN_ACQUIS` (the GUI always sends it); a one-shot launch must give `--CHEMIN_ACQUIS` |
| CHEMIN_RESULT | Results directory |

Within `CHEMIN_CONFIG`, acquisition parameters are read from `acquisition.conf`,
falling back to `config_manip.txt`; processing parameters (including `AMPLI_REF`
before CONFIG_SCHEMA 3, below) are read from `processing.conf`, falling back to `recon.txt`. If both names for
either role exist, the program stops with an error naming both files. It prints
the selected path for each role and never searches `legacy_schema1/` backups.
If neither name exists, the existing missing-file diagnostics and defaults apply.
A config line is `KEY value`: the key is the line's first word (leading blanks allowed), separated from the value by
spaces or tabs (aligned columns work); the value is the rest of the line up to a `#`, without the blanks around it
(internal ones kept). `KEY=value` is not read. A key with no value (a bare key, blanks or a comment only) counts as
absent, as in the GUI's numeric reads. The GUI still keeps a comment in its text values, so give a text key
(`SCAN_PATTERN`, `PIXEL_FORMAT`, ...) its comment on the line above. A path is cut at a `#`: never use one in
`CHEMIN_ACQUIS`, the output folder where the program deletes only its earlier acquisition files before a scan.

The key-value reader ignores unused keys such as `MODALITY` and `QWLSI_MASK_*`; `CONFIG_SCHEMA` only chooses the
`AMPLI_REF` file, and an absent `CONFIG_SCHEMA` remains compatible with schema 1.
Command-line `--KEY value` overrides still take precedence, including
`--CHEMIN_CONFIG path`.

CONFIG_SCHEMA 3 (the GUI's B213/B211 configs): `NXMAX` is no longer a setting. Without an `NXMAX` line or `--NXMAX`,
the program derives it as the GUI does, `round(CROP_NA / LAMBDA * TPCAM / Gt * DIM_ROI)` clamped to [1, DIM_ROI/2],
with `CROP_NA` absent meaning `NA` and Gt = (F_TUBE / F_OBJ) / RF (each input `--KEY` overridable; 73 at 633 nm and
94 at 488 nm with the 2048 ROI and the live optics), prints it with its inputs, and stops before anything moves when
an input is missing or not positive. An existing `NXMAX` or `--NXMAX` is used as before. `AMPLI_REF` is read from
`acquisition.conf` when it says `CONFIG_SCHEMA 3`, from `processing.conf` otherwise (`--AMPLI_REF` overrides both).

Acquisition parameters in `acquisition.conf` (or legacy `config_manip.txt`):

| Parameter | Description |
|-----------|-------------|
| DIM_ROI | Camera ROI dimension (px). Set to -1 with OFFSET_ROI_X/Y to skip ROI config |
| OFFSET_ROI_X | Camera ROI X offset (px) |
| OFFSET_ROI_Y | Camera ROI Y offset (px) |
| PIXEL_FORMAT | Pixel format: Mono8, Mono12, or Mono16 (default: Mono8) |
| NB_HOLO | Number of holograms |
| NXMAX | Crop half-width in Fourier bins; RANDOM_POLAR snaps to its 2 NXMAX grid. Absent: derived (CONFIG_SCHEMA 3, above) |
| SCAN_PATTERN | Scan pattern name |
| VXMIN/VXMAX/VYMIN/VYMAX | Pupil edge, mirror X voltage (VXMIN low side, VXMAX high side) and Y voltage (VYMIN low side, VYMAX high side) |
| NA_COND_LIM | Fraction of VXMIN..VYMAX scanned about their middle, in (0, 1] |
| FSM_SETTLE_MS | Delay between a DAC command and its software-triggered exposure. If omitted, the generated schedule uses 5 ms when every consecutive command step is at most 0.75 V and 95 % of them at most 0.5 V, 10 ms up to 1.0 V, otherwise 100 ms. |
| FSM_OVERLAP | 0 (default): sequential acquisition; 1: overlap the next mirror move and previous image write with the current frame transfer, pipelined (the next trigger during the current frame's readout) when the camera reports a frame period from 12 ms to 1 s, else in order (below). Other values are errors. |
| FSM_OVERLAP_MARGIN_US | Exposure guard added before the next mirror move, in microseconds (default 500; integer range 0-100000). |
| FRAME_FORMAT | `jxl` (default, also when absent): the frames are written as lossless JPEG XL, `iNNN.jxl` (see "Frame files"). `pgm`: uncompressed `iNNN.pgm`, written inside the frame loop as before. Other values are errors, refused before the folder is cleared; so is the key given without a value (`--FRAME_FORMAT ""`, a config line with the key alone): only an absent key means the default. |
| FRAME_JXL_EFFORT | JPEG XL effort of the `jxl` frames, both lossless: `2` (default, also when absent) smaller files, `1` faster encoding and larger files. Any other value, the key given without a value included, is the error `FRAME_JXL_EFFORT must be 1 or 2`, refused before the folder is cleared; it is checked with `FRAME_FORMAT pgm` too, where it is unused. |
| SCAN_SEED | Optional unsigned seed used to reproduce RANDOM_POLAR schedules |
| FERMAT_SHIFT | RUN or one-shot argument only. Radial shift in index steps, `0 <= shift < 1` (default 0). |
| FERMAT_TURN_DEG | RUN or one-shot argument only. Turn about the scan centre in degrees, `0 <= turn < 360` (default 0). |
| FERMAT_STRIDE | RUN or one-shot argument only. Golden-angle multiplier, unsigned decimal integer from 1 to 1000 (default 1). |
| FSM_SCHEDULE | Command line only (`--FSM_SCHEDULE path`, the GUI's one-shot probe field): an FSM schedule (below) that replaces the scan pattern and NB_HOLO for that run. A key in acquisition.conf is ignored. |

## Scan Patterns

| Pattern | Description |
|---------|-------------|
| ROSACE | Rose (rhodonea) curve |
| FERMAT | Golden-angle Fermat points, scanned in equal-area rings from the centre |
| ARCHIMEDE | Archimedean spiral |
| ANNULAR | Concentric circles |
| UNIFORM3D | Uniform spherical sampling |
| RANDOM_POLAR | Random polar on sphere |
| STAR | Radial star axes |

Since 2026-10-29, FERMAT uses unsnapped spiral points with no grid and walks
equal-area rings from the centre outwards, alternating direction in each ring.
The base pattern is independent of wavelength and NXMAX. Session protocol 5
adds per-run FERMAT bands. Frame 0 stays at the scan centre. For every other
point k in 1 through N−1, the normalized radius is
`10 sqrt((k + shift) / N)` and the angle is `k × stride × golden + turn`.
Ring traversal uses the unturned strided angles. Only N and stride change
the order. In the GUI, rotated bands step by one golden angle, strided bands
by B golden angles for B wavelengths. Each uses the shift `(j + 0.5) / B`
and turn `j × 137.50776405003785°` modulo 360, with j starting at zero by
ascending wavelength. The GUI sends both decimals to six places.

The acquisition program ignores the three keys in configuration files.
Shift and turn accept complete decimal words with a decimal point or exponent allowed.
A non-default pattern requires `SCAN_PATTERN FERMAT` and is incompatible
with `--FSM_SCHEDULE`. Invalid arguments return `ERROR` in a session before
clearing files or moving the mirror. Auto settle uses the actual commands.
At the limits below the rotated 400-frame band 1/3 takes 10 ms and the
strided one takes 100 ms. Keep its recorded table for replay.

Recorded `fsm_frame_commands.csv` files keep older datasets correct by retaining
their original coordinates and voltages. Since session protocol 4 the scan is
NA_COND_LIM of the limits about their middle; before, the limits' box was scaled
about 0 V (the GUI still replays such runs).

The cross-repository fixture `tests/fixtures/fermat_rings_rig_400.csv` records
400 frames at VXMIN=-3.7759, VXMAX=3.9288, VYMIN=-2.7571, VYMAX=2.5481 and
NA_COND_LIM=0.978, including the centre frame, written by the protocol 4 builder
(scan about the limits' middle). Run `make fermat-fixture` to regenerate temporary files
and compare all three byte for byte, including the band 1/3 fixtures
`fermat_rings_rig_400_band1of3.csv` and `fermat_rings_rig_400_band1of3_stride3.csv`
(shift 0.500000, turn 137.507764 degrees, stride 1 and 3 respectively).
The scan-schedule test checks all three within 1e-9. These paths and the five timing
CSVs link into `third_party/irimas-core`. Regenerate deliberately in the canonical
core repository following its README. Never write through the links.

Before capture, the program writes `fsm_frame_commands.csv` beside the images.
It contains one row per image (`i000` is the centre) and is the authoritative
record of normalized scan coordinates and commanded DAC voltages. Holograms are
software-triggered only after the corresponding DAC command has settled.
The automatic settle comes from a rig series on one bead (2026-10-28):
5 ms matched 300 ms on `UNIFORM3D` (p95 0.40-0.46 V, max 0.73 V);
`FERMAT` needed 10 ms for the mean position (5 ms left about 5 % of jumps
of 1 V or more). A rig check of two blank-field runs at the same place
(2026-11-08) tested repetition frame for frame: the small steps of `UNIFORM3D`
and ring `FERMAT` repeated much better at 5/10 ms (f_nc 0.07-0.09 against
0.013 settled), but larger random jumps up to
5.9 V did not at 5-70 ms; 100 ms repeated on all tested steps, at a cost of
about 8x per frame. The 10 ms tier ends at 1.0 V (0.80-1.0 V extrapolates
from the smooth-scan controls). Larger steps use 100 ms, including the
unmeasured `(0, 8 V)` intensity-reference move when enabled.
An explicit `FSM_SETTLE_MS` always overrides this selection.

With `FSM_OVERLAP=0` (or unset), each frame keeps the sequential order: DAC A+B,
relative settle sleep, trigger, pop, write, return buffer. With `FSM_OVERLAP=1`,
command 0 starts the first settle before the loop, and the loop runs in one of two
orders.

**Pipelined** (since B425, December 2026), when the camera's frame period, read
once per run before the stream starts, is from 12 ms to 1 s: the period is
`max(SensorReadoutTime, 1 / ResultingFrameRate)` (both read, never written; 12.374
ms at 2048 x 2048 Mono8 on the rig's acA2440-75um, 14.07 ms at the full sensor).
Trigger k + 1 then goes out while frame k is still read out. The camera starts no
exposure sooner than its frame period after the previous one, and drops a trigger
that would need it with no frame, no frame-id gap and no error. So each trigger
waits at least the frame period after the previous trigger call **returned**: the
camera ran trigger k no later than its call returned and runs trigger k + 1 no
sooner than its call starts. The camera's spacing is then `period + post + pre`
(`post`: the previous call's return after its exposure started, `pre`: this
exposure's start after its call started; at least 0.27 ms on the rig), whatever a
USB stall does inside either call. An iteration waits until its DAC command has
settled and until the frame period has passed since the previous trigger returned,
triggers frame k, waits until trigger return plus exposure plus margin, commands
k+1 (if any), then pops, checks, writes and returns frame k-1. Frame 0 is the
anchor: it is popped before trigger 1, when only trigger 0 is out. A frame costs
`max(period + call, exposure + margin + DAC + settle + call)`: at 2048 x 2048
Mono8 and settle 5 ms about 13.1 ms at bright colours and 19.4 ms at an 11.75 ms
exposure (in order: 13.4 and 24.9 ms). `ResultingFrameRate` at exposures longer
than 0.234 ms has never been recorded, and safety does not depend on it: the start
spacing is at least `SensorReadoutTime` plus `post + pre`, and exposure k + 1
starts after its DAC write and settle, which follow trigger k's return plus the
exposure and margin, so after exposure k ended. A wrong value can only make the
loop slower.

Each frame j >= 1 is checked before it is written (`frame_sync_error`). Frame j
is popped after trigger j + 1 went out, so the oldest frame in flight is the frame
of trigger j or, if the camera dropped trigger j, of trigger j + 1. Against frame
j - 1 (already checked) its camera frame id must be the next one, and its camera
spacing must lie in the trigger-call interval of the timing rules (`[trigger_start[j]
- trigger_done[j-1], trigger_done[j] - trigger_start[j-1]]`) widened by 2 ms. A
call that stalls before the camera runs its trigger widens the next frame's
interval by that stall (on the rig a call once took 12.7 ms, 12.6 ms of it before
the exposure started), so the loop keeps a **schedule guard**: trigger k starts at
least `call[k-2] + 2 x 2 ms + 0.5 ms` after call k-1 returned (`trigger_start[k] >=
trigger_done[k-1] + call[k-2] + 4.5 ms`; it only delays a trigger after its DAC
write and settle; on the scans recorded up to December 2026 it would have
stretched 116 of 97,041 triggers). The frame of
trigger j + 1 then lies at least 2.5 ms beyond frame j's widened interval, whatever
any call did: a dropped trigger always fails the check. The check also refuses a
frame when the next trigger call started less than `2 x 2 ms` plus the previous
call's duration after this one returned (the two candidates could not be told
apart); the guard keeps that from happening, the check keeps it true if the
schedule ever changes. A failed check stops the scan: frames 0..j-1 are on disk,
frame j and anything after it are not written, and the run fails with `frame
iNNN arrived out of step with its trigger (<reason>): a trigger was dropped or a
frame was lost; frames from iNNN on were not saved` (stderr and the run's error).
A frame that never arrives makes a later pop time out (5 s): a scan with fewer
frames than triggers never ends as a success.

**In order** otherwise (a frame period below 12 ms, e.g. 6.3 ms at 1024 x 1024, or
a camera without the two nodes, as the Aravis Fake camera): each iteration waits
until its DAC command has settled, triggers frame k, waits until trigger return
plus exposure plus margin, commands k+1 (if any), writes and returns the held
buffer for k-1 (if any), then pops and holds frame k. The last frame is written and
returned after the loop. The next trigger waits for the current frame to arrive,
so this order cannot overtrigger. The startup line `Frame loop pipelined=1
trigger_spacing_ms=12.374 sensor_readout_us=12374 resulting_frame_rate_hz=80.8146`
or `Frame loop pipelined=0 (<reason>) sensor_readout_us=na
resulting_frame_rate_hz=na` says which order an overlap run takes.

In both orders mirror movement, settling and disk writes overlap the USB transfer.
The loop itself runs on one thread and the pixel data are unchanged; with JPEG XL
frames (the default) "write" means copying the frame into the writer's queue (next
section). An FSM schedule (below) always runs the sequential order.

### Frame files

By default (`FRAME_FORMAT` absent or `jxl`) each hologram is written as `iNNN.jxl`:
lossless JPEG XL at effort 2 by default or 1 (`FRAME_JXL_EFFORT`), 8 bits for Mono8
and 16 bits for Mono12/Mono16 (the 16-bit container the PGM frames use). The frame
loop only copies the pixels out of the camera buffer into a queue and returns the
buffer to the camera; writer threads (half of the machine's hardware threads, 2
to 64: 12 on 24 hardware threads, 16 on 32; 8 when the count is unknown) at nice 10 (the loop's
thread keeps the CPU) encode the frames, one codec thread per frame, and write them
through the run folder's handle. The queue holds
at most 2 GiB of frame bytes (512 Mono8 frames at 2048 x 2048; a single larger frame
is still accepted): when it is full the loop waits until a frame is on disk, so the
scan slows down and `frame_timing.csv` shows it, and no frame is dropped. The run
ends only when every queued frame is on disk, also after Ctrl+C, a stop or a
failure: the timing files, the `frames` count and the exit status come after that. A frame that could not
be encoded or written fails the run with its error like a failed PGM write; the
scan stops at the next frame, the frames already queued are still written, and
`frames` counts the files written. When several frames failed, the run's error is
that of the lowest frame index. A process that is killed loses the frames still
in the queue (one frame at most with `pgm`).

Once the queue has drained, a JPEG XL run prints what the writer did with the
program's other output: on stdout from the command line, on stderr in session mode
(a session's stdout carries protocol replies only):
`Frame writer: effort=E workers=W frames=N encode_ms=X drain_ms=D bytes=B`, with
the effort, the writer threads, the frames written, the mean encode time of one
frame on its thread, the time from the last frame leaving the camera buffer to the
last frame on disk (both in milliseconds) and the frame files' total size in bytes.
A session's `DONE` reply carries the same figures (Session mode).

In both formats each camera buffer is checked before its frame is stored: its pixel
format must be the run's `PIXEL_FORMAT` (a camera that refused the format only
prints `Error setting pixel format`, and a one-shot run does not read it back) and
its rows must not be padded. Otherwise the frame fails like a failed write, with
`camera buffer is <format>, the run asked for <PIXEL_FORMAT>` or `camera rows are
padded by N bytes`, and the scan stops: nothing is stored with the wrong depth or
with shifted rows.

Each file is a JPEG XL container holding one frame and, before the codestream, an
uncompressed `pgmh` box with the exact header OpenCV writes for that frame as PGM
(`P5\n<width> <height>\n255\n`, or `65535` for 16 bits). This is the layout of the
frame archives of the qwlsi-gui application, which reads these files directly; its
`--restore-frames` gives back, byte for byte, the PGM that `FRAME_FORMAT pgm`
writes. `include/frame_jxl.h` forwards to the shared encoder and decoder in irimas-core.

A JPEG XL frame's modification time (and access time) is the wall-clock time the
frame left the camera buffer, taken in the frame loop before any wait on a full
queue and set on the file after the write, through the descriptor it was written
with (never by name); it is not the time a writer thread finished it. It therefore means what a PGM frame's does, and increases with the
frame index: the qwlsi-gui application's phase-scale drift model and research
tools read frame times from it, and the application's compress and restore keep
these times. A frame whose time cannot be set fails like a failed write.

`FRAME_FORMAT pgm` is the opt-out: uncompressed `iNNN.pgm`, encoded and written
inside the frame loop while the camera buffer is held, with no queue and no extra
threads. `Intensite_ref.pgm` is a PGM in both cases.

At startup the program prints the effective mode, margin and camera exposure in
microseconds. It reads the GUI's retained exposure without changing it. Overlap
requires a readable positive exposure, `ExposureAuto` off, `SequencerMode` Off
and `TriggerDelay` zero (microseconds). Absent auto/sequencer/delay nodes are allowed;
unreadable or incompatible values warn and select the sequential loop.
When sequential mode was requested, a nonfixed exposure produces a note that slack
checks are skipped, without fallback wording. The separate
intensity-reference capture is unchanged. Trigger failures, timeouts, incomplete
buffers, image write failures and (pipelined) a frame out of step with its trigger
return all held buffers, save diagnostics and stop acquisition; in the pipelined
order the frames already exposed are checked and saved first, up to the first one
that fails.

A failed FSM DAC write (USB transfer or I2C error) is otherwise silent: the LabJack
library only prints it and counts it in its DAC handle, which the program reads
around each write, and the program checks the I2C acknowledgements of each axis (a
NACK, e.g. a loose LJTick-DAC on a working U3, is printed but not counted). The frame loop repeats a failed write once, immediately;
`dac_start_ms` keeps the first attempt's start and `dac_done_ms` follows the repeat,
so the settle wait counts from the write that landed. A second failure stops the
scan at that image like a failed trigger (in overlap the frame before it, already
exposed, is still saved), prints `FSM DAC write failed twice at image k: stopping;
check the LabJack U3 USB connection` and the run exits non-zero. The scan-centre
move before the scan and the move to the intensity reference get the same retry and
stop the run with an error before their frames are taken; the move away after the
reference frame and the 0 V parks at exit and on Ctrl+C only warn (the reference
frame is kept; `mirror not parked at 0 V`).

After the frames (also after a failed frame) the program writes `frame_timing.csv`
beside them: schema version 2 retains the existing columns and their order, with
one row per commanded frame and the host time of each step of the frame loop in
ms from a steady-clock origin just before the first DAC command (`dac_start_ms`, `dac_done_ms`, `trigger_start_ms`,
`trigger_done_ms`, `buffer_ms` when the frame arrived, `written_ms` when its file was
written; buffer/written are -1 when unavailable), the settle, and the camera's `frame_id`,
`camera_timestamp_ns` (camera clock) and `system_timestamp_ns` (host clock at the
buffer's arrival). Two columns are appended: `exposure_start_host_ms`, the camera
timestamp mapped to the host clock, and `next_dac_slack_ms`, next DAC start minus
this frame's exposure end. They are empty without a clock mapping; slack is also
empty for the last frame or when exposure is unavailable/automatic/sequenced. On failure,
overlap may include the already commanded next frame with no received buffer, and a
DAC failure leaves its image's row with no trigger or buffer.
With JPEG XL frames (`FRAME_FORMAT jxl`, the default) `written_ms` is the time the
frame left the loop, copied into the writer's queue, not the time its file was on
disk; a wait for room in a full queue is part of it. A frame whose encoding or
write failed afterwards has -1, like a frame that was never written, so the timing
verdict is suspect. With `FRAME_FORMAT pgm` it is the time the file was written,
as before. The CSV schema and the verdict rules are the same for both.
In a pipelined scan `buffer_ms` and `written_ms` are the times the loop popped and
wrote (queued) the frame, after the next trigger: up to about one frame after it
arrived (`system_timestamp_ns` keeps the arrival). The camera timestamps and trigger times keep their meaning. A
frame that failed the sync check keeps its `buffer_ms` (the summary's `frames`
counts it, as it counts an incomplete buffer) and has `written_ms` -1.
Older acquisitions retain their schema 1 CSV (or have no timing CSV); no reader
depends on these diagnostics. Failure to write diagnostic files only warns.

When the camera provides `TimestampLatch` and `TimestampLatchValue` (nanoseconds),
the program records a camera/host latch before and after the loop. Host times just
before and after a latch command bound when it happened: the latch window. Each
latch is taken up to 5 times and the one with the narrowest window is kept; a
window of at most 0.25 ms ends the attempts, and so does a latch command that
fails (`narrowest_clock_latch`). One line per latch lists them on stdout:

```text
[frame-timing] latch_before attempts=3 kept_window_ms=0.192 windows_ms=1.712,0.305,0.192
```

Exposure timestamps are interpreted as exposure starts and mapped to host time
as an interval, from the two windows and bounds on the camera/host drift (host
elapsed / camera elapsed - 1 between -130 and +90 ppm:
`frame_clock_drift_min_ppm`, `frame_clock_drift_max_ppm`). A frame's interval is
the intersection of three: the two windows interpolated at its camera time, the
first window carried over the camera time since the first latch at a drift inside
the bounds, and the same from the last latch. The estimate is the interval's
middle. Each frame has its own uncertainty, the interval's half-width: near a
narrow latch that latch's half-window plus 110 ppm of the camera time to it
(0.11 ms per second), until the other window cuts in. It is never below the
narrower window's half-width (the floor: two wide windows whose drift range only
just meets the bounds leave a sliver, which says nothing about either latch).
When the two windows contradict the bounds (`clock_drift_bounded` false in the
JSON), only the interpolation is used: it needs the windows alone. The drift is
taken as one rate over the scan (a change inside it, e.g. a time-sync update
during the scan, is not modelled). It is about -20 ppm on the rig on a quiet
day; the kernel's time sync steers the host clock, and the bounds allow +-110 ppm
around that value (-86 ppm was recorded on 26 Nov 2026). They are an argued band
for this PC and camera, not a hard bound.

Next-DAC slack below minus the frame's uncertainty, or an exposure starting
before its own DAC completion plus settle minus that uncertainty, marks the scan
suspect. The raw minimum slack is still reported. The `latch_uncertainty_ms` on
stdout and in the JSON is the largest uncertainty of a frame that arrived. Without
the latch nodes, latch checks are skipped and the summary says `latch=absent`.
Present nodes whose latch or clock mapping fails report `latch=failed` (one valid
latch alone gives no mapping). A `latch_uncertainty_ms` above 0.5 ms, or any
finite `next_dac_slack_ms` in `[-uncertainty, uncertainty)` of its frame, makes
the summary suspect with the note `latch_uncertain`: latch checks are
inconclusive. This applies in both modes. Slack below minus the uncertainty
counts as a negative-slack frame and does not itself set `latch_uncertain`. The
absolute 0.5 ms cap also guards the settle check, whose margin cannot be
validated from next-DAC slack.

The summary also reports median/minimum/maximum trigger-to-exposure delays in ms,
relative to both `trigger_start_ms` (`trigger_start_delay_*_ms`) and
`trigger_done_ms` (`trigger_done_delay_*_ms`). The expected exposure start is between
those host trigger times. If the median delay from trigger start is below minus
the latch uncertainty (the reported one) or above the median trigger-call duration
plus that uncertainty plus 1 ms, the summary is suspect and notes that the
timestamp meaning is not the exposure start, making slack checks untrustworthy.
A single delay may be negative by less than its frame's uncertainty: the estimate
is the middle of an interval.

Both modes check consecutive frame ids (including duplicates/backward ids),
report `spacing_dev_median_ms` and `spacing_dev_max_ms` as the signed median and
maximum absolute excess of camera timestamp spacing outside the allowed trigger-call
interval `[trigger_start[k] - trigger_done[k-1], trigger_done[k] - trigger_start[k-1]]`.
Excess is zero inside the interval, negative below it, and positive above it; this
check needs no clock mapping. A maximum above 0.5 ms warns. All 15 good runs on
29 Oct had zero excess. Overlap also checks every next DAC
command against trigger return plus exposure plus margin. The summary on stdout is:

```text
[frame-timing] mode=overlap frames=400 id_gaps=0 dac_retries=0 spacing_dev_max_ms=0.000000 min_slack_ms=0.500000 trigger_start_delay_median_ms=0.150000 trigger_start_delay_min_ms=0.050000 trigger_start_delay_max_ms=0.250000 trigger_done_delay_median_ms=-0.130000 trigger_done_delay_min_ms=-0.230000 trigger_done_delay_max_ms=-0.030000 latch_uncertainty_ms=0.200000 latch=ok verdict=ok
```

`frame_timing_summary.json` contains the same fields, plus the median deviation,
violation counts, affected image indices, latch uncertainty in ms and both raw
camera/host latch windows (`latch_before`, `latch_after`), each with `attempts`,
the number of latch commands sent for it. `clock_offset_ms` and
`clock_drift_ppm` are the line through the two window midpoints, diagnostics that
no check uses; `clock_drift_bounded` (after `clock_drift_ppm`; `null` without a
mapping) says whether the two windows allow a drift inside the bounds.
Its first key, `rules_version`, is the version of the verdict rules that wrote it
(`frame_timing_rules_version` in `include/frame_timing.h`; 4 since B425, December
2026: the pipelined overlap order, the keys below and the trigger-spacing rule,
which only a pipelined scan can fail; 3 from B429, 2 Dec
2026: the interval mapping above with each frame's own uncertainty, and the keys
`attempts` and `clock_drift_bounded`; 2 from 29 Oct 2026: the latch and spacing
rules of that day and the `dac_*` keys, with one uncertainty for every frame, the
larger half-window, around the midpoint line). Summaries without it were
written under version 1 (before those rules), and a reader can re-check older ones:
`read_frame_timing_csv` reads `frame_timing.csv` back and `recheck_frame_timing`
runs today's check on its rows with the summary's settings, latch windows and (for
a pipelined scan) trigger spacing (the GUI shows that verdict and never rewrites the
file). Readers re-check only summaries below `frame_timing_rules_recheck_below`
(3): no program before rules 4 ran a pipelined scan, so a rules-3 summary's verdict
is today's. Bump `frame_timing_rules_version` whenever `check_frame_timing`'s
verdict rules change, and raise `frame_timing_rules_recheck_below` to it when the
change can alter the verdict of a scan an older program could record.
The timing header is maintained in irimas-core.
Rules 4's keys (after `margin_us`): `pipelined` (true when the scan ran in the
pipelined order), `trigger_spacing_ms` (the camera frame period it kept from each
trigger call's return to the next call's start; `null` when not pipelined) and
`pipeline_fallback_reason` (why an overlap scan ran in order: `camera reports no
SensorReadoutTime or ResultingFrameRate`, `camera frame period 6.306 ms is below
12.000 ms`, ...; `null` otherwise); after `overlap_violations`,
`trigger_spacing_violations`: pipelined triggers that started less than
`trigger_spacing_ms` (less 0.002 ms for the CSV's 1 us rounding,
`frame_trigger_spacing_tolerance_ms`) after the previous call returned, each
counted against the previous frame that arrived; after `dac_write_failed`,
`sync_lost_at_image`: the frame that failed the live sync check (`null`: none). Either
makes the timing suspect. A re-check keeps the recorded `sync_lost_at_image`, which
the CSV cannot show.
The JSON also records `requested_mode` (from `FSM_OVERLAP`), `mode` (actually run),
`fallback_reason` (`null` without a fallback), `settle_ms` (`null` with
`settle_ms_min`/`settle_ms_max` for an FSM schedule), `exposure_us` (`null`
when unavailable or unreliable), and `margin_us`. A local invalid-exposure check
in the loop also falls back to sequential order and records its reason.
`id_gaps` counts nonconsecutive transitions; `frames` counts received buffers.
`dac_write_retries` (`dac_retries` on stdout) counts frames whose first DAC write
failed and whose retry landed, with their indices in `dac_retry_images`; a retry
alone leaves the verdict,
since the settle checks count from the repeat. `dac_write_failed` is true when a
repeat failed too, and makes the timing suspect (the scan is incomplete anyway).
Summaries written before 29 Oct 2026 lack these three keys: read them as 0, `[]`
and false.
Unavailable numbers are `null` in JSON (`na` on
stdout). A suspect verdict warns and keeps the scan; it does not change the exit
code. An available but failed/invalid clock latch also warns and marks the timing
suspect. Hardware timing and camera timestamp semantics still need validation on
the rig; hardware-free tests cover ordering, buffer cleanup and synthetic clocks.

## FSM schedule (settle probe)

`--FSM_SCHEDULE path` (command line only; a config key is ignored) takes the frames at a list
of mirror commands, each with its own settle time, instead of a generated scan
pattern: the FSM settle probe (qwlsi-gui B199) writes such a schedule. The file is
CSV (UTF-8) with the header `vx_v,vy_v,settle_ms,label` and one row per frame, in
order: the command in volts, the settle after it in whole milliseconds (0 to 1000)
and a label without commas (may be empty). Lines starting with `#` and blank lines
are skipped, also after the header and between rows.

```text
# 2 V steps, a reference frame after a long wait
vx_v,vy_v,settle_ms,label
0.075,-0.102,1000,reference
2.075,-0.102,2,step 2 V settle 2 ms
```

The whole file is read and checked before earlier acquisition files are removed and before
the mirror moves: 1 to 4000 rows, every voltage finite and inside `VXMIN..VXMAX` and
`VYMIN..VYMAX` (1 µV of float rounding allowed; such a value is clamped onto the
limit), every settle an integer from 0 to 1000, valid limits and `NA_COND_LIM`.
Any error stops the run with exit code 1 and one stderr line naming the file's
line (`Invalid FSM schedule <path>: line 7: vy_v 9 V is outside VYMIN..VYMAX
(-2.7571..2.5481 V); nothing moved`); nothing moves and no frame is taken.

The row count replaces `NB_HOLO` (stdout says so) and `SCAN_PATTERN`, `SCAN_SEED`,
`NB_CIRCLES_ANNULAR` and `FSM_SETTLE_MS` are not used. The mirror moves to the
scan centre first, as for a scan, then frame k goes to row k's command and sleeps
row k's settle after that DAC write before its trigger. The loop is always
sequential: in overlap the trigger also waits for the previous frame's transfer,
so a short settle (the probe measures 2-20 ms) would not be the real wait. With
`FSM_OVERLAP=1` stdout says so, and the summary has `mode` sequential,
`requested_mode` overlap and the schedule as `fallback_reason`. No intensity
reference is taken (`AMPLI_REF` is ignored), so only the schedule's commands, the
scan centre and the 0 V parks move the mirror.

`fsm_frame_commands.csv` keeps its schema and pairs each frame with its command:
row k has `image_index` and `scan_command_index` k (a scan's row k has k - 1, so
readers that expect a scan refuse the table), the row's voltages and the
normalized coordinates a scan command at those voltages would have. A copy of the
schedule, byte for byte as checked, is saved as `fsm_schedule.csv` beside the
frames. `frame_timing.csv` records each frame's own settle in its `settle_ms`
column, and the settle check (unsettled frames) uses it. The summary then has
`"settle_ms": null` with `"settle_ms_min"` and `"settle_ms_max"`, the range of
the frames' settles; a scan's summary keeps `"settle_ms"` and has neither key.
`read_frame_timing_csv` gives every row its own settle when the column changes
from row to row (and -1 for the file's settle). The verdict rules are unchanged
(`rules_version` 2): with one settle the check is the same.

The GUI's acquisition panel starts such a run once (Advanced > FSM schedule) and
records `SCAN_PATTERN SCHEDULE` and the schedule's file name in the run's config;
it never processes the run as a tomography scan.

## Usage

```bash
./bin/tdm_acquisition --help  # or -h; prints all keys without reading config or using hardware
./bin/tdm_acquisition --CHEMIN_ACQUIS /path/to/folder [--KEY VALUE ...]
# or
./run.sh --CHEMIN_ACQUIS /path/to/folder [--KEY VALUE ...]
```

One acquisition uses the camera, the FSM DAC and the config named by
`~/.config/gui_tomo.conf`, and writes to the folder given with `--CHEMIN_ACQUIS`.
A one-shot launch without a non-empty `--CHEMIN_ACQUIS` (a bare `./bin/tdm_acquisition`
or `./run.sh` included) is a usage error: it exits 2 before reading any config or using
hardware. It no longer falls back to the `CHEMIN_ACQUIS` of `gui_tomo.conf`, so a bare
launch cannot clear that folder (B278). Session `RUN` lines still fall back to it.
Overrides must be known `--KEY VALUE` pairs, once per key; `--KEY=VALUE`, bare
words, unknown keys, duplicate keys and missing values are usage errors.
Values are kept verbatim, including blanks, `#`, negative numbers and empty strings;
a value starting with `--` counts as missing. `--help` or `-h` anywhere takes
precedence over all other arguments. Exit codes: 0 success/help, 1 refused/stopped,
2 usage error, 255 failure.

Before each run, cleanup deletes only regular files or symlinks named `i` followed
by at least three ASCII digits and `.jxl` or `.pgm`, `Intensite_ref.pgm`,
`fsm_frame_commands.csv`, `fsm_frame_commands.csv.tmp`, `fsm_schedule.csv`,
`fsm_schedule.csv.tmp`, `frame_timing.csv` or `frame_timing_summary.json`.
Other entries, including configs, hidden files and directories, are kept. One
stderr warning lists the kept entries in sorted order, with `/` after directories,
up to 20 names then a count of the rest. Cleanup never follows symlinks or recurses.
Archived frames named `i` plus at least three digits and `.png` refuse the
run without deleting anything; choose an empty folder. So does an entry with one of
the acquisition output names above that is not a regular file or symlink (a
directory, a FIFO), since the run would write that name. Failure to remove an
earlier acquisition file
also refuses the run before hardware use; cleanup may already have removed other
acquisition files.
JPEG XL frames are the program's own output since `FRAME_FORMAT jxl`: a re-run
replaces them as it replaces PGM frames (until then an `iNNN.jxl` refused the run
as an archive). This includes frames the qwlsi-gui app compressed to `.jxl`.

Every output is created exclusively through the run folder's open directory
handle. An output name that appears in the folder during the run fails the run
with an error naming the file; nothing is overwritten and symlinks are never
followed. The session remains usable for another `RUN`.

## Session mode

`--SESSION 1` opens one camera and one LabJack connection for multiple acquisitions.
Session launch accepts only `SESSION` (exactly `1`) and connection keys:
`CHEMIN_CONFIG`, `CAMERA_ID`, `DIM_ROI`, `OFFSET_ROI_X`, `OFFSET_ROI_Y`, `PIXEL_FORMAT`.
Run keys belong in `RUN` lines; passing one at session launch is a usage error.
A usage error at a session launch also replies `ERROR message=...` on stdout and exits 2.
Configuration files and `--KEY VALUE` overrides resolve as for the CLI. For example:

```bash
./bin/tdm_acquisition --SESSION 1 --CAMERA_ID 12345678 \
  --DIM_ROI 1024 --OFFSET_ROI_X 0 --OFFSET_ROI_Y 0 --PIXEL_FORMAT Mono8
```

`--CHEMIN_CONFIG dir` remains optional. `--CAMERA_ID` accepts a serial number or
Aravis device id; without it, exactly one discovered camera is required. Session
mode never reads stdin for a camera choice. The program configures ROI, format
and software triggering once, then sends `HELLO protocol=5 camera=... serial=...
model=... vendor=... roi=1024,0,0 format=Mono8 exposure_us=...`, or `ERROR message=...` and exits
nonzero on startup failure. `exposure_us` reads the configured camera's current
exposure in microseconds with 17 significant digits, as in the EXPOSURE reply;
if this read fails, HELLO is still sent with `exposure_us=nan`.
Startup does not clear an acquisition folder or move
the mirror. Human-readable diagnostics go to stderr; stdout contains only protocol replies.
The binary embeds `TDM_SESSION_PROTOCOL=5` for detection without launching hardware
(5 adds FERMAT bands, so the GUI requires rebuilding both programs together and refuses a protocol-4 binary,
4 since the scan is NA_COND_LIM of the limits about their middle; 3 since `FRAME_JXL_EFFORT` and the `DONE` writer
fields; 2 since `FRAME_FORMAT`; 1 before: a client that passes `FRAME_JXL_EFFORT` refuses a binary that embeds only 2,
and one that passes `FRAME_FORMAT` a binary that embeds only 1).

The shared header `include/acquisition_protocol.h` (namespace `acquisition_protocol`)
forwards to the line protocol in the full-history `third_party/irimas-core` subtree.
HELLO includes optional `core_version=1` and help prints `IRIMAS_CORE_VERSION=1`.
These are diagnostic. Protocol 5 is still required. No file format changes.

Run `make test-irimas-core` locally. Import the same reviewed core tag in all
three consumers with `git subtree pull --prefix=third_party/irimas-core "$C" core-v2`
for a future release. Run `make check-shared SHARED_REQUIRED=1 GUI_DIR=/path/to/qwlsi-gui`
to compare complete trees, headers and fixture links.

Commands and replies are newline-terminated UTF-8 byte strings. A nonempty word
without spaces, tabs, quotes or backslashes is bare; otherwise use double quotes,
escaping only `"` and `\` as `\"` and `\\`. Empty strings are `""`. CR/LF and
other control characters (except literal tabs) are forbidden inside words. CRLF
line endings are accepted; incomplete lines wait for their newline.

| Command | Reply and effect |
|---|---|
| `EXPOSURE 1234.6` | Turns exposure auto off when supported, writes microseconds, then reads back: `EXPOSURE us=1234 auto=0 error=""`. A failure still replies with read-back values and an error. An absent ExposureAuto node counts as off. |
| `RUN --CHEMIN_ACQUIS "/data/run 1" --NXMAX 128 --NB_HOLO 400` | Accepts the CLI's `--KEY value` pairs, resolving configuration anew. Replies `DONE status=0 frames=400 error=""`; frames counts saved holograms, excluding the optional intensity reference. A JPEG XL run adds the frame writer's figures (below). |
| `QUIT` | Restores camera free run, releases the camera, parks the mirror at 0 V and closes the LabJack, then replies `BYE` and exits 0. |

A JPEG XL run's `DONE` (protocol 3) adds the frame writer's figures, also after a stop
or a failed frame once the writer existed: `effort` (1 or 2), `workers` (the writer
threads), `encode_ms` (the mean encode time of one frame on its thread, one decimal),
`drain_ms` (from the last frame leaving the camera buffer to the last frame on disk,
one decimal) and `bytes` (the frame files' total size, an integer). PGM runs, and
runs that ended before the writer existed (a refused RUN, a camera that did not
start), have none of these fields.

Each RUN must resolve the session's actual DIM_ROI, OFFSET_ROI_X, OFFSET_ROI_Y and
PIXEL_FORMAT. A mismatch replies `DONE status=1 frames=0 error=...` before clearing
files or moving the mirror. Each accepted RUN removes only its earlier acquisition
outputs under the cleanup rule above, keeps and warns about other entries, and
starts fresh frame numbering, schedule, stream buffers, clock origin and timing
state, and writes the same files as a CLI acquisition. Exposure is read again per
RUN for the fixed-exposure/overlap checks. The connection remains open between RUNs;
there is no end-of-run park until session cleanup. Invalid configuration and scan
schedules are validated before clearing or moving in both modes.

Empty lines are ignored. Malformed lines and unknown commands receive `ERROR
message=...` and leave the session usable. RUN uses the same strict parser:
unknown or duplicate keys, missing values and `--SESSION` receive `ERROR` before
config resolution, cleanup or motion. A valid RUN can follow a refused line.
Commands received during RUN are queued
until its DONE. A failed acquisition returns its existing process status in DONE,
mapped to the shell's exit value (`return_value & 0xff`: -1 becomes 255, 256 becomes 0).
Failure of one RUN leaves the session available for QUIT or another RUN.

In both modes SIGINT and SIGTERM only set a stop flag. The frame loop saves the
current frame, returns its buffers, stops its stream and writes partial timing;
the reference capture checks the flag between steps. Normal cleanup restores free
run, closes the camera, parks at 0 V and releases the LabJack. A stopped run exits
with status 1, matching the former SIGINT behavior; its error is `acquisition
stopped`, or `acquisition stopped; <error>` when a frame or an output file also
failed (a queued JPEG XL frame can fail while the stopped run finishes writing). The existing 5 s buffer wait
and the current frame's exposure/settle can delay the stop.

In session mode stdin EOF, including an incomplete last line, requests the same
stop; that incomplete line is never executed. EOF while idle cleans up and exits 0
without BYE. EOF or a signal during RUN produces DONE with status 1, cleans up and
exits 1. SIGPIPE is ignored so a disconnected reply pipe cannot bypass cleanup.
Only SIGKILL bypasses cooperative cleanup.

`make test` includes the shared-header tests, cooperative-stop frame-loop tests,
a binary marker check, and session/CLI integration tests with only the Aravis Fake
interface enabled and a simulated LabJack. The integration test isolates HOME/XDG
configuration in a temporary directory and skips explicitly with status 77 only
if the Fake interface is missing. Fake lacks ExposureAuto and TimestampLatch nodes;
their absent-node behavior is tested. Actual hardware timing still needs the rig.
