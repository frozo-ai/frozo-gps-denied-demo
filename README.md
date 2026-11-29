# GPS-Denied Navigation Demo (Frozo)

Showing that we can keep a multirotor navigating safely when GNSS goes away:
jammed, spoofed, or simply lost under a bridge or between buildings.

> **Status: flying, measured, and reproducible.** Every number below comes from a
> PX4 flight log (`logs/*.ulg`) compared against simulator ground truth. Nothing is
> estimated or hand-written. Re-run everything with `scripts/run_experiments.sh`.

---

## Problem

GNSS is the single point of failure in most commercial autonomy stacks. Lose it and
the position estimate degrades to inertial dead reckoning, where error grows roughly
with the square of elapsed time. In practice the vehicle drifts, the operator loses
confidence, and the flight controller eventually triggers a failsafe that may itself
be unsafe (a GNSS-guided Return-to-Launch is useless without GNSS).

Three failure modes matter, and they are not the same problem:

| Mode | What the receiver reports | Why it is hard |
|---|---|---|
| **Loss / jamming** | No fix, or zero satellites | Detectable, but the estimator must have somewhere else to go |
| **Spoofing** | A confident, wrong fix | *Harder.* The estimator trusts it and flies to the wrong place |
| **Degradation** | Intermittent, high-variance fix | Worst for naive filters, which chatter between sources |

This demo covers loss and spoofing, and measures what the fallback actually buys.

## Approach

PX4 SITL with the **SIH** (Simulation-In-Hardware) quadrotor, flying a fixed
waypoint mission. Mid-flight GNSS is removed. Two runs, identical mission:

- **Baseline** — stock estimator configuration. GNSS disappears, EKF2 is left with
  IMU, barometer and magnetometer. Measures the drift and the failsafe behaviour.
- **Fallback** — EKF2 reconfigured to accept an alternative aiding source
  (optical flow + visual odometry, with a barometric height reference), fed by a
  synthetic VIO running off non-circular ground truth.

Position error is measured against exact ground truth and plotted over time for both.

### Why SIH instead of Gazebo

Deliberate, and worth stating because it is the first question an engineer will ask.

- The Homebrew Gazebo formulae (`osrf/simulation`) ship bottles only for
  `arm64_tahoe` (macOS 26) and `arm64_sequoia` (macOS 15). On macOS 27 Gazebo and
  its 17 dependencies build from source.
- PX4's own documentation flags Gazebo on macOS Apple Silicon as unstable and
  points at SIH as the natively-working option.
- The official `px4io/px4-dev-simulation-*` images are amd64-only, so Docker means
  running Gazebo's physics and rendering under x86 emulation on an arm64 host.

SIH instead runs **in-process, natively, at 1.0x real time**, and publishes exact
ground truth. For a demo whose subject is *estimator behaviour*, SIH is not a
compromise: ground truth from an analytic model is a better measurement reference
than a rendered camera feed. The cost is that there is no 3D video of a drone.

### Honesty about the vision source

The optical-flow / VIO signal is **synthetic**, derived from simulator ground truth
and then deliberately corrupted by an error model (`frozo_gnss/config.py:VioErrorModel`):

- drift proportional to distance travelled (default 1%, typical for downward flow)
- a slow random-walk bias
- per-sample white noise
- a velocity scale-factor error and a constant yaw misalignment

Injecting ground truth unmodified would produce a meaningless demo: perfect position
from nowhere. What this demo claims is that **the fallback architecture and EKF2
configuration bound the error given a VIO of stated quality**. It does not claim a
novel computer-vision algorithm. Swapping the synthetic source for a real VIO
(or a camera in Gazebo) is a drop-in change at the injection boundary.

## Verified environment

Established by direct inspection on the target machine, not assumed:

| Item | Value |
|---|---|
| Host | Mac16,10 (M4-class), 10 cores, 16 GB, macOS 27.0.1 arm64 |
| PX4 | v1.18.0, pinned, built from source |
| Simulator | SIH quadrotor (airframe `10040_sihsim_quadx`), 250 Hz, 1.0x real time |
| Ground truth | `vehicle_local_position_groundtruth`, logged at 20 Hz (`logged_topics.cpp:249`) |
| Ground truth (live) | `HIL_STATE_QUATERNION` @ 25 Hz on UDP 19410 (`px4-rc.mavlink`) |
| Offboard control | UDP 14540 (PX4 binds 14580, sends to 14540) |

### GNSS-denial levers (confirmed present in v1.18.0)

| Parameter | Use |
|---|---|
| `SENS_EN_GPSSIM` | `1`→`0` stops the simulated receiver entirely (loss / jamming) |
| `SIM_GPS_USED` | Satellite count; `0` is a degraded fix |
| `EKF2_GPS_CTRL` | Bitmask, default `7` (lat/lon + alt + 3D velocity); `0` stops GNSS fusion |
| `EKF2_GPS_MODE` | `0` automatic, `1` dead-reckoning on fusion timeout |

### Fallback levers

| Parameter | Default | Demo value | Note |
|---|---|---|---|
| `EKF2_OF_CTRL` | `1` | `1` | Optical flow fusion already on; needs flow + range data |
| `EKF2_EV_CTRL` | `0` | `3` | Bitmask: bit0 horizontal position, bit1 vertical position |
| `EKF2_HGT_REF` | `1` (GPS) | `0` (baro) | **`reboot_required`** — must be set before flight, not mid-air |

That last row is the non-obvious one: losing GNSS also removes the default *height*
reference, so a fallback that only addresses horizontal position is incomplete.

## Layout

```
frozo_gnss/
  config.py            frozen dataclasses + YAML loader, validated at construction
  inject/              GNSS denial, synthetic VIO, optical flow + range injection
  analysis/            .ulg parsing, error-vs-time extraction, plots
scripts/
  build_px4.sh         clone (pinned) + build PX4 SITL, idempotent
  px4_sitl.sh          launch SIH quadrotor headless, waits for readiness
config/                baseline vs fallback run definitions
logs/ plots/ media/    run artifacts (gitignored)
```

PX4 itself lives **outside** this repo (default `~/PX4-Autopilot`, override with
`PX4_DIR`) so a ~1 GB upstream checkout is not vendored into it.

## Running it

```bash
scripts/build_px4.sh      # once, ~10 min
scripts/px4_sitl.sh       # start the simulator
```

## Results

Two runs, identical 40 m square mission at 15 m, GNSS cut 8 s into the waypoint
legs. Both runs lost GNSS at **20.97 s** on the log clock, detected independently
in each log as the start of the GPS outage, so the comparison is like for like.

### Horizontal estimation error while GNSS was denied

| | baseline | fallback | ratio |
|---|---:|---:|---:|
| mean | 38.94 m | **1.62 m** | 24x |
| 95th percentile | 108.73 m | **2.73 m** | 40x |
| peak | 119.72 m | **2.86 m** | 42x |
| final | 119.72 m | **1.19 m** | 100x |

Vertical error stayed small in both (baseline 0.75 m mean / 1.68 m peak, fallback
0.36 m / 1.01 m): the barometer holds altitude even with no GNSS. **Horizontal
position is the thing that breaks.**

### How fast the baseline came apart

| error exceeded | baseline | fallback |
|---|---|---|
| 5 m | 6.4 s after denial | never |
| 10 m | 9.0 s after denial | never |
| 25 m | 14.7 s after denial | never |

Six seconds from a clean GNSS loss to a 5 m position error is the number worth
sitting with. The fallback never crossed 5 m in 60 s of denial.

### What happened to the aircraft

The baseline did not merely drift, it became **confidently wrong**. Its EKF2
estimate wandered to roughly (145 E, 68 N) while the aircraft itself had stopped
partway round the square. EKF2 reported its local position valid for only
**46%** of the baseline flight (2907 of 6377 samples) against **96%** for the
fallback (8570 of 8929), and the baseline log ends at 51.0 s against 71.4 s:
it stopped flying the mission.

That failure mode is the operationally dangerous one. A vehicle that knows it is
lost can be made to behave safely. A vehicle that is certain it is 100 m away from
where it actually is will fly into something.

### Evidence that the fallback was genuinely active

Not inferred from the error difference:

- `vehicle_visual_odometry` appears in the fallback log (1578 samples over 65.1 s)
  and is **absent** from the baseline log, so the injected odometry demonstrably
  reached PX4 in one run and not the other.
- Live during a run, `estimator_aid_src_ev_pos` reported `fused: True`,
  `innovation_rejected: False`, innovations of a few centimetres and
  `test_ratio` around 0.0002 against a rejection gate of 1.0.
- Note that `estimator_aid_src_ev_pos` is **not** in PX4's default SITL logging
  profile (`logged_topics.cpp` logs `vehicle_visual_odometry` only), so its absence
  from a `.ulg` says nothing either way. That cost some confusion here.

### Figures

| | |
|---|---|
| `plots/error_vs_time.png` | horizontal (log scale) and vertical error, denial marked |
| `plots/ground_tracks.png` | truth vs estimate per run, shared scale |
| `plots/results.json` | the numbers above, machine-readable |
| `media/comparison.mp4` | 22 s animated side-by-side, built from the logs |

The headline figures compare baseline against the vision fallback;
`plots/results.json` carries every run including `fallback_flow`. Regenerate with
`python -m frozo_gnss.analysis.report --plot-runs baseline fallback`.

The video is generated from the flight logs rather than screen-recorded, because
headless SITL has no window worth filming:

```bash
python -m frozo_gnss.analysis.make_video --out media/comparison.mp4
```

### Optical flow alone did not work (negative result)

A third run, `fallback_flow`, injected synthetic optical flow with external vision
switched off, to test the flow path on its own. It did not hold position:

| | baseline | fallback (vision) | fallback_flow |
|---|---:|---:|---:|
| final horizontal error | 119.72 m | **1.19 m** | 105.34 m |
| peak | 119.72 m | **2.86 m** | 105.34 m |

Flow alone performed essentially like no fallback at all. What is established
about it:

- The injection did reach PX4: `sensor_optical_flow` appears in the log carrying
  this project's `quality = 180` and its range values (0.6 to 16.0 m).
- The small logged sample count (40 over 37.4 s) is a **logging rate limit**, not
  data loss: PX4's default profile caps that topic at one sample per 1000 ms
  (`logged_topics.cpp:226`). The 20 Hz stream was being delivered.
- `vehicle_optical_flow` received only a single sample across the flight, which
  suggests the data was not making it through PX4's flow processing into a
  fusable form.

The root cause was not isolated in the time available. The sign convention was
derived from PX4 source rather than guessed (`frozo_gnss/inject/flow.py` documents
the derivation, including the negation at `EKF2.cpp:2561`), and a wrong sign would
be expected to make the vehicle diverge faster than baseline rather than track it,
so the more likely explanation is that flow was gated out, not fused incorrectly.
PX4's flow fusion depends on a terrain/height-above-ground estimate and is
generally intended for low-altitude flight; this mission cruises at 15 m.

**Treat optical flow in this repo as unvalidated.** The visual-odometry path is the
one backed by measurements. Reporting it this way rather than quietly dropping the
run is the point: a demo that only shows the configuration that worked is not
evidence of anything.

### What this does and does not establish

It establishes that the estimator architecture and EKF2 configuration bound
horizontal error to a couple of metres through a 60 s GNSS outage, given a visual
odometry source of the stated quality, and that the stock configuration does not.

It does not establish a computer-vision result. The odometry is synthetic and
corrupted by the error model described above; swapping in a real VIO feed is a
change at one MAVLink boundary. Two further caveats worth stating to anyone
technical: SIH's IMU model adds white noise but **no accelerometer or gyro bias**,
and bias is the dominant real-world dead-reckoning error, so the baseline drift
here is if anything optimistic. And the error model's parameters are assumptions,
not measurements from a specific camera.

## Reproducibility notes

Four traps, each of which cost real time here:

1. **`SENS_EN_GPSSIM=0` does not deny GNSS at run time.** The MAVLink write is
   accepted and reads back as `0`, but `sensor_gps_sim` only consults the parameter
   at start-up and keeps publishing. A whole run looked fine and meant nothing:
   the log showed `vehicle_gps_position` and `estimator_aid_src_gnss_pos` still
   flowing for the full 70 s of a flight in which GNSS was supposedly cut at 19 s.
   The lever that works is stopping the module: `px4-sensor_gps_sim stop`.
   Measured, with `px4-listener vehicle_gps_position`:

   | GPS module | newest sample age |
   |---|---|
   | running | 0.09 s |
   | 4 s after `stop` | 3.48 s (frozen) |
   | after `start` | 0.04 s |

   The lesson generalises: confirm a failure injection actually happened by
   inspecting the log, never by trusting that the write succeeded.

2. **PX4 encodes integer parameters bytewise over MAVLink.** `EKF2_HGT_REF`,
   `EKF2_EV_CTRL`, `EKF2_GPS_CTRL` and `SENS_EN_GPSSIM` are INT32. Their raw bit
   pattern travels inside `PARAM_VALUE.param_value`, which is declared float, so
   reading `EKF2_HGT_REF=1` naively returns `1.4e-45` and writing `3.0` as
   `MAV_PARAM_TYPE_REAL32` into an INT32 parameter silently does nothing.
   `frozo_gnss/link.py` looks up each parameter's declared type, encodes to match,
   and reads every write back before continuing.

3. **PX4's build tooling needs Python < 3.14.** This machine defaults to 3.14.7,
   which has no wheels for `empy`/`kconfiglib`/`pyros-genmsg`. `scripts/build_px4.sh`
   creates a dedicated 3.12 venv and puts it first on `PATH`.

4. **The `px4` positional argument must be the `etc` directory itself**, not its
   parent. px4 symlinks `<workdir>/etc -> <rootfs_directory>`; pass the parent and
   `rcS` looks for airframes one level too high and dies with
   `no autostart file found`.

5. **Parameters persist across restarts, and that poisons later runs.** PX4
   autosaves changes to `rootfs/parameters.bson` a few seconds after they are made,
   and the airframe file uses `param set-default`, which does *not* override a saved
   value. One early run left `SENS_EN_GPSSIM=0` saved; every subsequent boot then
   started with no simulated GPS, so there was no fix, no home position, and the
   vehicle never reached `Ready for takeoff` - with nothing in the boot log naming
   the cause. `px4-param show SENS_EN_GPSSIM` marks a saved value with `+`.
   `scripts/px4_sitl.sh` now deletes the parameter file on every launch (override
   with `PX4_KEEP_PARAMS=1`) so runs are independent.

6. **PX4 deletes old flight logs on boot when disk is tight.** Its logger reported
   `Log cleanup: 8151 MiB free, threshold 24399 MiB` and removed the previous run's
   `.ulg` the moment the next run started, so the baseline log was gone before it
   could be analysed. `run_demo` now copies each `.ulg` into `logs/<run>.ulg` as
   soon as the flight ends, and the analysis reads that copy.

Also worth knowing: `reboot_required` on `EKF2_HGT_REF` is advisory. Setting it over
MAVLink on the ground takes effect immediately, confirmed by watching
`estimator_aid_src_ev_pos` start reporting `fused: True`.
