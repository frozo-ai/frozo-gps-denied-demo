# GPS-Denied Navigation Demo (Frozo)

Showing that we can keep a multirotor navigating safely when GNSS goes away:
jammed, spoofed, or simply lost under a bridge or between buildings.

> **Status: day 1 of 3-4. Simulator stack is up and verified. No flight results yet.**
> The Results section below is deliberately empty rather than filled with
> placeholder numbers. It gets written from measured logs, not from estimates.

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

Not yet measured. This section will contain, for baseline and fallback:

- horizontal and vertical position error vs time, with the denial event marked
- time-to-exceed thresholds (5 m, 10 m, 25 m) after GNSS loss
- the failsafe each configuration actually triggered
- a screen capture of the two runs side by side

## Reproducibility notes

Two things that cost time and are easy to hit again:

1. **PX4's build tooling needs Python < 3.14.** This machine defaults to 3.14.7, which
   has no wheels for `empy`/`kconfiglib`/`pyros-genmsg`. `scripts/build_px4.sh`
   creates a dedicated 3.12 venv and puts it first on `PATH`.
2. **The `px4` positional argument must be the `etc` directory itself**, not its
   parent. px4 symlinks `<workdir>/etc -> <rootfs_directory>`; pass the parent and
   `rcS` looks for airframes one level too high and dies with
   `no autostart file found`.
