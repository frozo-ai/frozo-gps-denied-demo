# Technical notes

Engineer-facing detail behind [README.md](README.md): what was built, what was
measured, what was verified rather than assumed, and what went wrong on the way.

## Why SIH and not Gazebo

Deliberate, and usually the first question.

- The Homebrew Gazebo formulae (`osrf/simulation`) ship bottles only for
  `arm64_tahoe` (macOS 26) and `arm64_sequoia` (macOS 15). On macOS 27, Gazebo and
  its 17 dependencies build from source.
- PX4's own documentation flags Gazebo on macOS Apple Silicon as unstable and
  points at SIH as the natively working option.
- The official `px4io/px4-dev-simulation-*` images are amd64 only, so Docker means
  running Gazebo physics and rendering under x86 emulation on an arm64 host.

SIH runs in-process, natively, at 1.0x real time, and publishes exact ground truth.
For a demonstration whose subject is *estimator behaviour*, that is not a
compromise: ground truth from an analytic model is a better measurement reference
than a rendered camera feed. The cost is that there is no 3D video of an aircraft,
which is why the comparison video is generated from the logs instead.

## Verified environment

Established by direct inspection, not assumed.

| Item | Value |
|---|---|
| Host | Apple M4 class, 10 cores, 16 GB, macOS 27.0.1 arm64 |
| PX4 | v1.18.0, pinned, built from source |
| Simulator | SIH quadrotor (airframe `10040_sihsim_quadx`), 250 Hz, 1.0x real time |
| Ground truth, logged | `vehicle_local_position_groundtruth`, 20 Hz (`logged_topics.cpp:249`) |
| Ground truth, live | `HIL_STATE_QUATERNION` at 25 Hz on UDP 19410 (`px4-rc.mavlink`) |
| Offboard control | UDP 14540 (PX4 binds 14580, transmits to 14540) |

Ground truth for the synthetic odometry is taken from UDP 19410, never from the
command link. Everything on the command link is EKF2 output, and deriving the
odometry from the estimate would close a feedback loop and invalidate the result.

## GNSS-denial levers (confirmed present in v1.18.0)

| Parameter / action | Use |
|---|---|
| `px4-sensor_gps_sim stop` | Stops the simulated receiver. The lever that works at run time. |
| `SIM_GPS_USED` | Satellite count; `0` is a degraded fix |
| `EKF2_GPS_CTRL` | Bitmask, default `7` (lat/lon + alt + 3D velocity); `0` disables GNSS fusion |
| `EKF2_GPS_MODE` | `0` automatic, `1` dead-reckoning on fusion timeout |
| `HIL_GPS` injection | Spoofing: writes straight into `sensor_gps` with full control of position, `fix_type` and `eph/epv`. PX4 hardcodes `spoofing_state = 0`, so the stack cannot tell. |

## Fallback levers

| Parameter | Default | Demo value | Note |
|---|---|---|---|
| `EKF2_EV_CTRL` | `0` | `3` | Bitmask: bit0 horizontal position, bit1 vertical position |
| `EKF2_HGT_REF` | `1` (GPS) | `0` (baro) | Losing GNSS also removes the default height reference |
| `EKF2_OF_CTRL` | `1` | `1` | Optical flow fusion; already on by default |

`reboot_required` on `EKF2_HGT_REF` is advisory. Setting it over MAVLink on the
ground takes effect immediately, confirmed by watching `estimator_aid_src_ev_pos`
begin reporting `fused: True`.

## Results

Denial detected independently in each log as the start of the GPS outage, giving
20.97 s for both main runs: a like-for-like comparison.

| While denied (60 s) | baseline | fallback | fallback_flow |
|---|---:|---:|---:|
| mean horizontal error | 38.94 m | 1.62 m | 36.32 m |
| p95 | 108.73 m | 2.73 m | 95.24 m |
| peak | 119.72 m | 2.86 m | 105.34 m |
| final | 119.72 m | 1.19 m | 105.34 m |

| Error exceeded | baseline | fallback |
|---|---|---|
| 5 m | 6.4 s after denial | never |
| 10 m | 9.0 s after denial | never |
| 25 m | 14.7 s after denial | never |

Vertical error stayed small throughout (baseline 0.75 m mean / 1.68 m peak,
fallback 0.36 m / 1.01 m). The barometer holds altitude without GNSS; horizontal
position is what breaks.

EKF2 reported local position valid for **46%** of the baseline flight (2907 of 6377
samples) against **96%** for the fallback (8570 of 8929). The baseline log ends at
51.0 s against 71.4 s: it stopped flying the mission.

### Evidence the fallback was genuinely active

Not inferred from the error difference:

- `vehicle_visual_odometry` appears in the fallback log (1578 samples over 65.1 s)
  and is **absent** from the baseline log.
- Live during a run, `estimator_aid_src_ev_pos` reported `fused: True`,
  `innovation_rejected: False`, innovations of a few centimetres, and `test_ratio`
  around 0.0002 against a rejection gate of 1.0.
- `estimator_aid_src_ev_pos` is **not** in PX4's default SITL logging profile
  (`logged_topics.cpp` logs `vehicle_visual_odometry` only), so its absence from a
  `.ulg` says nothing either way.

## Negative result: optical flow alone did not work

`config/fallback_flow.yaml` injects synthetic optical flow with external vision
disabled, testing the flow path on its own. Final error 105.34 m, against 119.72 m
for no fallback at all: effectively no benefit.

What is established:

- The injection reached PX4: `sensor_optical_flow` appears in the log carrying this
  project's `quality = 180` and its range values (0.6 to 16.0 m).
- The small logged sample count (40 over 37.4 s) is a **logging rate limit**, not
  data loss. The default profile caps that topic at one sample per 1000 ms
  (`logged_topics.cpp:226`). The 20 Hz stream was being delivered.
- `vehicle_optical_flow` received a single sample across the flight, suggesting the
  data was not reaching a fusable form.

Root cause was not isolated. The sign convention was derived from PX4 source rather
than guessed (see below), and a wrong sign would be expected to make the vehicle
diverge faster than baseline rather than track it, so the likelier explanation is
that flow was gated out. PX4's flow fusion depends on a terrain estimate and
targets low-altitude flight; this mission cruises at 15 m.

**Treat optical flow in this repository as unvalidated.**

### The optical flow sign convention

Derived from PX4 v1.18.0 source, because getting it wrong makes the vehicle fly
away rather than hold position:

```
EKF2.cpp:2561                 flow_rate = -pixel_flow / dt      (note the negation)
optical_flow_control.cpp:125  flow_vel_body(0) = -flow_compensated(1) * range
optical_flow_control.cpp:126  flow_vel_body(1) =  flow_compensated(0) * range
```

Sending zero integrated gyro makes `flow_compensated == flow_rate`, modelling a
sensor that de-rotates its own output (PMW3901-class modules with an onboard gyro
do this). Solving backwards:

```
integrated_x = -(v_body_y / range) * dt
integrated_y =  (v_body_x / range) * dt
```

Substituting forward through PX4 recovers `flow_vel_body == (v_body_x, v_body_y)`.

## The error model

`frozo_gnss/config.py:VioErrorModel`, applied to every synthetic odometry sample:

| Term | Default | Rationale |
|---|---|---|
| `drift_per_metre` | 0.01 | 1% of path length, typical for downward optical-flow VIO |
| `random_walk_sigma` | 0.02 m/√s | slow bias wander |
| `white_noise_sigma` | 0.03 m | per-sample measurement noise |
| `scale_error` | 0.01 | velocity scale-factor error |
| `yaw_error_deg` | 0.5 | constant heading misalignment |

Advertised covariance grows with path length so EKF2 weights the source honestly
rather than over-trusting it. The error realisation is seeded, so a run is
reproducible.

## Traps, each of which cost real time

1. **`SENS_EN_GPSSIM=0` does not deny GNSS at run time.** The MAVLink write is
   accepted and reads back `0`, but `sensor_gps_sim` only consults the parameter at
   start-up and keeps publishing. An entire run looked correct and meant nothing:
   the log showed `vehicle_gps_position` and `estimator_aid_src_gnss_pos` still
   flowing for the full 70 s of a flight in which GNSS was supposedly cut at 19 s.
   Measured with `px4-listener vehicle_gps_position`:

   | GPS module | newest sample age |
   |---|---|
   | running | 0.09 s |
   | 4 s after `stop` | 3.48 s (frozen) |
   | after `start` | 0.04 s |

   The lesson generalises: confirm a failure injection actually happened by
   inspecting the log, never by trusting that the write succeeded.

2. **PX4 encodes integer parameters bytewise over MAVLink.** `EKF2_HGT_REF`,
   `EKF2_EV_CTRL`, `EKF2_GPS_CTRL` and `SENS_EN_GPSSIM` are INT32. The raw bit
   pattern travels inside `PARAM_VALUE.param_value`, declared float, so reading
   `EKF2_HGT_REF=1` naively returns `1.4e-45`, and writing `3.0` as
   `MAV_PARAM_TYPE_REAL32` into an INT32 parameter silently does nothing.
   `frozo_gnss/link.py` looks up each parameter's declared type, encodes to match,
   and reads every write back.

3. **Parameters persist across restarts, and that poisons later runs.** PX4
   autosaves to `rootfs/parameters.bson` a few seconds after a change, and the
   airframe file uses `param set-default`, which does not override a saved value.
   One early run left `SENS_EN_GPSSIM=0` saved; every later boot then started with
   no simulated GPS, so there was no fix, no home position, and the vehicle never
   reached `Ready for takeoff`, with nothing in the boot log naming the cause.
   `px4-param show` marks a saved value with `+`. `scripts/px4_sitl.sh` now clears
   the parameter file on each launch (`PX4_KEEP_PARAMS=1` to keep it).

4. **PX4 deletes old flight logs on boot when disk is tight.** Its logger reported
   `Log cleanup: 8151 MiB free, threshold 24399 MiB` and removed the previous run's
   `.ulg` as the next run started. `run_demo` now copies each log into `logs/`
   immediately.

5. **PX4's build tooling needs Python < 3.14.** No wheels for
   `empy`/`kconfiglib`/`pyros-genmsg` yet. `scripts/build_px4.sh` creates a
   dedicated 3.12 virtualenv and puts it first on `PATH`.

6. **The `px4` positional argument must be the `etc` directory itself**, not its
   parent. px4 symlinks `<workdir>/etc -> <rootfs_directory>`; pass the parent and
   `rcS` looks for airframes one level too high and dies with
   `no autostart file found`.

## Layout

```
frozo_gnss/
  config.py            frozen dataclasses + YAML loader, validated at construction
  link.py              MAVLink, with parameter writes read back and verified
  truth.py             ground truth from HIL_STATE_QUATERNION, converted to local NED
  mission.py           offboard waypoint state machine
  run_demo.py          one experiment end to end, single 20 Hz loop
  inject/
    gnss.py            denial: receiver stop, degraded fix, HIL_GPS spoofing
    vio.py             synthetic visual odometry plus the error model
    flow.py            synthetic optical flow (unvalidated, see above)
  analysis/
    ulog_error.py      estimate vs ground truth from the .ulg
    plots.py           comparison figures
    report.py          figures plus results.json
    animate.py         mp4 built from the logs
scripts/
  build_px4.sh         clone (pinned) and build PX4 SITL, idempotent
  px4_sitl.sh          launch the SIH quadrotor headless, wait for readiness
  run_experiments.sh   run every configuration, then the analysis
config/                baseline, fallback and flow-only run definitions
```

PX4 lives outside this repository (default `~/PX4-Autopilot`, override with
`PX4_DIR`), so a 1 GB upstream checkout is not vendored in.

Offboard mode is used rather than an uploaded AUTO mission deliberately: offboard
position control consumes EKF2's local position estimate directly, so when the
estimate degrades the control response degrades with it, which is the operational
consequence the demonstration is meant to expose.
