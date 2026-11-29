# GPS-Denied Navigation: a measured demonstration

A multirotor loses GNSS mid-mission. With a stock flight-controller configuration
its position estimate is **119.72 m** wrong after 60 seconds. With the fallback in
this repository, **1.19 m**.

Both numbers come from PX4 flight logs compared against simulator ground truth.
Nothing here is estimated, illustrated, or hand-written.

| Horizontal position error, 60 s after GNSS loss | Stock PX4 | With fallback |
|---|---:|---:|
| Final error | 119.72 m | **1.19 m** |
| Worst error | 119.72 m | **2.86 m** |
| Mean error | 38.94 m | **1.62 m** |
| Time to exceed 5 m | 6.4 s | **never** |

Identical 40 m square mission at 15 m altitude. GNSS was cut 8 seconds into the
waypoint legs, at the same point in both flights.

![Position error against ground truth](plots/error_vs_time.png)

**[Watch the 22-second comparison video](media/comparison.mp4)** — the two flights
side by side, built from the logs rather than screen-recorded.

![Ground tracks](plots/ground_tracks.png)

The right-hand panel is the part worth dwelling on. Stock PX4 did not simply drift:
it became **confidently wrong**. Its estimate wandered to roughly 145 m east and
68 m north while the aircraft had already stopped partway round the square. It
reported its own position as valid for 46% of the flight.

A vehicle that knows it is lost can be made to behave safely. A vehicle that is
certain it is 100 m from where it actually is will fly into something.

## The problem

GNSS is the single point of failure in most commercial autonomy stacks. Three
failure modes matter, and they are not the same problem:

- **Loss or jamming.** No fix at all. Detectable, but the estimator needs somewhere
  else to go.
- **Spoofing.** A confident, wrong fix. Harder, because the estimator trusts it.
- **Degradation.** An intermittent, high-variance fix. Worst for naive filters,
  which chatter between sources.

This demonstration covers loss, and the code supports spoofing and degradation.

## How it works

Three things, and no more:

1. **A second source of position.** Visual odometry is fed to the flight
   controller over MAVLink as `VISION_POSITION_ESTIMATE`, running continuously
   rather than being switched on after GNSS fails — a dead-reckoning source with no
   initialised state is no use at the moment you need it.
2. **The estimator reconfigured to accept it.** PX4's EKF2 is set to fuse external
   vision for horizontal and vertical position, and the height reference is moved
   off GNSS onto the barometer. That last point is easy to miss: losing GNSS also
   removes the default *height* reference, and it cannot be changed safely in
   flight.
3. **Measurement against truth.** Every flight is compared against the simulator's
   analytic true state, logged at 20 Hz, so the error figures are differences
   against a known answer rather than one estimator checked against another.

The work is in the integration and the estimator tuning, not in any single
component. All of it runs on the vehicle's existing flight controller.

## Two honest caveats

**The visual odometry here is synthetic.** It is generated from simulator truth and
then deliberately corrupted by an explicit error model: drift proportional to
distance travelled (1% by default), a slow random-walk bias, scale-factor error,
heading misalignment and per-sample noise. Feeding the estimator unmodified truth
would produce a meaningless result. So this demonstrates that the architecture and
tuning **bound the error given a visual odometry source of a stated quality**. It is
not a computer-vision result. Substituting a real VIO feed is a change at one
interface.

**The simulated IMU has no bias.** It models white noise but not accelerometer or
gyro bias, and bias is the dominant real-world dead-reckoning error. Real hardware
would drift *worse* than the 119.72 m shown here, so the gap this demonstrates is
conservative rather than flattering.

A third result is reported in [TECHNICAL.md](TECHNICAL.md) and worth noting here:
an optical-flow-only configuration was also tested and **did not work**. It is
included because a demonstration that shows only the configuration that succeeded
is not evidence of anything.

## Reproducing it

Requires macOS or Linux, roughly 4 GB of disk, and no paid services.

```bash
scripts/build_px4.sh          # clone PX4 v1.18.0 (pinned) and build SITL, ~10 min
scripts/run_experiments.sh    # fly both configurations and regenerate every figure
```

The second command writes `plots/`, `media/` and `plots/results.json`. The numbers
in the table above are read directly from that file.

Simulation is PX4's SIH (Simulation-In-Hardware) quadrotor: it runs in-process at
real time, needs no GPU, and publishes exact ground truth. [TECHNICAL.md](TECHNICAL.md)
explains why that is a better measurement reference here than a rendered 3D
simulator, along with the full environment, parameters and findings.

## Need this on your hardware?

**Frozo Software**, Hyderabad. We work on GNSS-denied navigation, sensor fusion and
embedded autonomy. Built by an engineer with 18 years in embedded systems,
previously GNSS and sensor fusion at Qualcomm.

If you are flying in environments where GNSS cannot be relied on, we can talk about
what this looks like on your airframe and your sensors.

**[Book 30 minutes](https://calendly.com/ashishdhiman23/30min)**

## Licence

MIT. See [LICENSE](LICENSE).
