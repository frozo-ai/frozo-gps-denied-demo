"""Run one GNSS-denial experiment end to end.

Everything happens in a single 20 Hz loop: truth intake, synthetic sensor
injection, the denial event, mission control and telemetry capture. One loop
rather than threads means there is no synchronisation question about which
truth sample produced which injected measurement.

Denial is timed from the start of the waypoint legs, not from process start, so
the event lands at the same point in the flight in every run and the two runs
stay comparable.

Usage:
    python -m frozo_gnss.run_demo --config config/fallback.yaml
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import shutil
import sys
import time
from pathlib import Path

from .config import OFFBOARD_BIND, TRUTH_BIND, load_run_config
from .inject.flow import SyntheticOpticalFlow
from .inject.gnss import GnssDenial
from .inject.vio import SyntheticVio
from .link import Link, LinkError
from .mission import MissionRunner, Phase
from .truth import TruthSource

LOOP_HZ = 20.0
MAX_RUN_S = 300.0
SETTLE_AFTER_DENIAL_S = 10.0

TELEMETRY_FIELDS = [
    "t_s", "phase", "gnss_denied",
    "truth_n", "truth_e", "truth_d",
    "est_n", "est_e", "est_d",
    "cmd_n", "cmd_e", "cmd_d",
    "vio_n", "vio_e", "vio_d",
    "err_horiz_m", "err_vert_m", "vio_path_len_m",
]


def _relative_to_px4(path: Path, px4_dir: Path) -> str:
    """Path relative to the PX4 checkout, so published metadata carries no home dir."""
    try:
        return str(path.relative_to(px4_dir))
    except ValueError:
        return path.name


def _find_latest_ulog(px4_dir: Path) -> Path | None:
    logs = sorted(
        (px4_dir / "build/px4_sitl_default/rootfs/log").rglob("*.ulg"),
        key=lambda p: p.stat().st_mtime,
    )
    return logs[-1] if logs else None


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Run one GNSS-denial experiment")
    ap.add_argument("--config", required=True, help="run config YAML (config/*.yaml)")
    ap.add_argument("--px4-dir", default=str(Path.home() / "PX4-Autopilot"))
    ap.add_argument("--out-dir", default="logs")
    ap.add_argument("--enable-flow", action="store_true",
                    help="also inject synthetic optical flow alongside visual odometry")
    ap.add_argument("--no-vio", action="store_true",
                    help="suppress visual-odometry injection; use to test optical flow alone")
    args = ap.parse_args(argv)

    cfg = load_run_config(args.config)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    print(f"=== run '{cfg.name}' (fallback={cfg.fallback_enabled}) ===")

    try:
        link = Link.connect(OFFBOARD_BIND)
    except LinkError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    print(f"connected: sys={link.target_system} comp={link.target_component}")

    # Baseline must be a clean slate: undo anything a previous run left behind.
    # SENS_EN_GPSSIM is deliberately NOT used here: the module ignores run-time
    # changes to it. The receiver is restarted directly instead.
    denial_reset = GnssDenial(link=link, mode="sensor_off", px4_dir=Path(args.px4_dir))
    denial_reset._gps_module("start")
    reset = {"SIM_GPS_USED": 10, "EKF2_GPS_CTRL": 7}
    if not cfg.fallback_enabled:
        reset.update({"EKF2_EV_CTRL": 0, "EKF2_HGT_REF": 1})
    link.apply_params(reset)
    applied = link.apply_params(dict(cfg.px4_params)) if cfg.px4_params else {}
    print(f"params reset={reset} applied={applied}")

    truth = TruthSource(TRUTH_BIND)
    first = truth.wait_for_first()
    origin = (truth._lat0, truth._lon0, truth._alt0)  # for spoofed geodetic output
    print(f"ground truth live; origin lat={origin[0]:.7f} lon={origin[1]:.7f} alt={origin[2]:.2f}")

    vio = SyntheticVio(link=link, model=cfg.vio, seed=42)
    flow = SyntheticOpticalFlow(link=link, model=cfg.vio, seed=43) if args.enable_flow else None
    denial = GnssDenial(link=link, mode=cfg.denial.mode,
                        spoof_drift_mps=cfg.denial.spoof_drift_mps,
                        px4_dir=Path(args.px4_dir))
    mission = MissionRunner(link=link, spec=cfg.mission)

    rows: list[dict] = []
    est_ned: tuple[float, float, float] | None = None
    t_start = time.time()
    t_legs_started: float | None = None
    t_denied: float | None = None
    holding_announced = False
    dt = 1.0 / LOOP_HZ
    next_tick = t_start

    try:
        while True:
            now = time.time()
            elapsed = now - t_start
            if elapsed > MAX_RUN_S:
                print("max run time reached")
                break

            # Drain the command link: PX4 clock and the EKF2 position estimate.
            for _ in range(60):
                msg = link.conn.recv_match(blocking=False)
                if msg is None:
                    break
                link.note_time(msg)
                if msg.get_type() == "LOCAL_POSITION_NED":
                    est_ned = (msg.x, msg.y, msg.z)

            truth.drain()
            t_now = truth.latest
            if t_now is None or not link.px4_time_us:
                time.sleep(0.005)
                continue

            # Fallback aiding sources run for the whole flight, as a real system
            # would: a VIO you only switch on after losing GNSS has no initialised
            # state to offer.
            vio_pos = None
            if cfg.fallback_enabled:
                if not args.no_vio:
                    vio_pos = vio.send(t_now, now)
                if flow is not None:
                    flow.send(t_now, now)

            # Mark when the waypoint legs begin; denial is timed from there.
            if mission.phase == Phase.WAYPOINTS and t_legs_started is None:
                t_legs_started = now
                print(f"[{elapsed:6.1f}s] waypoint legs started; denial in "
                      f"{cfg.denial.trigger_after_s:.0f}s")

            if (
                t_legs_started is not None
                and not denial.active
                and t_denied is None
                and now - t_legs_started >= cfg.denial.trigger_after_s
            ):
                detail = denial.activate(now, origin)
                t_denied = now
                print(f"[{elapsed:6.1f}s] *** GNSS DENIED: {cfg.denial.mode} -> {detail}")

            denial.tick(now, t_now)
            mission.tick(now, est_ned)

            err_h = err_v = float("nan")
            if est_ned is not None:
                err_h = math.sqrt((est_ned[0] - t_now.north_m) ** 2 + (est_ned[1] - t_now.east_m) ** 2)
                err_v = abs(est_ned[2] - t_now.down_m)

            cmd = mission.target
            rows.append({
                "t_s": round(elapsed, 3),
                "phase": mission.phase.value,
                "gnss_denied": int(denial.active),
                "truth_n": t_now.north_m, "truth_e": t_now.east_m, "truth_d": t_now.down_m,
                "est_n": None if est_ned is None else est_ned[0],
                "est_e": None if est_ned is None else est_ned[1],
                "est_d": None if est_ned is None else est_ned[2],
                "cmd_n": cmd[0], "cmd_e": cmd[1], "cmd_d": cmd[2],
                "vio_n": None if vio_pos is None else float(vio_pos[0]),
                "vio_e": None if vio_pos is None else float(vio_pos[1]),
                "vio_d": None if vio_pos is None else float(vio_pos[2]),
                "err_horiz_m": err_h, "err_vert_m": err_v,
                "vio_path_len_m": vio.path_length_m,
            })

            # End condition. Once GNSS has been denied the run continues for the
            # whole denial window even if the waypoint legs finish first: the
            # interesting behaviour is what the estimate does while denied, and
            # MissionRunner holds station at home altitude once DONE, which is
            # exactly the "can it hold position without GNSS" question.
            if t_denied is not None:
                if now - t_denied > cfg.denial.duration_s:
                    print(f"[{elapsed:6.1f}s] denial window complete "
                          f"({cfg.denial.duration_s:.0f}s observed while denied)")
                    break
                if mission.phase == Phase.DONE and not holding_announced:
                    print(f"[{elapsed:6.1f}s] legs complete; holding position while denied")
                    holding_announced = True
            elif mission.phase == Phase.DONE:
                print(f"[{elapsed:6.1f}s] WARNING: mission finished before GNSS was ever "
                      f"denied - lower denial.trigger_after_s in the config")
                break

            next_tick += dt
            sleep_for = next_tick - time.time()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.time()

    except KeyboardInterrupt:
        print("interrupted")
    finally:
        # Hand control back to PX4 so the airframe is not left in offboard with no
        # setpoint stream, and put GNSS back for the next run.
        try:
            mission.request_rtl(time.time())
            time.sleep(1.0)
        except Exception as exc:
            print(f"warning: could not command RTL: {exc}", file=sys.stderr)
        try:
            if denial.active:
                denial.restore()
        except Exception as exc:
            print(f"warning: could not restore GNSS params: {exc}", file=sys.stderr)

    csv_path = out_dir / f"{cfg.name}_telemetry.csv"
    with csv_path.open("w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=TELEMETRY_FIELDS)
        writer.writeheader()
        writer.writerows(rows)

    # Copy the flight log into the repo immediately. PX4's logger runs a
    # disk-pressure cleanup on every boot and will delete the previous run's .ulg
    # when the next run starts: with 8 GB free against its 24 GB threshold, the
    # baseline log vanished the moment the fallback run booted. Analysis reads the
    # copy, so a run's data survives the next run.
    ulog_src = _find_latest_ulog(Path(args.px4_dir))
    ulog = None
    if ulog_src is not None and ulog_src.exists():
        ulog = out_dir / f"{cfg.name}.ulg"
        shutil.copy2(ulog_src, ulog)
        print(f"copied flight log: {ulog_src.name} -> {ulog}")
    else:
        print("WARNING: no .ulg found; analysis will have no ground truth",
              file=sys.stderr)

    meta = {
        "run": cfg.name,
        "fallback_enabled": cfg.fallback_enabled,
        "flow_injected": bool(flow),
        "vio_injected": not args.no_vio and cfg.fallback_enabled,
        "denial_mode": cfg.denial.mode,
        "denial_trigger_after_legs_s": cfg.denial.trigger_after_s,
        "t_denied_s": None if t_denied is None else round(t_denied - t_start, 3),
        "samples": len(rows),
        "px4_params_applied": applied,
        "vio_model": cfg.vio.__dict__,
        "mission_events": [[round(t - t_start, 2), e] for t, e in mission.events],
        "ulog": None if ulog is None else str(ulog),
        # Relative to PX4_DIR: an absolute path would bake the developer's home
        # directory into a published artifact.
        "ulog_source": None if ulog_src is None else _relative_to_px4(ulog_src, Path(args.px4_dir)),
    }
    meta_path = out_dir / f"{cfg.name}_meta.json"
    meta_path.write_text(json.dumps(meta, indent=2, default=str))

    print(f"\nwrote {csv_path} ({len(rows)} samples)")
    print(f"wrote {meta_path}")
    print(f"ulog: {ulog}")
    link.close()
    truth.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
