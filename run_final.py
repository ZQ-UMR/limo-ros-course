# -*- coding: utf-8 -*-
import argparse, csv, json, math, os, signal, time, hashlib
from pathlib import Path
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from limo_base.msg import LimoStatus
from rolling_core import Controller
from differential_core import wrap
from motion_estimate import MotionEstimate

ROOT = Path(__file__).resolve().parent


def yaw(q):
    values = [q.x, q.y, q.z, q.w]
    if (
        not all(map(math.isfinite, values))
        or abs(sum(v * v for v in values) - 1) > 0.05
    ):
        raise RuntimeError("invalid IMU quaternion")
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def heartbeat_action(age):
    if age > 8:
        raise RuntimeError("web heartbeat lost (>8s)")
    return "pause" if age > 2 else "run"


def check_stop_request(root):
    if (root / "STOP_REQUEST").exists():
        raise RuntimeError("manual stop requested")


def prepare_stop_latch(root, web_mode):
    if web_mode:
        check_stop_request(root)
    elif (root / "STOP_REQUEST").exists():
        (root / "STOP_REQUEST").unlink()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--route-json", required=True)
    p.add_argument("--segments", type=int, default=3)
    p.add_argument("--full", action="store_true")
    p.add_argument("--speed", type=float, default=0.05)
    p.add_argument("--start", action="store_true")
    p.add_argument("--execution-json")
    p.add_argument("--heartbeat-file")
    p.add_argument("--startup-probe", action="store_true")
    args = p.parse_args()
    config_path = Path(args.route_json).resolve()
    if ROOT not in config_path.parents:
        raise RuntimeError("route file outside final-course directory")
    config = json.loads(config_path.read_text())
    route_hash = hashlib.sha256(config_path.read_bytes()).hexdigest()
    if not 0.02 <= args.speed <= 1.0:
        p.error("speed must be 0.02 to 1.00 m/s")
    if args.execution_json:
        execution_path = Path(args.execution_json).resolve()
        if ROOT not in execution_path.parents:
            raise RuntimeError("execution file outside lab directory")
        config["lab4_execution"] = json.loads(execution_path.read_text())
    count = len(config["segments"]) if args.full else args.segments
    ctl = Controller(config, count, args.speed)
    speed_bound = max(ctl.speeds[:count])
    rospy.init_node("final_course_motion_fast", anonymous=True, disable_signals=True)
    telemetry = rospy.Publisher("/final_fast/telemetry", String, queue_size=2)

    def interrupted(*unused):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt()

    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)
    data = {}

    def store(m, k):
        data[k] = (time.monotonic(), m)

    subs = [
        rospy.Subscriber("/odom", Odometry, store, "odom", queue_size=1),
        rospy.Subscriber("/imu", Imu, store, "imu", queue_size=1),
        rospy.Subscriber("/limo_status", LimoStatus, store, "status", queue_size=1),
    ]

    def check():
        for key, ttl in [("odom", 0.35), ("imu", 0.35), ("status", 1.2)]:
            if key not in data or time.monotonic() - data[key][0] > ttl:
                raise RuntimeError("stale " + key)
        s = data["status"][1]
        o = data["odom"][1]
        v = o.twist.twist
        if s.motion_mode != 0 or s.control_mode != 1 or s.error_code or s.vehicle_state:
            raise RuntimeError(
                "requires healthy native differential mode0 and command control"
            )
        if rospy.get_param("/limo_base_node/use_mcnamu", False):
            raise RuntimeError("forced mecanum override: restore native mode first")
        if (
            not all(map(math.isfinite, [v.linear.x, v.linear.y, v.angular.z]))
            or math.hypot(v.linear.x, v.linear.y)
            > min(1.10, max(0.18, speed_bound + 0.08))
            or abs(v.angular.z) > 2.2
        ):
            raise RuntimeError("measured velocity abnormal")
        yaw(data["imu"][1].orientation)
        return o

    def competitors():
        return [
            n
            for topic, nodes in rospy.get_master().getSystemState()[2][0]
            if topic == "/cmd_vel"
            for n in nodes
            if n != rospy.get_name()
        ]

    time.sleep(2)
    if args.startup_probe:
        for key in ["odom", "imu", "status"]:
            if key not in data:
                raise RuntimeError("probe missing " + key)
        print(
            "STARTUP PROBE PASS: ROS imports and sensor subscriptions; NO cmd_vel publisher created.",
            flush=True,
        )
        rospy.signal_shutdown("probe complete")
        return
    check()
    if competitors():
        raise RuntimeError("other velocity publishers: " + str(competitors()))
    print(
        "READY: %d/%d legs, speed %.2f, rolling turns. No motion sent."
        % (count, len(ctl.legs), speed_bound),
        flush=True,
    )
    for i, leg in enumerate(ctl.legs[:count]):
        print(
            "%02d %s -> %s" % (i + 1, leg["start"], leg["end"])
            + " speed limit %.2f m/s" % ctl.speeds[i],
            flush=True,
        )
    if not args.start:
        return
    if (
        args.heartbeat_file
        and time.time() - Path(args.heartbeat_file).stat().st_mtime > 2
    ):
        raise RuntimeError("web heartbeat absent")
    print(
        "Place vehicle at R00, facing DOWN in the numbered right map; verify both map orientations and connector directions. Ordinary wheels with front steering latches engaged, path clear, operator at physical stop.",
        flush=True,
    )
    if input("Type START for this route: ").strip() != "START":
        return
    prepare_stop_latch(ROOT, True)
    # Establish initial heading while stationary; do not move during this stage.
    samples = []
    begin = time.monotonic()
    while time.monotonic() - begin < 1.5:
        check_stop_request(ROOT)
        if (
            args.heartbeat_file
            and time.time() - Path(args.heartbeat_file).stat().st_mtime > 2
        ):
            raise RuntimeError("web heartbeat lost during calibration")
        o = check()
        v = o.twist.twist
        if math.hypot(v.linear.x, v.linear.y) > 0.006 or abs(v.angular.z) > 0.02:
            raise RuntimeError("initial calibration requires stationary vehicle")
        samples.append(yaw(data["imu"][1].orientation))
        time.sleep(0.02)
    h0 = math.atan2(
        sum(math.sin(v) for v in samples), sum(math.cos(v) for v in samples)
    )
    if max(abs(wrap(v - h0)) for v in samples) > math.radians(1):
        raise RuntimeError("IMU initial heading unstable")
    if competitors():
        raise RuntimeError("other velocity publisher")
    o = check()
    raw_origin = (o.pose.pose.position.x, o.pose.pose.position.y)
    (ROOT / "data").mkdir(exist_ok=True)
    folder = ROOT / "data" / ("course_" + time.strftime("%Y%m%d_%H%M%S"))
    folder.mkdir()
    meta = {
        "requested_segments": count,
        "total_segments": len(ctl.legs),
        "speed_mps": speed_bound,
        "speeds_mps": ctl.speeds,
        "execution_configuration": config.get("lab4_execution"),
        "motion_profile": ctl.motion,
        "profile_status": "new course requires on-site calibration and validation",
        "initial_imu_yaw_rad": h0,
        "pose_source": "IMU orientation and chassis body-velocity integration; not independent ground truth",
        "controller": "final_fast_rolling_v53_odom_advisory",
        "baseline_sha256": hashlib.sha256(config_path.read_bytes()).hexdigest(),
        "baseline_configuration": config,
        "old_turn_offsets_used": False,
    }
    (folder / "metadata.json").write_text(
        json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf8"
    )
    check_stop_request(ROOT)
    estimate = MotionEstimate()
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    telemetry.publish(
        String(
            data=json.dumps(
                {
                    "event": "started",
                    "run": str(folder),
                    "imu_start_rad": h0,
                    "requested_segments": count,
                }
            )
        )
    )
    result = {
        "completed_requested_segments": False,
        "completed_full_route": False,
        "odom_jump_count": 0,
    }
    with (folder / "trajectory.csv").open("w", buffering=1) as f:
        log = csv.writer(f)
        log.writerow(
            [
                "elapsed",
                "segment",
                "state",
                "x",
                "y",
                "imu_heading_deg",
                "cmd_vx",
                "cmd_vy",
                "cmd_w",
                "measured_vx",
                "measured_vy",
                "battery",
                "cross",
                "allowed_cross",
                "goal_error",
                "raw_odom_x",
                "raw_odom_y",
                "target_speed_mps",
                "straight_trim_deg",
                "steering_target_deg",
                "measured_w",
                "lane_warnings",
                "odom_stamp_s",
                "raw_delta_m",
                "jump_limit_m",
                "raw_jump",
            ]
        )
        t0 = time.monotonic()
        try:
            time.sleep(0.4)
            t0 = time.monotonic()
            master_due = 0
            last_segment = -1
            last_progress = t0
            anchor = (0.0, 0.0)
            last = {}
            web_paused = False
            result["heartbeat_pauses"] = 0
            while not rospy.is_shutdown() and ctl.state != "done":
                now = time.monotonic()
                o = check()
                v = o.twist.twist
                beat_action = (
                    heartbeat_action(
                        time.time() - Path(args.heartbeat_file).stat().st_mtime
                    )
                    if args.heartbeat_file
                    else "run"
                )
                if (ROOT / "STOP_REQUEST").exists():
                    raise RuntimeError("manual stop requested")
                if now - t0 > 1200:
                    raise RuntimeError("whole run timeout")
                if now >= master_due:
                    if competitors():
                        raise RuntimeError("other velocity publisher appeared")
                    master_due = now + 0.5
                if pub.get_num_connections() != 1:
                    raise RuntimeError("base subscriber unavailable")
                psi = wrap(yaw(data["imu"][1].orientation) - h0)
                raw = o.pose.pose.position
                x, y = estimate.step(
                    now,
                    psi,
                    v.linear.x,
                    v.linear.y,
                    raw.x - raw_origin[0],
                    raw.y - raw_origin[1],
                )
                odom_diag = [
                    o.header.stamp.to_sec(),
                    estimate.raw_delta,
                    estimate.jump_limit,
                    int(estimate.jump),
                ]
                if estimate.jump:
                    result["odom_jump_count"] += 1
                    result["last_odom_jump"] = {
                        "elapsed": now - t0,
                        "segment": ctl.index + 1,
                        "delta_m": estimate.raw_delta,
                        "limit_m": estimate.jump_limit,
                    }
                    rospy.logwarn_throttle(
                        1.0,
                        "Raw odom position jump; continuing velocity/IMU integration",
                    )
                if beat_action == "pause":
                    pub.publish(Twist())
                    ctl.previous = (0.0, 0.0)
                    ctl.last_t = now
                    ctl.hold = None
                    last_progress = now
                    anchor = x, y
                    if not web_paused:
                        print(
                            "WEB PAUSE: heartbeat delayed >2s; zero velocity, waiting up to 8s total",
                            flush=True,
                        )
                        result["heartbeat_pauses"] += 1
                        web_paused = True
                    d = ctl.debug
                    last = {
                        "elapsed": now - t0,
                        "x": x,
                        "y": y,
                        "imu_heading_deg": math.degrees(psi),
                        "segment": ctl.index + 1,
                        "state": "web_paused",
                        "cross": d.get("cross", 0),
                        "goal_error": d.get("goal_error", 0),
                    }
                    result["last_sample"] = last
                    log.writerow(
                        [
                            now - t0,
                            ctl.index + 1,
                            "web_paused",
                            x,
                            y,
                            math.degrees(psi),
                            0,
                            0,
                            0,
                            v.linear.x,
                            v.linear.y,
                            data["status"][1].battery_voltage,
                            d.get("cross", 0),
                            d.get("allowed_cross", 0),
                            d.get("goal_error", 0),
                            raw.x,
                            raw.y,
                            ctl.speeds[ctl.index],
                            0,
                            0,
                            v.angular.z,
                            "",
                        ]
                        + odom_diag
                    )
                    telemetry.publish(
                        String(
                            data=json.dumps(
                                dict(
                                    last,
                                    event="pose",
                                    run=str(folder),
                                    imu_start_rad=h0,
                                    requested_segments=count,
                                    allowed_cross=d.get("allowed_cross", 0),
                                    cmd_vx=0,
                                    cmd_vy=0,
                                )
                            )
                        )
                    )
                    time.sleep(0.04)
                    continue
                if web_paused:
                    print(
                        "WEB RESUME: heartbeat restored; continuing same segment",
                        flush=True,
                    )
                    web_paused = False
                    last_progress = now
                    ctl.previous = (0.0, 0.0)
                    ctl.last_t = None
                if math.hypot(x - anchor[0], y - anchor[1]) > 0.004:
                    last_progress = now
                    anchor = x, y
                if now - last_progress > 4 and ctl.state in ("moving", "arc"):
                    raise RuntimeError("no motion progress")
                if ctl.state == "turning":
                    if not hasattr(ctl, "turn_started"):
                        ctl.turn_started = now
                    if now - ctl.turn_started > 35:
                        raise RuntimeError("turn alignment timeout")
                    last_progress = now
                    anchor = x, y
                elif hasattr(ctl, "turn_started"):
                    del ctl.turn_started
                stationary = (
                    math.hypot(v.linear.x, v.linear.y) < 0.006
                    and abs(v.angular.z) < 0.02
                )
                vx, vy, w = ctl.step(
                    x, y, psi, now, stationary, (v.linear.x, v.linear.y)
                )
                cmd = Twist()
                cmd.linear.x = vx
                cmd.linear.y = vy
                cmd.angular.z = w
                pub.publish(cmd)
                d = ctl.debug
                log.writerow(
                    [
                        now - t0,
                        d["segment"],
                        ctl.state,
                        x,
                        y,
                        math.degrees(psi),
                        vx,
                        vy,
                        w,
                        v.linear.x,
                        v.linear.y,
                        data["status"][1].battery_voltage,
                        d["cross"],
                        d["allowed_cross"],
                        d["goal_error"],
                        raw.x,
                        raw.y,
                        d["target_speed_mps"],
                        d.get("straight_trim_deg", 0),
                        d.get(
                            "steering_heading_target_deg",
                            d.get("target_heading_deg", 0),
                        ),
                        v.angular.z,
                        "|".join(ctl.lane_warnings),
                    ]
                    + odom_diag
                )
                if ctl.lane_warnings:
                    counts = result.setdefault("lane_warning_frames", {})
                    for label in ctl.lane_warnings:
                        counts[label] = counts.get(label, 0) + 1
                last = {
                    "elapsed": now - t0,
                    "x": x,
                    "y": y,
                    "imu_heading_deg": math.degrees(psi),
                    "segment": d["segment"],
                    "state": ctl.state,
                    "cross": d["cross"],
                    "goal_error": d["goal_error"],
                    "target_speed_mps": d["target_speed_mps"],
                }
                result["last_sample"] = last
                telemetry.publish(
                    String(
                        data=json.dumps(
                            dict(
                                last,
                                event="pose",
                                run=str(folder),
                                imu_start_rad=h0,
                                requested_segments=count,
                                allowed_cross=d["allowed_cross"],
                                cmd_vx=vx,
                                cmd_vy=vy,
                            )
                        )
                    )
                )
                if last_segment != ctl.index:
                    print(
                        "Completed legs %d/%d; state %s"
                        % (ctl.index, count, ctl.state),
                        flush=True,
                    )
                    last_segment = ctl.index
                time.sleep(0.04)
            result.update(
                completed_requested_segments=ctl.state == "done",
                completed_full_route=ctl.state == "done" and count == len(ctl.legs),
                reason=(
                    "requested route complete"
                    if ctl.state == "done"
                    else "ROS shutdown"
                ),
            )
            result["completed_full_route"] = (
                result["completed_requested_segments"]
                and config["final_course"]["all_requested"]
            )
            result["endpoint_error_m"] = last.get("goal_error")
            result["line_contact"] = (
                "not automatically measured; operator observation required"
            )
        except BaseException as e:
            result["reason"] = str(e) or type(e).__name__
            print("STOP: " + result["reason"], flush=True)
        finally:
            for _ in range(20):
                pub.publish(Twist())
                time.sleep(0.04)
            result["elapsed_s"] = time.monotonic() - t0
            result["completed_legs"] = ctl.index
            result["controller_debug"] = ctl.debug
            (folder / "result.json").write_text(
                json.dumps(result, ensure_ascii=False, indent=2), encoding="utf8"
            )
            telemetry.publish(
                String(
                    data=json.dumps(
                        {
                            "event": "finished",
                            "run": str(folder),
                            "result": result,
                            "imu_start_rad": h0,
                        }
                    )
                )
            )
            time.sleep(0.15)
            print("Saved: " + str(folder), flush=True)
    rospy.signal_shutdown("finished")


if __name__ == "__main__":
    main()
