#!/usr/bin/env python3
"""Run the original two-destination mission and retain navigation evidence."""

import argparse
from collections import deque
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import time
import traceback
import uuid


WORKSPACE = Path(__file__).resolve().parents[1]
GOAL = dict(targets=["laboratory", "dormitory_2"], target_floors=[3, 8],
            payload_masses_kg=[0.30, 0.30], return_home=True)


def launch_command(gui=False, rviz=False, rviz_render_driver="softpipe", execution_profile="stable"):
    return ["ros2", "launch", "campus_regional_delivery", "regional_campus.launch.py",
            f"gui:={str(gui).lower()}", f"rviz:={str(rviz).lower()}",
            f"rviz_render_driver:={rviz_render_driver}", "vehicle:=all",
            f"execution_profile:={execution_profile}",
            "delivery_mode:=cooperative", "enable_energy_constraints:=true",
            "enable_dynamic_obstacles:=true", "obstacle_density:=extreme",
            "obstacle_seed:=42", "obstacle_motion:=random"]


def atomic_json(path, data):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False))
    temporary.replace(path)


def readiness(samples, now, action_ready):
    manifest = samples.get("manifest", ({}, 0))[0]
    energy, energy_at = samples.get("energy", ({}, 0))
    connected, connected_at = samples.get("connected", (False, 0))
    bridge, bridge_at = samples.get("bridge", ("", 0))
    routes = manifest.get("routes", [])
    return dict(action_server=action_ready,
                random_obstacles_33=manifest.get("requested") == 33 and
                manifest.get("spawned") == 33 and not manifest.get("failures") and
                len(routes) == 33 and all(r.get("motion_mode") == "bounded_random" for r in routes),
                energy_ready=energy.get("ready") is True and energy.get("energy_balance_ok") is True
                and 0 <= now - energy_at < 10,
                px4_connected=connected is True and 0 <= now - connected_at < 10,
                battery_synced=bridge.startswith("SYNCED:") and 0 <= now - bridge_at < 10)


def preflight():
    # Fail before launching anything if sockets are prohibited or an old scene
    # owns a required port. Never kill unrelated Gazebo/PX4 processes.
    for kind, port in ((socket.SOCK_STREAM, 11345), (socket.SOCK_STREAM, 4560),
                       (socket.SOCK_DGRAM, 8888)):
        with socket.socket(socket.AF_INET, kind) as connection:
            if kind == socket.SOCK_STREAM:
                connection.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            connection.bind(("0.0.0.0", port))


def validation_result(status, success, completed_targets, samples, now):
    dynamic, received_at = samples.get("dynamic", ({}, 0))
    robots = dynamic.get("robots", {})
    fresh = 0 <= now - received_at < 10 and all(
        name in robots for name in ("ugv_00", "ugv_01", "ugv_02", "ugv_03", "uav"))
    contacts = sum(int(value.get("actors_with_physical_contact", 0)) for value in robots.values()) if fresh else None
    encounters = sum(int(robots.get(name, {}).get("moving_actor_encounters", 0))
                     for name in ("ugv_01", "ugv_02")) if fresh else None
    completed = status == 4 and success is True and completed_targets == 2
    if not completed or (contacts is not None and contacts > 0):
        code = 1
    elif not fresh or encounters == 0:
        code = 3  # Mission finished, but dynamic encounter evidence is incomplete.
    else:
        code = 0
    return dict(mission_completed=completed, dynamic_monitor_fresh=fresh,
                actors_with_physical_contact=contacts, ground_actor_encounters=encounters,
                exit_code=code, navigation_issue_resolved="Requires trace review and repeated full missions")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--rviz", action="store_true")
    parser.add_argument("--rviz-render-driver", choices=("hardware", "softpipe", "llvmpipe"),
                        default="softpipe")
    parser.add_argument("--execution-profile", choices=("stable", "fast_test"), default="stable")
    parser.add_argument("--keep-scene", action="store_true",
                        help="Leave the scene open for inspection after a terminal mission result.")
    parser.add_argument("--run-dir", type=Path)
    parser.add_argument("--startup-timeout", type=float, default=1200)
    parser.add_argument("--mission-timeout", type=float, default=7200)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--preflight-only", action="store_true")
    args = parser.parse_args(argv)
    command = launch_command(args.gui, args.rviz, args.rviz_render_driver, args.execution_profile)
    if args.dry_run:
        print(json.dumps(dict(command=command, goal=GOAL), ensure_ascii=False, indent=2))
        return 0
    build_root = Path(os.environ.get("WQI_BUILD_ROOT") or f"{WORKSPACE.parent.parent}_artifacts").expanduser()
    results_root = Path(os.environ.get("WQI_EXPERIMENT_RESULTS_DIR") or build_root / "experiment_results")
    results_root = results_root.expanduser().resolve()
    run = (args.run_dir or results_root /
           (datetime.now().strftime("%Y%m%d_%H%M%S") + "_navigation_regression_" + uuid.uuid4().hex[:6])).resolve()
    run.mkdir(parents=True, exist_ok=False)
    atomic_json(run / "goal.json", GOAL)
    atomic_json(run / "launch_command.json", command)
    events = (run / "events.jsonl").open("a", buffering=1)
    telemetry = (run / "navigation_telemetry.jsonl").open("a", buffering=1)
    state = dict(stage="PREFLIGHT", mission_submitted=False, goal=GOAL, run_dir=str(run))
    process = node = client = handle = send_future = result_future = launch_log = rclpy = None
    old_handlers = {}
    generated_root = build_root / "generated_models"
    generated_before = set(generated_root.glob("regional_campus_*"))
    samples, odometry, commands, grids, scans, tracks, statuses = {}, {}, {}, {}, {}, {}, {}
    movement = {}
    stop_requested = [0]
    subscriptions = []
    exit_code = 2

    def log(event, **data):
        item = dict(wall_time=time.time(), event=event, **data)
        text = json.dumps(item, ensure_ascii=False, allow_nan=False)
        events.write(text + "\n")
        print(text, flush=True)
        atomic_json(run / "state.json", state)

    def receive(key, message, decode=False):
        try:
            samples[key] = (json.loads(message.data) if decode else message.data, time.monotonic())
        except (ValueError, TypeError):
            pass

    def snapshot(reason):
        folder = run / ("snapshot_" + str(time.time_ns()))
        folder.mkdir()
        atomic_json(folder / "context.json", dict(reason=reason, state=state, odometry=odometry,
                                                 commands=commands, tracks=tracks, statuses=statuses,
                                                 scans=scans))
        for namespace, (grid, _) in grids.items():
            (folder / (namespace + "_global_costmap.bin")).write_bytes(grid.data.tobytes())
            atomic_json(folder / (namespace + "_global_costmap.json"),
                        dict(width=grid.info.width, height=grid.info.height,
                             resolution=grid.info.resolution, frame=grid.header.frame_id,
                             origin=[grid.info.origin.position.x, grid.info.origin.position.y],
                             stamp=grid.header.stamp.sec + grid.header.stamp.nanosec / 1e9,
                             encoding="row-major signed int8 occupancy"))

    def record_navigation():
        now = time.monotonic()
        record = dict(wall_time=time.time(), feedback=state.get("feedback"), odometry=odometry,
                      commands=commands, statuses=statuses, costmap_patches={})
        for namespace, (grid, received_at) in grids.items():
            pose = odometry.get(namespace)
            if not pose or grid.header.frame_id != "map":
                continue
            resolution = grid.info.resolution
            col = math.floor((pose["x"] - grid.info.origin.position.x) / resolution)
            row = math.floor((pose["y"] - grid.info.origin.position.y) / resolution)
            x0, x1 = max(0, col - 10), min(grid.info.width, col + 11)
            y0, y1 = max(0, row - 10), min(grid.info.height, row + 11)
            if x0 >= x1 or y0 >= y1:
                continue
            record["costmap_patches"][namespace] = dict(
                resolution=resolution, grid_origin=[grid.info.origin.position.x, grid.info.origin.position.y],
                first_cell=[x0, y0], width=x1-x0, height=y1-y0, wall_age=now-received_at,
                cells=[int(grid.data[y * grid.info.width + x]) for y in range(y0, y1) for x in range(x0, x1)])
        telemetry.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n")
        feedback = state.get("feedback", {})
        namespace = feedback.get("vehicle")
        pose = odometry.get(namespace)
        phase = feedback.get("phase", "")
        if not pose or not phase.startswith("UGV_") or now - pose["received_at"] > 3:
            movement.clear()
            return
        key = (namespace, phase, feedback.get("target"))
        anchor = movement.get(key)
        if anchor is None or math.hypot(pose["x"]-anchor["x"], pose["y"]-anchor["y"]) >= .15:
            movement.clear()
            movement[key] = dict(x=pose["x"], y=pose["y"], stamp=pose["stamp"])
        elif pose["stamp"] - anchor["stamp"] > 30:
            log("NO_TRANSLATION_30_SIM_SECONDS", namespace=namespace, phase=phase)
            snapshot("No measured translation of 0.15 m for 30 simulation seconds; diagnostic only")
            movement[key]["stamp"] = pose["stamp"]

    try:
        log("run_directory", path=str(run))
        preflight()
        if args.preflight_only:
            state["stage"] = "PREFLIGHT_PASSED"
            exit_code = 0
            log("preflight_passed")
            return 0
        for filename, git_args in (("source_commit.txt", ["rev-parse", "HEAD"]),
                                   ("source_status.txt", ["status", "--short"]),
                                   ("source_changes.patch", ["diff"])):
            saved = subprocess.run(["git", *git_args], cwd=WORKSPACE, capture_output=True, check=True)
            (run / filename).write_bytes(saved.stdout)
        atomic_json(run / "protected_before.json", {
            str(path.relative_to(WORKSPACE)): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in list((WORKSPACE / "src/campus_dynamic_obstacles").rglob("*")) +
            [WORKSPACE / "src/campus_regional_delivery/campus_regional_delivery/dynamic_scenario.py"]
            if path.is_file() and "__pycache__" not in str(path)})
        # Import ROS only after socket preflight; --dry-run works without ROS.
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        from std_msgs.msg import String, Bool
        from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
        from geometry_msgs.msg import Twist
        from sensor_msgs.msg import LaserScan
        from cooperative_delivery_interfaces.action import ExecuteCooperativeDelivery
        from ugvcar_navigation2_interfaces.msg import DynamicObstacleArray
        environment = os.environ.copy()
        environment["ROS_LOG_DIR"] = str(run / "ros_logs")
        os.environ["ROS_LOG_DIR"] = environment["ROS_LOG_DIR"]
        Path(environment["ROS_LOG_DIR"]).mkdir()
        launch_log = (run / "simulation.log").open("w")
        process = subprocess.Popen(command, cwd=WORKSPACE, env=environment,
                                   stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
        atomic_json(run / "pids.json", dict(launch=process.pid, runner=os.getpid()))
        results_root.mkdir(parents=True, exist_ok=True)
        (results_root / "current_regression_run.txt").write_text(str(run) + "\n")
        rclpy.init()
        node = rclpy.create_node("navigation_regression_" + uuid.uuid4().hex[:8])
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, topic, kind, decode in (
                ("manifest", "/dynamic_obstacles/manifest", String, True),
                ("energy", "/regional_delivery/energy_status", String, True),
                ("connected", "/uav/px4/connected", Bool, False),
                ("bridge", "/uav/px4/battery_bridge_status", String, False),
                ("dynamic", "/regional_delivery/dynamic_status", String, True),
                ("carrier", "/uav/docked_carrier", String, False)):
            subscriptions.append(node.create_subscription(kind, topic, lambda m,k=key,d=decode: receive(k,m,d), qos))

        def on_odom(namespace, message):
            p, q, v = message.pose.pose.position, message.pose.pose.orientation, message.twist.twist
            data = dict(x=p.x, y=p.y, z=p.z, yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)),
                        vx=v.linear.x, vy=v.linear.y, w=v.angular.z,
                        stamp=message.header.stamp.sec+message.header.stamp.nanosec/1e9,
                        received_at=time.monotonic())
            if all(math.isfinite(value) for value in data.values()):
                odometry[namespace] = data

        def on_path(namespace, kind, message):
            points = [[p.pose.position.x, p.pose.position.y] for p in message.poses]
            if any(not math.isfinite(v) for point in points for v in point):
                return
            key = namespace + "/" + kind
            digest = hashlib.sha256(json.dumps(points).encode()).hexdigest()
            if statuses.get(key) != digest:
                statuses[key] = digest
                with (run / "paths.jsonl").open("a") as stream:
                    stream.write(json.dumps(dict(wall_time=time.time(), vehicle=namespace, kind=kind,
                                                frame=message.header.frame_id, points=points)) + "\n")

        def on_tracks(namespace, message):
            tracks[namespace] = dict(frame=message.header.frame_id,
                obstacles=[dict(x=o.position.x, y=o.position.y, vx=o.velocity.x,
                                vy=o.velocity.y, radius=o.radius) for o in message.obstacles])

        for namespace in ("ugv_00", "ugv_01", "ugv_02", "ugv_03", "uav"):
            topic = "/uav/odom" if namespace == "uav" else f"/{namespace}/ground_truth/odom"
            subscriptions.append(node.create_subscription(Odometry, topic, lambda m,n=namespace: on_odom(n,m), qos_profile_sensor_data))
            if namespace == "uav":
                continue
            for topic in ("cmd_vel_nav", "cmd_vel_safe"):
                subscriptions.append(node.create_subscription(Twist, f"/{namespace}/{topic}",
                    lambda m,k=namespace+"/"+topic: commands.update({k:dict(v=m.linear.x,w=m.angular.z)}), qos_profile_sensor_data))
            for topic in ("ugv/dstar_lite/status", "ugv/predictive_dwa/status", "ugv/dynamic_replanning/status"):
                subscriptions.append(node.create_subscription(String, f"/{namespace}/{topic}",
                    lambda m,k=namespace+"/"+topic: statuses.update({k:m.data}), 10))
            if namespace not in ("ugv_01", "ugv_02"):
                continue
            subscriptions.append(node.create_subscription(OccupancyGrid, f"/{namespace}/global_costmap/costmap",
                lambda m,n=namespace: grids.update({n:(m,time.monotonic())}), qos_profile_sensor_data))
            for topic in ("plan", "received_global_plan"):
                subscriptions.append(node.create_subscription(NavPath, f"/{namespace}/{topic}",
                    lambda m,n=namespace,k=topic: on_path(n,k,m), 10))
            subscriptions.append(node.create_subscription(LaserScan, f"/{namespace}/scan",
                lambda m,n=namespace: scans.update({n:dict(frame=m.header.frame_id,
                    stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9,
                    angle_min=m.angle_min, angle_increment=m.angle_increment,
                    ranges=[float(v) if math.isfinite(v) else None for v in m.ranges])}), qos_profile_sensor_data))
            subscriptions.append(node.create_subscription(DynamicObstacleArray, f"/{namespace}/ugv/tracked_dynamic_obstacles",
                lambda m,n=namespace: on_tracks(n,m), qos_profile_sensor_data))
        client = ActionClient(node, ExecuteCooperativeDelivery, "/regional_delivery/execute_mission")
        node.create_timer(1.0, record_navigation)
        for sig in (signal.SIGINT, signal.SIGTERM):
            old_handlers[sig] = signal.signal(sig, lambda *_: stop_requested.__setitem__(0, stop_requested[0]+1))

        def wait_future(future, timeout):
            deadline = time.monotonic()+timeout
            while not future.done():
                if stop_requested[0]:
                    raise KeyboardInterrupt()
                if process.poll() is not None:
                    raise RuntimeError("仿真启动进程已退出，检查 simulation.log")
                if time.monotonic() >= deadline:
                    raise TimeoutError("等待 ROS 响应超时")
                rclpy.spin_once(node, timeout_sec=.2)
            return future.result()

        state["stage"] = "WAITING_FOR_SCENE"
        deadline, next_log = time.monotonic()+args.startup_timeout, 0
        while True:
            if stop_requested[0]:
                raise KeyboardInterrupt()
            if process.poll() is not None:
                raise RuntimeError("仿真启动失败，检查 simulation.log")
            rclpy.spin_once(node, timeout_sec=.2)
            checks = readiness(samples, time.monotonic(), client.server_is_ready())
            state["readiness"] = checks
            if all(checks.values()):
                break
            if time.monotonic() > next_log:
                log("waiting_for_scene", checks=checks)
                next_log = time.monotonic()+15
            if time.monotonic() >= deadline:
                raise TimeoutError("场景在规定时间内未就绪，没有提交配送目标")
        atomic_json(run / "initial_manifest.json", samples["manifest"][0])
        atomic_json(run / "initial_energy.json", samples["energy"][0])

        def feedback(message):
            m = message.feedback
            next_feedback = dict(phase=m.phase, target=m.current_target, vehicle=m.active_vehicle,
                                 distance_remaining=m.distance_remaining, uav_docked=m.uav_docked)
            if next_feedback != state.get("feedback"):
                state["feedback"] = next_feedback
                log("feedback", **next_feedback)

        goal = ExecuteCooperativeDelivery.Goal()
        for key, value in GOAL.items():
            setattr(goal, key, value)
        send_future = client.send_goal_async(goal, feedback_callback=feedback)
        handle = wait_future(send_future, 30)
        if not handle.accepted:
            raise RuntimeError("配送任务被拒绝，检查 admission 和 simulation.log")
        state.update(stage="RUNNING", mission_submitted=True, goal_id=bytes(handle.goal_id.uuid).hex())
        log("goal_accepted", goal_id=state["goal_id"])
        result_future = handle.get_result_async()
        response = wait_future(result_future, args.mission_timeout)
        validation = validation_result(response.status, response.result.success,
                                       response.result.completed_targets, samples, time.monotonic())
        result = dict(status=response.status, success=response.result.success,
                      completed_targets=response.result.completed_targets, message=response.result.message,
                      dynamic_status=samples.get("dynamic", ({},0))[0],
                      validation=validation)
        atomic_json(run / "result.json", result)
        state.update(stage="FINISHED", result=result)
        log("mission_result", **result)
        exit_code = validation["exit_code"]
        if exit_code != 0:
            snapshot("Mission failed or dynamic-obstacle evidence did not meet acceptance checks")
    except (Exception, KeyboardInterrupt) as error:
        state.update(stage="INTERRUPTED" if isinstance(error, KeyboardInterrupt) else "ERROR",
                     error=str(error) or "User interrupted", error_type=type(error).__name__)
        log("test_interrupted", error=state["error"], error_type=state["error_type"])
        (run / "exception.txt").write_text(traceback.format_exc())
        if node is not None:
            snapshot("Test interrupted or exception")
    finally:
        if handle is None and send_future is not None and node is not None:
            # A signal can arrive while goal acceptance is in flight. Recover
            # that handle before deciding whether a cancellation is needed.
            try:
                deadline = time.monotonic()+10
                while not send_future.done() and process.poll() is None and time.monotonic()<deadline:
                    rclpy.spin_once(node, timeout_sec=.2)
                if send_future.done():
                    possible_handle = send_future.result()
                    if possible_handle is not None and possible_handle.accepted:
                        handle = possible_handle
                        state["mission_submitted"] = True
                        result_future = handle.get_result_async()
            except Exception as error:
                log("acceptance_recovery_error", error=str(error))
        if handle is not None and result_future is not None and not result_future.done():
            try:
                handle.cancel_goal_async()
                log("cancellation_requested", note="Waiting up to 600 wall seconds for service-side recovery")
                deadline = time.monotonic()+600
                while not result_future.done() and process.poll() is None and time.monotonic()<deadline and stop_requested[0]<2:
                    rclpy.spin_once(node, timeout_sec=.2)
                if result_future.done():
                    recovered = result_future.result()
                    atomic_json(run / "cancelled_action_result.json", dict(status=recovered.status,
                        success=recovered.result.success, message=recovered.result.message,
                        completed_targets=recovered.result.completed_targets))
                else:
                    log("recovery_not_confirmed", carrier=samples.get("carrier",("",0))[0])
            except Exception as error:
                log("cancellation_error", error=str(error))
        if (process is not None and process.poll() is None and args.keep_scene
                and state["stage"] == "FINISHED"):
            state["scene_kept_open"] = True
            log("scene_kept_open", launch_pid=process.pid)
        elif process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=65)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        if launch_log is not None:
            launch_log.close()
            text = (run / "simulation.log").read_text(errors="replace")
            import re
            generated_paths = {Path(path) for path in re.findall(
                re.escape(str(generated_root)) + r'/regional_campus_[a-zA-Z0-9_]+', text)}
            generated_paths.update(set(generated_root.glob("regional_campus_*")) - generated_before)
            for path in generated_paths:
                if path.is_dir():
                    shutil.copytree(path, run / "generated_configuration" / path.name)
            px4 = Path(os.environ.get("PX4_AUTOPILOT_DIR") or build_root / "px4/PX4-Autopilot")
            for name in set(re.findall(r'\./log/\d{4}-\d{2}-\d{2}/\d{2}_\d{2}_\d{2}\.ulg', text)):
                source = px4 / "build/px4_sitl_default/rootfs" / name
                if source.is_file():
                    destination = run / "px4_logs" / Path(name).relative_to("log")
                    destination.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(source, destination)
        if node is not None:
            if client is not None:
                client.destroy()
            node.destroy_node()
        if rclpy is not None and rclpy.ok():
            rclpy.shutdown()
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
        protected = run / "protected_before.json"
        if protected.exists():
            hashes = json.loads(protected.read_text())
            changed = [path for path, digest in hashes.items()
                       if hashlib.sha256((WORKSPACE/path).read_bytes()).hexdigest() != digest]
            atomic_json(run / "protected_verification.json", dict(changed=changed, unchanged=not changed))
        log("logs_saved", path=str(run), exit_code=exit_code)
        events.close()
        telemetry.close()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
