"""Own one local simulation and expose its ROS telemetry to the desktop controller."""

from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
from urllib.parse import urlparse

import rclpy
from action_msgs.msg import GoalStatus
from cooperative_delivery_interfaces.action import ExecuteCooperativeDelivery
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float32, String
from uav_interfaces.action import ExecuteDelivery
import yaml

from campus_regional_delivery.dashboard_config import scene_command
from campus_regional_delivery.dynamic_scenario import DENSITIES
from campus_regional_delivery.energy_model import NAMESPACES


class DashboardSession(Node):
    def __init__(self):
        super().__init__(f"delivery_dashboard_{os.getpid()}")
        self.regional_action = ActionClient(self, ExecuteCooperativeDelivery, "/regional_delivery/execute_mission")
        self.solo_action = ActionClient(self, ExecuteDelivery, "/uav/execute_delivery")
        self.process = self.scene_log = self.run_dir = self.stop_deadline = None
        self.stopping = self.busy = self.canceling = False
        self.mode, self.density = "cooperative", "none"
        self.samples, self.vehicles, self.batteries = {}, {}, {}
        self.result = self.feedback = self.goal_handle = None
        self.goal_token = None
        self.notice = ""
        self.total = self.delivered = self.mission_index = 0
        self.started_at = 0.0
        self.admission = ""
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, topic, kind in (
            ("energy", "/regional_delivery/energy_status", String),
            ("manifest", "/dynamic_obstacles/manifest", String),
            ("uav_state", "/uav/flight_state", String),
            ("carrier", "/uav/docked_carrier", String),
            ("uav_connected", "/uav/px4/connected", Bool),
            ("battery_bridge", "/uav/px4/battery_bridge_status", String),
            ("charging_power", "/uav/charging_input_power_w", Float32),
        ):
            self.create_subscription(kind, topic, lambda msg, key=key: self.on_sample(key, msg), latched)
        self.create_subscription(String, "/regional_delivery/task_admission", self.on_admission, latched)
        self.create_subscription(String, "/uav/energy_preflight", self.on_solo_admission, latched)
        self.create_subscription(String, "/regional_delivery/cargo_events", self.on_delivery, latched)
        self.create_subscription(String, "/uav/delivery_event", self.on_delivery, latched)
        latest_odom = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name in (*NAMESPACES, "uav"):
            topic = "/uav/odom" if name == "uav" else f"/{name}/ground_truth/odom"
            self.create_subscription(Odometry, topic, lambda msg, name=name: self.on_odom(name, msg),
                                     latest_odom)
        packs = {"uav": "/uav/battery_state"}
        for name in NAMESPACES:
            packs[f"{name}_drive"] = f"/{name}/drive_battery_state"
            packs[f"{name}_charge"] = f"/{name}/charging_battery_state"
        for name, topic in packs.items():
            self.create_subscription(BatteryState, topic, lambda msg, name=name: self.on_battery(name, msg), latched)

    @property
    def action(self):
        return self.solo_action if self.mode == "uav_only" else self.regional_action

    def on_sample(self, key, message):
        if self.process is None:
            return
        value = message.data
        if key in {"energy", "manifest"}:
            try:
                value = json.loads(value)
            except (ValueError, TypeError):
                return
        self.samples[key] = value

    def on_admission(self, message):
        if self.process is not None and self.mode != "uav_only":
            try:
                self.admission = json.loads(message.data).get("reason", "")
            except (ValueError, AttributeError):
                self.admission = message.data

    def on_solo_admission(self, message):
        if self.process is not None and self.mode == "uav_only":
            self.admission = message.data

    def on_delivery(self, message):
        if not self.busy or self.feedback is None:
            return
        if '"SIMULATED_DELIVERED"' in message.data or message.data.startswith("DELIVERED:"):
            self.delivered = min(self.total, self.delivered + 1)

    def on_odom(self, name, message):
        if self.process is None:
            return
        pos, speed = message.pose.pose.position, message.twist.twist.linear
        values = (pos.x, pos.y, pos.z, math.hypot(speed.x, speed.y, speed.z))
        if all(map(math.isfinite, values)):
            self.vehicles[name] = (*values, time.monotonic())

    def on_battery(self, name, message):
        if self.process is not None and 0 <= message.percentage <= 1:
            self.batteries[name] = (message.percentage * 100, time.monotonic())

    def battery(self, name):
        data = self.batteries.get(name)
        return data[0] if data and time.monotonic() - data[1] < 12 else None

    def vehicle(self, name):
        data = self.vehicles.get(name)
        return data[:4] if data and time.monotonic() - data[4] < 12 else None

    def ready(self):
        if self.process is None or self.stopping or not self.action.server_is_ready():
            return False
        if self.density != "none":
            traffic = self.samples.get("manifest", {})
            if traffic.get("spawned") != sum(DENSITIES[self.density].values()) or traffic.get("failures"):
                return False
        if self.mode != "uav_only":
            energy = self.samples.get("energy", {})
            if not energy.get("ready") or not energy.get("energy_balance_ok") or self.battery("ugv_00_drive") is None:
                return False
        if self.mode != "ugv_only":
            return (bool(self.samples.get("uav_connected")) and self.battery("uav") is not None
                    and self.samples.get("battery_bridge", "").startswith("SYNCED:")
                    and self.vehicle("uav") is not None and self.samples.get("uav_state") == "LANDED")
        return True

    def start(self, mode, density, seed, settings, gazebo, rviz, profile="fast_test", *,
              visualize_sensor_rays=False):
        if self.process is not None:
            raise RuntimeError("请先关闭本轮场景。")
        uri = urlparse(os.environ.get("GAZEBO_MASTER_URI") or "http://localhost:11345")
        try:
            with socket.create_connection((uri.hostname or "localhost", uri.port or 11345), timeout=.35):
                raise RuntimeError("已有仿真占用 Gazebo。请先关闭现有场景。")
        except OSError:
            pass
        self.mode, self.density = mode, density
        self.samples.clear()
        self.batteries.clear()
        self.vehicles.clear()
        self.result = self.feedback = self.goal_handle = None
        self.total = self.delivered = self.mission_index = 0
        self.admission = self.notice = ""
        path = os.environ.get("WQI_EXPERIMENT_RESULTS_DIR")
        root = Path(path).expanduser() if path else Path.home() / ".ros/wqi_final/experiment_results"
        self.run_dir = root.resolve() / datetime.now().strftime("dashboard_%Y%m%d_%H%M%S_%f")
        self.run_dir.mkdir(parents=True)
        energy_file = self.run_dir / "energy.yaml"
        energy_file.write_text(yaml.safe_dump(settings, allow_unicode=True), encoding="utf-8")
        command = scene_command(mode, density, seed, energy_file, gazebo, rviz, profile,
                                visualize_sensor_rays=visualize_sensor_rays)
        (self.run_dir / "launch.json").write_text(json.dumps(command, indent=2) + "\n", encoding="utf-8")
        ros_logs = self.run_dir / "ros_logs"
        ros_logs.mkdir()
        self.scene_log = (self.run_dir / "simulation.log").open("w", encoding="utf-8")
        try:
            self.process = subprocess.Popen(command, env={**os.environ, "ROS_LOG_DIR": str(ros_logs)},
                                            stdout=self.scene_log, stderr=subprocess.STDOUT,
                                            start_new_session=True)
        except OSError:
            self.scene_log.close()
            raise
        self.started_at = time.monotonic()

    def send(self, fields):
        if self.busy or not self.ready():
            raise RuntimeError("配送服务或遥测尚未就绪。")
        goal = ExecuteDelivery.Goal() if self.mode == "uav_only" else ExecuteCooperativeDelivery.Goal()
        for key, value in fields.items():
            setattr(goal, key, value)
        self.mission_index += 1
        self.total, self.delivered = len(fields["targets"]), 0
        self.feedback = self.result = None
        self.admission = ""
        self._save("goal", fields)
        token = object()
        future = self.action.send_goal_async(goal, feedback_callback=lambda msg: self.on_feedback(msg, token))
        self.goal_token = token
        self.busy = True
        self.notice = "正在提交任务…"
        future.add_done_callback(lambda done: self.on_goal(done, token))

    def _save(self, kind, record):
        try:
            path = self.run_dir / f"mission_{self.mission_index:02}_{kind}.json"
            path.write_text(json.dumps(record, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        except OSError as error:
            self.get_logger().error(f"无法保存任务记录: {error}")

    def on_goal(self, future, token):
        if token is not self.goal_token:
            return
        try:
            handle = future.result()
            if not handle.accepted:
                self.finish({"success": False, "status": "rejected", "message": self.admission or "任务被服务端拒绝。"})
                return
            self.goal_handle = handle
            self.notice = "任务执行中"
            handle.get_result_async().add_done_callback(lambda done: self.on_result(done, token))
        except Exception as error:
            self.finish({"success": False, "message": str(error)})

    def on_feedback(self, message, token):
        if token is self.goal_token:
            self.feedback = message.feedback

    def on_result(self, future, token):
        if token is not self.goal_token:
            return
        try:
            reply = future.result()
            self.delivered = reply.result.completed_targets
            self.finish({"success": reply.result.success and reply.status == GoalStatus.STATUS_SUCCEEDED,
                         "status": reply.status, "message": reply.result.message,
                         "completed_targets": self.delivered})
        except Exception as error:
            self.finish({"success": False, "message": str(error)})

    def finish(self, result):
        self.result = result
        self.busy = self.canceling = False
        self.goal_handle = None
        self.goal_token = None
        self.notice = result["message"]
        self._save("result", result)

    def cancel(self):
        if self.goal_handle is None or self.canceling:
            return
        self.canceling = True
        self.notice = "正在取消任务，等待车辆停止或无人机回收…"
        token = self.goal_token
        self.goal_handle.cancel_goal_async().add_done_callback(lambda done: self.on_cancel(done, token))

    def on_cancel(self, future, token):
        if token is not self.goal_token:
            return
        try:
            if future.result().goals_canceling:
                return
        except Exception as error:
            self.get_logger().warning(str(error))
        self.canceling = False
        self.notice = "服务端未接受取消请求。"

    def stop(self):
        if self.process is not None and not self.stopping:
            self.stopping = True
            self.stop_deadline = time.monotonic() + 45
            self.process.send_signal(signal.SIGINT)

    def poll_process(self):
        if self.process is None:
            return
        status = self.process.poll()
        if status is None:
            if self.stopping and time.monotonic() > self.stop_deadline:
                try:
                    os.killpg(self.process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            return
        if self.busy:
            self.finish({"success": False, "message": "场景已关闭，任务未返回结果。"})
        self.notice = "场景已关闭，日志已保存。" if self.stopping else f"场景已退出（{status}），请查看仿真日志。"
        self.process = None
        self.stopping = False
        self.scene_log.close()
