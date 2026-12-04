import math
import threading
import time
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Vector3Stamped
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Int8, Int32, String
from std_srvs.srv import Trigger
from uav_interfaces.action import FlyToPose

from uav_control.dynamic_path_planner import (
    ObstacleClosingSpeed,
    path_lookahead_point,
    plan_dynamic_path,
    vector_in_map_frame,
)
from uav_control.local_cloud_guard import LocalCloudGuard, motion_clearance
from uav_control.cloud_motion_tracker import CloudMotionTracker
from uav_control.flight_timing import flight_deadline_expired,replan_clock,recent_cloud_candidates
from uav_control.position_setpoint import (
    PX4_HORIZONTAL_POSITION_GAIN,
    adaptive_position_setpoint,
    ramp_horizontal_setpoint,
    vertical_position_setpoint,
)
from uav_control.safety_policy import safety_issue


LANDED = 0
FLYING = 1
TAKING_OFF = 2
LANDING = 3


class FlightActionServer(Node):
    """Shared delivery actions and path tracking used by the PX4 adapter."""

    def __init__(self) -> None:
        super().__init__("flight_controller")
        self.declare_parameter("command_rate", 20.0)
        self.declare_parameter("default_position_tolerance", 0.4)
        self.declare_parameter("default_velocity_tolerance", 0.1)
        self.declare_parameter("settle_duration", 1.0)
        self.declare_parameter("default_timeout", 180.0)
        self.declare_parameter("minimum_altitude", 0.15)
        self.declare_parameter("maximum_altitude", 48.0)
        self.declare_parameter("odom_wait_timeout", 15.0)
        self.declare_parameter("safety_monitor_enabled", True)
        self.declare_parameter("safety_data_timeout", 1.5)
        self.declare_parameter("dynamic_replanning_enabled", True)
        self.declare_parameter("validate_dynamic_paths",False)
        self.validate_dynamic_paths=bool(self.get_parameter("validate_dynamic_paths").value)
        self.declare_parameter("sensor_path_clearance",3.0)
        self.declare_parameter("sensor_path_warning_distance",12.0)
        self.declare_parameter("sensor_obstacle_speed_bound",1.0)
        self.declare_parameter("sensor_response_time",.8)
        self.declare_parameter("sensor_braking_acceleration",.8)
        self.declare_parameter("dynamic_maximum_setpoint_step",.8)
        self.declare_parameter("dynamic_cruise_enabled",False)
        self.dynamic_cruise_enabled=bool(self.get_parameter("dynamic_cruise_enabled").value)
        self.horizontal_speed_limit = float(self.declare_parameter("horizontal_speed_limit", 0.0).value)
        self.horizontal_acceleration_limit = float(self.declare_parameter("horizontal_acceleration_limit", 0.0).value)
        limits = (self.horizontal_speed_limit, self.horizontal_acceleration_limit)
        if not all(math.isfinite(limit) and limit >= 0.0 for limit in limits) or (0.0 in limits and any(limits)):
            raise ValueError("Enable both horizontal flight limits with finite positive values")
        self.declare_parameter("dynamic_goal_wall_timeout",3600.)
        self.sensor_obstacle_speed=float(self.get_parameter("sensor_obstacle_speed_bound").value)
        self.sensor_response=float(self.get_parameter("sensor_response_time").value)
        self.sensor_braking=float(self.get_parameter("sensor_braking_acceleration").value)
        self.dynamic_setpoint_step=float(self.get_parameter("dynamic_maximum_setpoint_step").value)
        self.dynamic_wall_timeout=float(self.get_parameter("dynamic_goal_wall_timeout").value)
        if not all(math.isfinite(v) and v>0 for v in (
                self.sensor_obstacle_speed,self.sensor_response,self.sensor_braking,
                self.dynamic_setpoint_step,self.dynamic_wall_timeout)):
            raise ValueError("Dynamic motion and watchdog parameters must be positive")
        self.sensor_path_clearance=float(self.get_parameter("sensor_path_clearance").value)
        sensor_warning=float(self.get_parameter("sensor_path_warning_distance").value)
        if (not math.isfinite(self.sensor_path_clearance) or self.sensor_path_clearance<1.8
                or not math.isfinite(sensor_warning) or sensor_warning<self.sensor_path_clearance):
            raise ValueError("Sensor path clearance must cover the 1.8 m sphere; warning range must cover clearance")
        self.declare_parameter("dynamic_replan_period", 0.5)
        self.declare_parameter("dynamic_path_clearance", 2.5)
        self.declare_parameter("vertical_path_clearance", 2.2)
        self.declare_parameter("dynamic_path_spacing", 0.5)
        self.declare_parameter("dynamic_path_lookahead", 1.5)
        self.declare_parameter("dynamic_obstacle_warning_distance", 6.0)
        self.declare_parameter("dynamic_rear_warning_distance", 4.0)
        self.declare_parameter("dynamic_target_clearance", 1.5)
        self.declare_parameter("obstacle_vector_timeout", 1.0)
        self.declare_parameter("dynamic_clear_confirmations", 3)
        self.declare_parameter("cruise_position_setpoint_step", 2.0)
        self.declare_parameter("approach_slowdown_distance", 4.0)
        self.declare_parameter("approach_position_setpoint_step", 0.6)

        self.command_rate = float(self.get_parameter("command_rate").value)
        self.default_tolerance = float(
            self.get_parameter("default_position_tolerance").value
        )
        self.default_velocity_tolerance = float(
            self.get_parameter("default_velocity_tolerance").value
        )
        self.settle_duration = float(self.get_parameter("settle_duration").value)
        self.default_timeout = float(self.get_parameter("default_timeout").value)
        self.minimum_altitude = float(self.get_parameter("minimum_altitude").value)
        self.maximum_altitude = float(self.get_parameter("maximum_altitude").value)
        self.odom_wait_timeout = float(self.get_parameter("odom_wait_timeout").value)
        self.safety_monitor_enabled = bool(
            self.get_parameter("safety_monitor_enabled").value
        )
        self.safety_data_timeout = float(
            self.get_parameter("safety_data_timeout").value
        )
        self.dynamic_replanning_enabled = bool(
            self.get_parameter("dynamic_replanning_enabled").value
        )
        self.dynamic_replan_period = float(
            self.get_parameter("dynamic_replan_period").value
        )
        self.dynamic_path_clearance = float(
            self.get_parameter("dynamic_path_clearance").value
        )
        self.vertical_path_clearance = float(
            self.get_parameter("vertical_path_clearance").value
        )
        if not (
            math.isfinite(self.vertical_path_clearance)
            and 0.0 < self.vertical_path_clearance <= self.dynamic_path_clearance
        ):
            raise ValueError(
                "vertical_path_clearance must be positive and not exceed "
                "dynamic_path_clearance"
            )
        self.dynamic_path_spacing = float(
            self.get_parameter("dynamic_path_spacing").value
        )
        self.dynamic_path_lookahead = float(
            self.get_parameter("dynamic_path_lookahead").value
        )
        self.dynamic_warning_distance = float(
            self.get_parameter(
                "dynamic_obstacle_warning_distance"
            ).value
        )
        if self.validate_dynamic_paths:
            self.dynamic_warning_distance=max(self.dynamic_warning_distance,sensor_warning)
        self.dynamic_rear_warning_distance = float(
            self.get_parameter("dynamic_rear_warning_distance").value
        )
        self.dynamic_target_clearance = float(
            self.get_parameter("dynamic_target_clearance").value
        )
        self.obstacle_vector_timeout = float(
            self.get_parameter("obstacle_vector_timeout").value
        )
        self.dynamic_clear_confirmations = max(
            1,
            int(self.get_parameter("dynamic_clear_confirmations").value),
        )
        self.cruise_setpoint_step = float(
            self.get_parameter("cruise_position_setpoint_step").value
        )
        self.approach_slowdown_distance = float(
            self.get_parameter("approach_slowdown_distance").value
        )
        self.approach_setpoint_step = float(
            self.get_parameter("approach_position_setpoint_step").value
        )
        adaptive_position_setpoint(
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            self.cruise_setpoint_step,
            self.approach_setpoint_step,
            self.approach_slowdown_distance,
        )

        self.callback_group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.current_odom = None
        self.vehicle_state = None
        self.safety_blocked = True
        self.safety_status = "WAITING_FOR_SAFETY_MONITOR"
        self.safety_updated_at = None
        self.platform_safety_blocked = True
        self.platform_safety_status = "WAITING_FOR_SAFETY_MONITOR"
        self.platform_safety_updated_at = None
        self.nearest_obstacle_vector = None
        self.nearest_obstacle_updated_at = None
        self.cloud_guard=None
        self.cloud_tracker=CloudMotionTracker(speed_bound=self.sensor_obstacle_speed)
        self.pending_cloud=deque(maxlen=8)
        if self.validate_dynamic_paths:
            from tf2_ros import Buffer,TransformListener
            self.cloud_tf=Buffer(node=self)
            self.cloud_tf_listener=TransformListener(self.cloud_tf,self)
            self.create_subscription(PointCloud2,"safety/obstacles",self._cloud_callback,
                qos_profile_sensor_data,callback_group=self.callback_group)
            self.create_timer(.05,self._sync_cloud,callback_group=self.callback_group)

        self.cmd_pub = None  # Initialized by the PX4 position-setpoint adapter.
        transient_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.dynamic_path_pub = self.create_publisher(
            Path, "replanned_path", transient_qos
        )
        self.dynamic_status_pub = self.create_publisher(
            String, "dynamic_replanning/status", transient_qos
        )
        self.dynamic_replan_count_pub = self.create_publisher(
            Int32, "dynamic_replanning/count", transient_qos
        )
        self.create_subscription(
            Odometry,
            "odom",
            self._odom_callback,
            20,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            Int8,
            "state",
            self._state_callback,
            20,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            Bool,
            "safety/blocked",
            self._safety_callback,
            10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            String,
            "safety/status",
            self._safety_status_callback,
            10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            Bool,
            "safety/platform_blocked",
            self._platform_safety_callback,
            10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            String,
            "safety/platform_status",
            self._platform_safety_status_callback,
            10,
            callback_group=self.callback_group,
        )
        self.create_subscription(
            Vector3Stamped,
            "safety/nearest_obstacle",
            self._nearest_obstacle_callback,
            10,
            callback_group=self.callback_group,
        )

        self.create_service(
            Trigger,
            "takeoff",
            self._takeoff_callback,
            callback_group=self.callback_group,
        )
        self.create_service(
            Trigger,
            "land",
            self._land_callback,
            callback_group=self.callback_group,
        )
        self.action_server = ActionServer(
            self,
            FlyToPose,
            "fly_to_pose",
            execute_callback=self._execute_fly_to_pose,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self.callback_group,
        )
        self.get_logger().info("UAV flight controller is ready")

    def sensor_now(self):
        return self.get_clock().now().nanoseconds/1e9 if self.validate_dynamic_paths else time.monotonic()

    def _cloud_callback(self,message):
        if message.header.frame_id!="uav/base_link":
            return
        with self.lock:
            stamp=message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
            self.pending_cloud.append((stamp,message,time.monotonic()))

    def _sync_cloud(self):
        from rclpy.time import Time
        from tf2_ros import TransformException
        with self.lock:
            pending=tuple(self.pending_cloud)
            after=self.cloud_guard.stamp_ns if self.cloud_guard is not None else -1
        candidates=recent_cloud_candidates(pending,after,self.get_clock().now().nanoseconds,time.monotonic())
        for stamp,message,received in candidates:
            try:
                tf=self.cloud_tf.lookup_transform("map",message.header.frame_id,Time.from_msg(message.header.stamp)).transform
                q,t=tf.rotation,tf.translation
                points=tuple(point_cloud2.read_points(message,field_names=("x","y","z"),skip_nans=True))
                guard=LocalCloudGuard(points,(t.x,t.y,t.z),(q.x,q.y,q.z,q.w),stamp,received)
            except (TransformException,ValueError,TypeError):
                continue
            with self.lock:
                if self.cloud_guard is None or stamp>self.cloud_guard.stamp_ns:
                    self.cloud_tracker.update(guard.points,stamp/1e9)
                    guard.include_prediction(self.cloud_tracker.prediction_points())
                    guard.motion_tracks=sum(float(math.sqrt(sum(v*v for v in t.velocity)))>=.15
                        for t in self.cloud_tracker.tracks)
                    self.cloud_guard=guard
                self.pending_cloud=deque((e for e in self.pending_cloud if e[0]>stamp),maxlen=8)
            return

    def _odom_callback(self, message: Odometry) -> None:
        with self.lock:
            self.current_odom = message

    def _state_callback(self, message: Int8) -> None:
        with self.lock:
            self.vehicle_state = int(message.data)

    def _safety_callback(self, message: Bool) -> None:
        with self.lock:
            self.safety_blocked = bool(message.data)
            self.safety_updated_at = self.sensor_now()

    def _safety_status_callback(self, message: String) -> None:
        with self.lock:
            self.safety_status = str(message.data)

    def _platform_safety_callback(self, message: Bool) -> None:
        with self.lock:
            self.platform_safety_blocked = bool(message.data)
            self.platform_safety_updated_at = self.sensor_now()

    def _platform_safety_status_callback(self, message: String) -> None:
        with self.lock:
            self.platform_safety_status = str(message.data)

    def _nearest_obstacle_callback(self, message: Vector3Stamped) -> None:
        if message.header.frame_id not in (
            "",
            "base_link",
            "uav/base_link",
        ):
            self.get_logger().warning(
                "Ignoring obstacle vector in unexpected frame "
                f"'{message.header.frame_id}'"
            )
            return
        with self.lock:
            self.nearest_obstacle_vector = (
                float(message.vector.x),
                float(message.vector.y),
                float(message.vector.z),
            )
            self.nearest_obstacle_updated_at = self.sensor_now()

    def _snapshot(self):
        with self.lock:
            return self.current_odom, self.vehicle_state

    def _safety_snapshot(self, allow_platform_proximity=False):
        with self.lock:
            if allow_platform_proximity:
                return (
                    self.platform_safety_blocked,
                    self.platform_safety_status,
                    self.platform_safety_updated_at,
                )
            return (
                self.safety_blocked,
                self.safety_status,
                self.safety_updated_at,
            )

    def _nearest_obstacle_snapshot(self):
        with self.lock:
            return (
                self.nearest_obstacle_vector,
                self.nearest_obstacle_updated_at,
            )

    def _takeoff_callback(self, _request, response):
        raise NotImplementedError("Takeoff requires the PX4 Offboard adapter")

    def _land_callback(self, _request, response):
        raise NotImplementedError("Landing requires the PX4 Offboard adapter")

    def _goal_callback(self, goal_request):
        target = goal_request.target
        coordinates = (
            target.pose.position.x,
            target.pose.position.y,
            target.pose.position.z,
        )
        if target.header.frame_id not in ("", "map"):
            self.get_logger().error("FlyToPose goals must use the map frame")
            return GoalResponse.REJECT
        if not all(math.isfinite(value) for value in coordinates):
            return GoalResponse.REJECT
        if not self.minimum_altitude <= coordinates[2] <= self.maximum_altitude:
            self.get_logger().error(
                f"Target altitude {coordinates[2]:.2f} is outside the safety limits"
            )
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle):
        return CancelResponse.ACCEPT

    def _wait_for_odom(self) -> bool:
        deadline = time.monotonic() + self.odom_wait_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            odom, _ = self._snapshot()
            if odom is not None:
                return True
            time.sleep(0.05)
        return False

    @staticmethod
    def _distance(odom: Odometry, target) -> float:
        position = odom.pose.pose.position
        return math.sqrt(
            (target.x - position.x) ** 2
            + (target.y - position.y) ** 2
            + (target.z - position.z) ** 2
        )

    @staticmethod
    def _speed(odom: Odometry) -> float:
        velocity = odom.twist.twist.linear
        return math.sqrt(
            velocity.x * velocity.x
            + velocity.y * velocity.y
            + velocity.z * velocity.z
        )

    def _feedback(self, odom: Odometry, distance: float, phase: str):
        feedback = FlyToPose.Feedback()
        feedback.phase = phase
        feedback.distance_remaining = float(distance)
        feedback.current_pose = PoseStamped()
        feedback.current_pose.header.stamp = self.get_clock().now().to_msg()
        feedback.current_pose.header.frame_id = "map"
        feedback.current_pose.pose = odom.pose.pose
        return feedback

    def _publish_dynamic_path(self, points) -> None:
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        for point in points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(point[0])
            pose.pose.position.y = float(point[1])
            pose.pose.position.z = float(point[2])
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.dynamic_path_pub.publish(path)

    def _execute_fly_to_pose(self, goal_handle):
        result = FlyToPose.Result()
        if not self._wait_for_odom():
            result.success = False
            result.message = "No UAV odometry received"
            goal_handle.abort()
            return result

        start_wait = time.monotonic()
        while rclpy.ok():
            _, state = self._snapshot()
            if state == FLYING:
                break
            if state == LANDED or time.monotonic() - start_wait > 8.0:
                result.success = False
                result.message = "UAV must be airborne before FlyToPose"
                goal_handle.abort()
                return result
            time.sleep(0.05)

        request = goal_handle.request
        target = request.target.pose.position
        allow_platform_proximity = bool(request.allow_platform_proximity)
        tolerance = (
            float(request.position_tolerance)
            if request.position_tolerance > 0.0
            else self.default_tolerance
        )
        timeout = (
            float(request.timeout)
            if request.timeout > 0.0
            else self.default_timeout
        )
        started = time.monotonic()
        started_sim=self.get_clock().now().nanoseconds/1e9
        command_time = started_sim
        horizontal_command = (0.0, 0.0)
        effective_clearance=self.sensor_path_clearance
        last_motion_sim=started_sim
        within_tolerance_since = None
        period = 1.0 / max(self.command_rate, 1.0)
        last_distance = float("inf")
        active_dynamic_path = ()
        active_dynamic_reason = ""
        avoidance_active = False
        last_dynamic_replan = -math.inf
        preferred_side = 1
        dynamic_replan_count = 0
        dynamic_clear_observations = 0
        closing_speed_tracker = ObstacleClosingSpeed()
        initial_odom, _ = self._snapshot()
        initial_position = initial_odom.pose.pose.position
        vertical_segment = (
            math.hypot(target.x - initial_position.x, target.y - initial_position.y)
            <= max(1.0, 2.0 * tolerance)
            and abs(target.z - initial_position.z) > 0.5
        )
        # Classify once: an avoidance offset must not change a vertical leg
        # back into a horizontal leg with a wider, oscillating wall buffer.
        path_clearance = (
            self.vertical_path_clearance
            if vertical_segment else self.dynamic_path_clearance
        )
        self.get_logger().info(
            f"Flight segment {'vertical' if vertical_segment else 'horizontal'}: "
            f"start=({initial_position.x:.2f},{initial_position.y:.2f},"
            f"{initial_position.z:.2f}), "
            f"target=({target.x:.2f},{target.y:.2f},{target.z:.2f}), "
            f"path_clearance={path_clearance:.2f} m"
        )
        self._publish_dynamic_path((
            (initial_position.x, initial_position.y, initial_position.z),
            (target.x, target.y, target.z),
        ))
        self.dynamic_status_pub.publish(String(data="CLEAR:new_goal_direct_path"))

        while rclpy.ok() and not getattr(self, "shutdown_requested", False):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.success = False
                result.message = "Flight goal canceled"
                result.final_position_error = float(last_distance)
                return result

            odom, state = self._snapshot()
            if odom is None:
                time.sleep(period)
                continue
            if state in (LANDED, LANDING):
                goal_handle.abort()
                result.success = False
                result.message = "UAV left flying state while navigating"
                result.final_position_error = float(last_distance)
                return result

            last_distance = self._distance(odom, target)
            current_speed = self._speed(odom)
            now = time.monotonic()
            simulation_now=self.get_clock().now().nanoseconds/1e9
            deadline_expired=flight_deadline_expired(now-started,simulation_now-started_sim,
                timeout,self.validate_dynamic_paths,self.dynamic_wall_timeout)
            active_safety_issue = ""
            obstacle_vector, vector_updated_at = (
                self._nearest_obstacle_snapshot()
            )
            if self.safety_monitor_enabled:
                blocked, safety_status, safety_updated_at = self._safety_snapshot(
                    allow_platform_proximity
                )
                if (
                    safety_updated_at is None
                    or self.sensor_now() - safety_updated_at > self.safety_data_timeout
                ):
                    active_safety_issue = "Safety monitor data unavailable"
                else:
                    active_safety_issue = safety_issue(
                        blocked,
                        safety_status,
                        allow_platform_proximity,
                    )
            vector_is_fresh = (
                obstacle_vector is not None
                and vector_updated_at is not None
                and self.sensor_now() - vector_updated_at
                <= self.obstacle_vector_timeout
            )
            position = odom.pose.pose.position
            orientation = odom.pose.pose.orientation
            current_position = (
                float(position.x),
                float(position.y),
                float(position.z),
            )
            target_position = (
                float(target.x),
                float(target.y),
                float(target.z),
            )
            guard=None
            if self.validate_dynamic_paths and not allow_platform_proximity:
                with self.lock:
                    guard=self.cloud_guard
                if guard is None or not guard.fresh(self.get_clock().now().nanoseconds,now):
                    avoidance_active=False
                    active_dynamic_path=()
                    active_safety_issue="3D_SENSOR_CLOUD_UNAVAILABLE"
                    vector_is_fresh=False
                else:
                    required=motion_clearance(self.sensor_path_clearance,current_speed,
                        (self.get_clock().now().nanoseconds-guard.stamp_ns)/1e9,
                        self.sensor_obstacle_speed,self.sensor_response,self.sensor_braking)
                    effective_clearance=max(required,effective_clearance-.15*max(0.,simulation_now-last_motion_sim))
                    last_motion_sim=simulation_now
                    conflict=guard.first_conflict(current_position,target_position,effective_clearance)
                    if conflict is not None:
                        delta=tuple(a-b for a,b in zip(conflict,current_position))
                        obstacle_vector=vector_in_map_frame(delta,(-orientation.x,-orientation.y,-orientation.z,orientation.w))
                        vector_is_fresh=True
                        vector_updated_at=self.sensor_now()
            planning_now=replan_clock(now,simulation_now,self.validate_dynamic_paths)
            if (
                self.dynamic_replanning_enabled
                and not allow_platform_proximity
                and vector_is_fresh
                and planning_now - last_dynamic_replan >= self.dynamic_replan_period
            ):
                try:
                    if guard is not None:
                        dynamic_plan=guard.plan(current_position,target_position,effective_clearance,
                            self.minimum_altitude,self.maximum_altitude,preferred_side,
                            active_dynamic_path if avoidance_active else (),
                            active_dynamic_reason in ("voxel_egress_3d","retained_egress_3d"))
                    else:
                        dynamic_plan = plan_dynamic_path(current_position,target_position,
                            (orientation.x,orientation.y,orientation.z,orientation.w),obstacle_vector,
                            path_clearance,self.dynamic_warning_distance,self.dynamic_rear_warning_distance,
                            self.dynamic_target_clearance,self.minimum_altitude,self.maximum_altitude,
                            self.dynamic_path_spacing,preferred_side,
                            rear_closing_speed=closing_speed_tracker.update(obstacle_vector,vector_updated_at))
                except ValueError as error:
                    last_dynamic_replan=planning_now
                    self.get_logger().error(
                        f"Cannot calculate sensor-driven UAV path: {error}"
                    )
                else:
                    last_dynamic_replan = planning_now
                    preferred_side = dynamic_plan.preferred_side
                    if dynamic_plan.avoiding:
                        dynamic_clear_observations = 0
                        active_dynamic_path = dynamic_plan.points
                        active_dynamic_reason = dynamic_plan.reason
                        self._publish_dynamic_path(active_dynamic_path)
                        self.dynamic_status_pub.publish(String(
                            data=(
                                f"REPLANNING:{dynamic_plan.reason};"
                                f"points={len(active_dynamic_path)};surface_buffer_m={effective_clearance:.2f};"
                                f"moving_cloud_tracks={guard.motion_tracks if guard is not None else 0}"
                            )
                        ))
                        if not avoidance_active:
                            avoidance_active = True
                            dynamic_replan_count += 1
                            self.dynamic_replan_count_pub.publish(
                                Int32(data=dynamic_replan_count)
                            )
                            self.get_logger().warning(
                                "UAV switched to a sensor-replanned path: "
                                f"{dynamic_plan.reason}; "
                                f"position={tuple(round(v, 2) for v in current_position)}; "
                                f"target={target_position}; "
                                f"obstacle_body={tuple(round(v, 2) for v in obstacle_vector)}; "
                                f"clearance={path_clearance:.2f}; "
                                f"sensor_surface_buffer={effective_clearance:.2f}; "
                                f"vertical={vertical_segment}; "
                                f"safety={active_safety_issue or 'CLEAR'}"
                            )
                    elif avoidance_active:
                        dynamic_clear_observations += 1
                        if (
                            dynamic_clear_observations
                            >= self.dynamic_clear_confirmations
                        ):
                            avoidance_active = False
                            active_dynamic_path = ()
                            dynamic_clear_observations = 0
                            self._publish_dynamic_path(dynamic_plan.points)
                            self.dynamic_status_pub.publish(
                                String(data="CLEAR:direct_path_restored")
                            )
                        else:
                            self.dynamic_status_pub.publish(String(
                                data=(
                                    "HOLDING_REPLANNED_PATH:"
                                    f"clear_confirmation="
                                    f"{dynamic_clear_observations}/"
                                    f"{self.dynamic_clear_confirmations}"
                                )
                            ))

            if (
                avoidance_active
                and not vector_is_fresh
                and not active_safety_issue
            ):
                avoidance_active = False
                active_dynamic_path = ()
                dynamic_clear_observations = 0
                self._publish_dynamic_path(
                    (current_position, target_position)
                )
                self.dynamic_status_pub.publish(
                    String(data="CLEAR:obstacle_left_sensor_range")
                )

            cannot_plan_safely = (
                bool(active_safety_issue)
                and not (
                    avoidance_active
                    and active_safety_issue.startswith("BLOCKED:")
                )
            )
            if guard is not None:
                remaining=(current_position,target_position)
                if avoidance_active and active_dynamic_path:
                    nearest=min(range(len(active_dynamic_path)),key=lambda i:math.dist(current_position,active_dynamic_path[i]))
                    remaining=(current_position,*active_dynamic_path[nearest:])
                if not guard.path_clear(remaining,effective_clearance):
                    cannot_plan_safely=True
                    active_safety_issue="3D_NO_COLLISION_FREE_LOCAL_PATH"
            if cannot_plan_safely:
                hold = Twist()
                hold.linear.x, hold.linear.y, hold.linear.z = current_position
                self.cmd_pub.publish(hold)
                horizontal_command = (0.0, 0.0)
                command_time = simulation_now
                within_tolerance_since = None
                self.dynamic_status_pub.publish(String(
                    data=f"WAITING_FOR_VALID_SENSOR_PATH:{active_safety_issue}"
                ))
                goal_handle.publish_feedback(
                    self._feedback(
                        odom,
                        last_distance,
                        "WAITING_FOR_VALID_SENSOR_PATH",
                    )
                )
                if deadline_expired:
                    goal_handle.abort()
                    result.success = False
                    result.message = (
                        f"Flight goal deadline reached ({timeout:.1f}s "
                        f"{'simulation' if self.validate_dynamic_paths else 'wall'}, wall watchdog {self.dynamic_wall_timeout:.1f}s) while "
                        f"waiting for a valid sensor path"
                    )
                    result.final_position_error = float(last_distance)
                    return result
                time.sleep(period)
                continue

            navigation_target = target_position
            phase = "FLYING"
            if avoidance_active and active_dynamic_path:
                navigation_target = path_lookahead_point(
                    current_position,
                    active_dynamic_path,
                    self.dynamic_path_lookahead,
                )
                phase = "FOLLOWING_REPLANNED_PATH"
                within_tolerance_since = None
                if guard is not None and not guard.path_clear((current_position,navigation_target),effective_clearance):
                    navigation_target=path_lookahead_point(current_position,active_dynamic_path,.4)
                    if not guard.path_clear((current_position,navigation_target),effective_clearance):
                        navigation_target=current_position
            cruise_step = (min(self.cruise_setpoint_step, self.dynamic_setpoint_step)
                           if guard is not None else self.cruise_setpoint_step)
            horizontal_error = math.dist(current_position[:2], target_position[:2])
            velocity_cruise = False
            if (self.horizontal_speed_limit and not (avoidance_active or vertical_segment)
                    and horizontal_error > self.approach_slowdown_distance):
                if guard is None or guard.first_conflict(current_position, target_position,
                        motion_clearance(self.sensor_path_clearance, self.horizontal_speed_limit,
                            simulation_now - guard.stamp_ns / 1e9,
                            self.sensor_obstacle_speed, self.sensor_response, self.sensor_braking)) is None:
                    cruise_step = self.horizontal_speed_limit / PX4_HORIZONTAL_POSITION_GAIN
                    velocity_cruise = True
            setpoint, approaching = adaptive_position_setpoint(
                current_position,
                navigation_target,
                cruise_step,
                min(self.approach_setpoint_step,self.dynamic_setpoint_step) if guard is not None else self.approach_setpoint_step,
                self.approach_slowdown_distance,
                arrival_target=target_position if self.dynamic_cruise_enabled and avoidance_active else None,
            )
            if vertical_segment and not avoidance_active:
                velocity = odom.twist.twist.linear
                setpoint, phase = vertical_position_setpoint(
                    current_position, target_position,
                    math.hypot(velocity.x, velocity.y),
                    self.cruise_setpoint_step, self.approach_setpoint_step,
                    self.approach_slowdown_distance,
                )
            if self.horizontal_acceleration_limit:
                setpoint, horizontal_command = ramp_horizontal_setpoint(
                    current_position, setpoint, horizontal_command, self.horizontal_speed_limit,
                    self.horizontal_acceleration_limit, min(.15, max(0.0, simulation_now - command_time)))
                command_time = simulation_now
                if guard is not None and not guard.path_clear((current_position, setpoint), effective_clearance):
                    setpoint = current_position
                    horizontal_command = (0.0, 0.0)
                    velocity_cruise = False
            command = Twist()
            command.linear.x, command.linear.y, command.linear.z = setpoint
            if velocity_cruise:
                self.cmd_pub.publish(command, horizontal_velocity=horizontal_command)
            else:
                self.cmd_pub.publish(command)
            if last_distance <= tolerance:
                phase = "SETTLING"
            elif approaching and not avoidance_active and not vertical_segment:
                phase = "APPROACHING"
            elif not avoidance_active and not vertical_segment:
                phase = "FLYING"
            goal_handle.publish_feedback(
                self._feedback(odom, last_distance, phase)
            )

            if (
                last_distance <= tolerance
                and current_speed <= self.default_velocity_tolerance
            ):
                if within_tolerance_since is None:
                    within_tolerance_since = simulation_now if self.validate_dynamic_paths else now
                elif (simulation_now if self.validate_dynamic_paths else now) - within_tolerance_since >= self.settle_duration:
                    self.dynamic_status_pub.publish(String(data="COMPLETED:target_reached"))
                    goal_handle.succeed()
                    result.success = True
                    result.message = "Target reached"
                    result.final_position_error = float(last_distance)
                    return result
            else:
                within_tolerance_since = None

            if deadline_expired:
                goal_handle.abort()
                result.success = False
                result.message = f"Flight goal deadline reached ({timeout:.1f}s {'simulation' if self.validate_dynamic_paths else 'wall'}, wall watchdog {self.dynamic_wall_timeout:.1f}s)"
                result.final_position_error = float(last_distance)
                return result
            time.sleep(period)

        goal_handle.abort()
        result.success = False
        result.message = "ROS shutdown during flight"
        result.final_position_error = float(last_distance)
        return result


