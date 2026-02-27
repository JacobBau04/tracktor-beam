"""
ArUco Tag-to-Tag Mission Node

This node controls the drone through a state machine:
  IDLE -> TAKEOFF -> SEARCH -> APPROACH -> DESCEND -> LAND -> DONE

Key concepts:
- NED frame: X=North, Y=East, Z=Down. So z=-2 means 2 meters ABOVE ground.
- Offboard mode: PX4 lets an external computer (us) control the drone by
  sending position/velocity setpoints at >= 10Hz.
- We must send setpoints BEFORE switching to offboard mode, otherwise PX4
  rejects the mode change.
- The ArUco tracker publishes /target_pose in camera optical frame:
  X=right, Y=down, Z=depth (away from lens). Camera is mounted at 90° pitch
  (pointing down), so: body_x = -optical_y, body_y = optical_x.
  Then rotate by heading to get world NED.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
from geometry_msgs.msg import PoseStamped

import math


class MissionState:
    IDLE = 'IDLE'
    TAKEOFF = 'TAKEOFF'
    SEARCH = 'SEARCH'
    APPROACH = 'APPROACH'
    DESCEND = 'DESCEND'
    LAND = 'LAND'
    DONE = 'DONE'


class ArucoMissionNode(Node):
    def __init__(self):
        super().__init__('aruco_mission')

        # --- QoS profile for PX4 communication ---
        # PX4 uses "best effort" reliability (like UDP - fast but no guarantee).
        # We must match this or messages won't be received.
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # --- Publishers: we send commands TO PX4 ---
        self.offboard_control_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)

        self.trajectory_setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)

        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)

        # --- Subscribers: we receive data FROM PX4 ---
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.vehicle_local_position_callback, qos_profile)

        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1',
            self.vehicle_status_callback, qos_profile)

        # ArUco tracker: tag position relative to drone (from camera)
        # Must use BEST_EFFORT to match the tracker's QoS, otherwise no messages!
        self.create_subscription(
            PoseStamped, '/target_pose',
            self.target_pose_callback, qos_profile)

        # --- State ---
        self.state = MissionState.IDLE
        self.vehicle_local_position = None
        self.vehicle_status = None
        self.target_pose = None
        self.target_pose_timestamp = None

        # Tag world position (computed at detection time, NOT every tick).
        # This is critical: the camera offset is only valid relative to where
        # the drone was when the image was captured. If we recompute it every
        # tick using the drone's new position, the tag appears to move with
        # the drone, causing the drone to chase a phantom that runs away.
        self.tag_world_x = None
        self.tag_world_y = None

        # Count setpoints sent before arming
        self.offboard_setpoint_counter = 0

        # Takeoff altitude in NED (negative = up)
        self.takeoff_altitude = -2.0

        # Search parameters
        self.search_ascend_speed = -0.5  # m/s in NED (negative = ascending)
        self.max_search_altitude = -10.0  # NED: -10 = 10m above ground
        self.target_timeout = 10.0  # seconds - how recent target_pose must be
        # (set high because sim runs slow and detections are infrequent)

        # Approach parameters
        self.approach_p_gain = 0.5  # Proportional gain for XY velocity
        self.approach_max_vel = 1.0  # Max horizontal velocity during approach (m/s)
        self.approach_centered_threshold = 0.3  # meters XY error to consider centered
        self.approach_altitude = None  # Set when entering APPROACH (hold this alt)

        # Descent parameters
        self.descent_speed = 0.3  # m/s downward (positive in NED = descending)
        self.descent_p_gain = 0.5  # P gain for XY centering during descent
        self.land_altitude = -0.4  # NED altitude to trigger landing (0.4m above ground)

        # Track whether we've already armed and whether we've logged takeoff
        self.arm_sent = False
        self.takeoff_logged = False

        # --- Timer: runs our control loop at 20Hz ---
        self.timer = self.create_timer(0.05, self.timer_callback)

        self.get_logger().info('Mission node started. State: IDLE')
        self.get_logger().info('Waiting for PX4 data...')

    # ---- Callbacks ----

    def vehicle_local_position_callback(self, msg):
        if self.vehicle_local_position is None:
            self.get_logger().info(
                f'Receiving position data! z={msg.z:.2f} (alt={-msg.z:.2f}m)')
        self.vehicle_local_position = msg

    def vehicle_status_callback(self, msg):
        if self.vehicle_status is None:
            self.get_logger().info(
                f'Receiving status data! arming_state={msg.arming_state}, '
                f'nav_state={msg.nav_state}')
        # Log arming state changes
        if (self.vehicle_status is not None and
                msg.arming_state != self.vehicle_status.arming_state):
            self.get_logger().info(
                f'Arming state changed: {self.vehicle_status.arming_state} -> '
                f'{msg.arming_state} (2=armed, 1=standby)')
        self.vehicle_status = msg

    def target_pose_callback(self, msg):
        self.target_pose = msg
        self.target_pose_timestamp = self.get_clock().now()

        # Compute tag world position NOW while drone position matches the
        # camera frame that produced this detection. The camera offset is only
        # valid relative to where the drone was at image capture time.
        if self.vehicle_local_position is not None:
            opt_x = msg.pose.position.x
            opt_y = msg.pose.position.y
            # Camera is mounted at 90° pitch (pointing down).
            # Optical X (right in image) -> body Y (right/East when heading=0)
            # Optical Y (down in image) -> body -X (backward/South when heading=0)
            # This matches PrecisionLand.cpp: R << 0,-1,0, 1,0,0, 0,0,1
            body_x = -opt_y  # Forward (North in body frame)
            body_y = opt_x   # Right (East in body frame)
            heading = self.vehicle_local_position.heading
            cos_h = math.cos(heading)
            sin_h = math.sin(heading)
            self.tag_world_x = (self.vehicle_local_position.x
                                + cos_h * body_x - sin_h * body_y)
            self.tag_world_y = (self.vehicle_local_position.y
                                + sin_h * body_x + cos_h * body_y)

        self.get_logger().info(
            f'ArUco tag 3 detected! world=({self.tag_world_x:.1f}, '
            f'{self.tag_world_y:.1f})',
            throttle_duration_sec=2.0)

    # ---- Control loop ----

    def timer_callback(self):
        """Main control loop running at 20Hz."""

        # Always publish offboard control mode heartbeat
        self.publish_offboard_control_mode()

        if self.state == MissionState.IDLE:
            self.handle_idle()
        elif self.state == MissionState.TAKEOFF:
            self.handle_takeoff()
        elif self.state == MissionState.SEARCH:
            self.handle_search()
        elif self.state == MissionState.APPROACH:
            self.handle_approach()
        elif self.state == MissionState.DESCEND:
            self.handle_descend()
        elif self.state == MissionState.LAND:
            self.handle_land()

    def handle_idle(self):
        """
        IDLE state: Wait for PX4 data, send setpoints, then arm.
        We wait until we're actually receiving vehicle_status before trying
        to arm, so we know PX4 is listening.
        """
        # Send the takeoff position as our setpoint (must do this before arming)
        self.publish_position_setpoint(0.0, 0.0, self.takeoff_altitude)
        self.offboard_setpoint_counter += 1

        # Don't try to arm until we're receiving data from PX4
        if self.vehicle_status is None or self.vehicle_local_position is None:
            if self.offboard_setpoint_counter % 100 == 0:  # Log every 5 sec
                self.get_logger().info('Still waiting for PX4 data...')
            return

        # Send offboard + arm after we have PX4 data and have sent enough setpoints
        if not self.arm_sent and self.offboard_setpoint_counter >= 40:
            self.set_offboard_mode()
            self.arm()
            self.arm_sent = True
            self.get_logger().info('Sent offboard + arm commands')

        # Check if PX4 actually armed (arming_state == 2)
        if self.arm_sent and self.vehicle_status.arming_state == 2:
            self.state = MissionState.TAKEOFF
            self.get_logger().info('State: IDLE -> TAKEOFF (confirmed armed!)')
        elif self.arm_sent and self.offboard_setpoint_counter % 40 == 0:
            # Retry arm every 2 seconds if not armed yet
            self.get_logger().info(
                f'Not armed yet (arming_state={self.vehicle_status.arming_state}). '
                f'Retrying...')
            self.set_offboard_mode()
            self.arm()

    def handle_takeoff(self):
        """
        TAKEOFF state: Command the drone to climb to takeoff_altitude.
        """
        self.publish_position_setpoint(0.0, 0.0, self.takeoff_altitude)

        if self.vehicle_local_position is not None:
            current_z = self.vehicle_local_position.z
            altitude_error = abs(current_z - self.takeoff_altitude)

            # Log altitude periodically
            if not self.takeoff_logged and self.offboard_setpoint_counter % 40 == 0:
                self.get_logger().info(
                    f'Climbing... alt={-current_z:.2f}m, '
                    f'target={-self.takeoff_altitude:.1f}m')

            if altitude_error < 0.3:
                if not self.takeoff_logged:
                    self.get_logger().info(
                        f'Reached takeoff altitude: {-current_z:.1f}m AGL. '
                        f'Transitioning to SEARCH.')
                    self.takeoff_logged = True
                    self.state = MissionState.SEARCH
                    self.get_logger().info('State: TAKEOFF -> SEARCH')

        self.offboard_setpoint_counter += 1

    def handle_search(self):
        """
        SEARCH state: Ascend slowly while looking for ArUco tag 3.

        The ArUco tracker publishes /target_pose when it sees the tag.
        We check if we've received a recent detection. If yes -> APPROACH.
        If we exceed max altitude without finding it -> abort and land.
        """
        current_z = self.vehicle_local_position.z
        current_alt = -current_z  # Convert NED to positive altitude

        # Check if tag was detected recently
        if self.target_pose_timestamp is not None:
            age = (self.get_clock().now() - self.target_pose_timestamp).nanoseconds / 1e9
            if age < self.target_timeout:
                self.get_logger().info(
                    f'Tag 3 found at alt={current_alt:.1f}m! '
                    f'Tag pose: x={self.target_pose.pose.position.x:.2f}, '
                    f'y={self.target_pose.pose.position.y:.2f}, '
                    f'z={self.target_pose.pose.position.z:.2f}')
                self.state = MissionState.APPROACH
                self.get_logger().info('State: SEARCH -> APPROACH')
                # Hold current position while we set up approach
                self.publish_position_setpoint(
                    self.vehicle_local_position.x,
                    self.vehicle_local_position.y,
                    current_z)
                return

        # Check if we've exceeded max search altitude
        if current_z < self.max_search_altitude:  # NED: more negative = higher
            self.get_logger().warn(
                f'Max search altitude reached ({current_alt:.1f}m). '
                f'Tag not found. Aborting - landing at current position.')
            self.state = MissionState.LAND
            self.get_logger().info('State: SEARCH -> LAND (abort)')
            return

        # Use velocity setpoints for a controlled, slow ascent.
        # Position setpoints made the drone climb too fast - at the sim's slow
        # real-time factor, the camera only gets ~1-2 frames/sec, so a fast
        # ascent can skip right past the altitude where the tag is visible.
        # Velocity control gives us a steady, predictable climb rate.
        self.publish_velocity_setpoint(0.0, 0.0, self.search_ascend_speed)

        # Log periodically
        if self.offboard_setpoint_counter % 60 == 0:  # Every 3 seconds
            self.get_logger().info(
                f'Searching... alt={current_alt:.1f}m '
                f'(max={-self.max_search_altitude:.0f}m)')

        self.offboard_setpoint_counter += 1

    def handle_approach(self):
        """
        APPROACH state: Fly horizontally toward tag 3 while holding altitude.

        Uses the tag's position from /target_pose (camera optical frame) to
        compute the tag's world NED position, then flies toward it.
        When centered above the tag (XY error < threshold) -> DESCEND.
        If target is lost for too long -> abort to LAND.
        """
        # Set approach altitude on first entry
        if self.approach_altitude is None:
            self.approach_altitude = self.vehicle_local_position.z
            self.get_logger().info(
                f'Approach altitude locked at {-self.approach_altitude:.1f}m')

        # Use the stored tag world position (computed at detection time).
        # If we've never had a detection, hold position.
        if self.tag_world_x is None:
            self.publish_position_setpoint(
                self.vehicle_local_position.x,
                self.vehicle_local_position.y,
                self.approach_altitude)
            self.offboard_setpoint_counter += 1
            return

        # Fly toward the tag's fixed world position at the locked altitude
        self.publish_position_setpoint(
            self.tag_world_x, self.tag_world_y, self.approach_altitude)

        # Check if we're centered above the tag
        dx = self.vehicle_local_position.x - self.tag_world_x
        dy = self.vehicle_local_position.y - self.tag_world_y
        xy_error = math.sqrt(dx * dx + dy * dy)

        if self.offboard_setpoint_counter % 40 == 0:
            fresh = "fresh" if self.is_target_fresh() else "stale"
            self.get_logger().info(
                f'Approaching tag... XY error={xy_error:.2f}m '
                f'(threshold={self.approach_centered_threshold}m) '
                f'target=({self.tag_world_x:.1f}, {self.tag_world_y:.1f}) '
                f'[{fresh}]')

        if xy_error < self.approach_centered_threshold:
            self.get_logger().info(
                f'Centered above tag! XY error={xy_error:.2f}m. '
                f'Starting descent.')
            self.state = MissionState.DESCEND
            self.get_logger().info('State: APPROACH -> DESCEND')

        self.offboard_setpoint_counter += 1

    def handle_descend(self):
        """
        DESCEND state: Descend slowly while maintaining XY centering above tag.

        Uses velocity setpoints: constant descent rate + P-controller for XY.
        When low enough -> LAND.
        If target lost -> hold position (tag should reappear as we're above it).
        """
        current_z = self.vehicle_local_position.z
        current_alt = -current_z

        # Use stored tag world position for XY centering.
        # New detections during descent will update it automatically.
        if self.tag_world_x is None:
            self.publish_position_setpoint(
                self.vehicle_local_position.x,
                self.vehicle_local_position.y,
                current_z)
            self.offboard_setpoint_counter += 1
            return

        # P-controller for XY velocity to stay centered
        dx = self.tag_world_x - self.vehicle_local_position.x
        dy = self.tag_world_y - self.vehicle_local_position.y
        vx = self.descent_p_gain * dx
        vy = self.descent_p_gain * dy

        # Clamp XY velocity
        vel_mag = math.sqrt(vx * vx + vy * vy)
        if vel_mag > self.approach_max_vel:
            vx = vx / vel_mag * self.approach_max_vel
            vy = vy / vel_mag * self.approach_max_vel

        # Descend at constant rate (positive vz = downward in NED)
        vz = self.descent_speed

        self.publish_velocity_setpoint(vx, vy, vz)

        if self.offboard_setpoint_counter % 40 == 0:
            xy_error = math.sqrt(dx * dx + dy * dy)
            self.get_logger().info(
                f'Descending... alt={current_alt:.1f}m, '
                f'XY error={xy_error:.2f}m, vel=({vx:.1f},{vy:.1f},{vz:.1f})')

        # Check if we're close enough to the ground to land
        if current_z > self.land_altitude:  # NED: more positive = lower
            self.get_logger().info(
                f'Low enough to land! alt={current_alt:.1f}m')
            self.state = MissionState.LAND
            self.get_logger().info('State: DESCEND -> LAND')

        self.offboard_setpoint_counter += 1

    def handle_land(self):
        """
        LAND state: Command PX4 to land and then disarm.
        """
        # Send land command repeatedly until PX4 processes it
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_NAV_LAND)

        # Also keep sending a low position setpoint as fallback
        self.publish_position_setpoint(
            self.vehicle_local_position.x,
            self.vehicle_local_position.y,
            0.0)  # Ground level in NED

        # Check if we've landed (arming state goes back to standby)
        if self.vehicle_status.arming_state == 1:
            self.get_logger().info('Landed and disarmed! Mission complete!')
            self.state = MissionState.DONE
            self.get_logger().info('State: LAND -> DONE')
            return

        if self.offboard_setpoint_counter % 40 == 0:
            self.get_logger().info(
                f'Landing... alt={-self.vehicle_local_position.z:.1f}m')

        self.offboard_setpoint_counter += 1

    # ---- Helper methods ----

    def is_target_fresh(self):
        """Check if we have a recent target_pose detection."""
        if self.target_pose_timestamp is None:
            return False
        age = (self.get_clock().now() - self.target_pose_timestamp).nanoseconds / 1e9
        return age < self.target_timeout

    def publish_offboard_control_mode(self):
        """Tell PX4 we're controlling via position or velocity setpoints."""
        msg = OffboardControlMode()
        # Enable both position and velocity - PX4 uses whichever has valid values
        # in the TrajectorySetpoint (non-NaN values)
        msg.position = True
        msg.velocity = True
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_pub.publish(msg)

    def publish_position_setpoint(self, x, y, z, yaw=0.0):
        """Send a position setpoint in NED frame."""
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.velocity = [float('nan'), float('nan'), float('nan')]
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        msg.yaw = yaw
        msg.yawspeed = float('nan')
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_pub.publish(msg)

    def publish_velocity_setpoint(self, vx, vy, vz, yaw=0.0):
        """Send a velocity setpoint in NED frame."""
        msg = TrajectorySetpoint()
        msg.position = [float('nan'), float('nan'), float('nan')]
        msg.velocity = [vx, vy, vz]
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        msg.yaw = yaw
        msg.yawspeed = float('nan')
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_pub.publish(msg)

    def publish_vehicle_command(self, command, **params):
        """Send a one-shot command to PX4."""
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = params.get('param1', 0.0)
        msg.param2 = params.get('param2', 0.0)
        msg.param3 = params.get('param3', 0.0)
        msg.param4 = params.get('param4', 0.0)
        msg.param5 = params.get('param5', 0.0)
        msg.param6 = params.get('param6', 0.0)
        msg.param7 = params.get('param7', 0.0)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_pub.publish(msg)

    def arm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0)
        self.get_logger().info('Arm command sent')

    def disarm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=0.0)
        self.get_logger().info('Disarm command sent')

    def set_offboard_mode(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,
            param2=6.0)
        self.get_logger().info('Offboard mode command sent')


def main(args=None):
    rclpy.init(args=args)
    node = ArucoMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
