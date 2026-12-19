"""Section 30.7: RD-2's offboard node as a real ROS 2 (rclpy) node, for PX4 v1.18.

NOT RUN on the build server (no ROS 2 for Debian 13, see labs/ch30/README.md). It does
what labs/ch30/offboard_lab.py does through plain DDS, with ROS 2's API, checked against
ROS 2 Jazzy's rclpy source. Needs ROS 2 Jazzy, px4_msgs built from the same PX4 version's
msg files, and the Micro XRCE-DDS Agent:  MicroXRCEAgent udp4 -p 8888
    ros2 run rd2_companion offboard_node --ros-args -p side_m:=10.0

The rules of Section 30.7 are in the code: stream OffboardControlMode and a setpoint at
10 Hz, with stamps from our clock, before asking for Offboard; check vehicle_status, not
only the ack; if our own input goes stale, ask PX4 to hold instead of sending old points.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       HistoryPolicy)
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
OFFBOARD, AUTO, LOITER = 6, 4, 3          # px4_custom_mode.h
NAV_OFFBOARD = 14                         # VehicleStatus.NAVIGATION_STATE_OFFBOARD


class Rd2Offboard(Node):
    def __init__(self):
        super().__init__("rd2_offboard")
        self.side = self.declare_parameter("side_m", 10.0).value
        self.alt = self.declare_parameter("alt_m", 5.0).value
        self.ocm = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", PX4_QOS)
        self.sp = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", PX4_QOS)
        self.cmd = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", PX4_QOS)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v4",
                                 self.on_status, PX4_QOS)
        self.create_subscription(VehicleLocalPosition,
                                 "/fmu/out/vehicle_local_position_v1",
                                 self.on_pos, PX4_QOS)
        self.status, self.pos, self.pos_time = None, None, None
        self.ticks, self.leg = 0, 0
        self.create_timer(0.1, self.tick)            # 10 Hz, Section 30.7

    def now_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def on_status(self, msg):
        self.status = msg

    def on_pos(self, msg):
        self.pos, self.pos_time = msg, self.get_clock().now()

    def command(self, command, p1=0.0, p2=0.0, p3=0.0):
        m = VehicleCommand(command=command, param1=p1, param2=p2, param3=p3)
        m.target_system, m.target_component = 1, 1
        m.source_system, m.source_component = 1, 191       # R164: companion 1/191
        m.from_external, m.timestamp = True, self.now_us()
        self.cmd.publish(m)

    def target(self):
        """The square's corners in NED, metres from home; move on within 0.5 m."""
        s, z = self.side, -self.alt
        corners = [(0, 0, z), (s, 0, z), (s, s, z), (0, s, z), (0, 0, z)]
        c = corners[min(self.leg, len(corners) - 1)]
        if self.pos and abs(self.pos.x - c[0]) + abs(self.pos.y - c[1]) < 0.5:
            self.leg += 1
        return c

    def tick(self):
        stale = (self.pos_time is None or
                 (self.get_clock().now() - self.pos_time).nanoseconds > 5e8)
        if stale and self.ticks > 10:
            # our own input is old: ask PX4 to hold rather than send old setpoints
            self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, AUTO, LOITER)
            return
        t = self.now_us()
        self.ocm.publish(OffboardControlMode(position=True, timestamp=t))
        x, y, z = map(float, self.target())
        self.sp.publish(TrajectorySetpoint(position=[x, y, z], yaw=0.0,
                                           timestamp=t))
        self.ticks += 1
        if self.ticks == 10:                     # 10 setpoints first, then switch
            self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, OFFBOARD)
            self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        if self.ticks % 10 == 0 and self.status is not None:
            in_offboard = self.status.nav_state == NAV_OFFBOARD
            self.get_logger().info(f"leg {self.leg}, offboard {in_offboard}")


def main():
    rclpy.init()
    node = Rd2Offboard()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
