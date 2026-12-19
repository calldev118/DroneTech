"""Section 30.5: an action server sketch, "inspect this tower", for RD-2's companion.

NOT RUN on the build server (no ROS 2 here). Written against ROS 2 Jazzy's
rclpy.action.ActionServer (execute_callback, goal_handle.publish_feedback(),
.is_cancel_requested, .succeed(), .canceled()). The action type Inspect, with
goal (tower_id, radius_m), feedback (photos_taken, percent) and result (photos, ok), is
our own: rd2_interfaces/action/Inspect.action would hold

    string tower_id
    float32 radius_m
    ---
    uint32 photos
    bool ok
    ---
    uint32 photos_taken
    float32 percent
"""
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from rd2_interfaces.action import Inspect      # our own package, not built here


class InspectServer(Node):
    def __init__(self):
        super().__init__("rd2_inspect")
        self.server = ActionServer(self, Inspect, "inspect", self.execute)

    def execute(self, goal_handle):
        goal = goal_handle.request
        self.get_logger().info(f"inspecting {goal.tower_id} at {goal.radius_m} m")
        feedback, n = Inspect.Feedback(), 36            # a photo every 10 degrees
        for k in range(n):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return Inspect.Result(photos=k, ok=False)
            time.sleep(1.0)                         # stands for: fly, aim, shoot
            feedback.photos_taken, feedback.percent = k + 1, 100.0 * (k + 1) / n
            goal_handle.publish_feedback(feedback)
        goal_handle.succeed()
        return Inspect.Result(photos=n, ok=True)


def main():
    rclpy.init()
    rclpy.spin(InspectServer())


if __name__ == "__main__":
    main()
