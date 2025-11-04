# pid_runner.py -----------------------------------------------------------
# Spawns a turtle named 'ceg_turtle' at the same start point as draw_path
# and drives it along the predefined waypoints using PID control.
# Logs all motion data to pid_run_log.csv for later plotting.
# -------------------------------------------------------------------------
import rclpy
from rclpy.node import Node
from turtlesim.srv import Spawn, Kill
from turtlesim.msg import Pose
from geometry_msgs.msg import Twist
import math, time, csv

def wrap_to_pi(angle):
    """Wrap angle to [-pi, pi]."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


class PIDRunner(Node):
    def __init__(self):
        super().__init__('pid_runner')

        # === waypoints (don't change) ===
        self.waypoints = [
            (1.2, 1.2),
            (9.0, 2.0),
            (2.0, 3.5),
            (8.5, 5.0),
            (2.5, 6.5),
            (9.5, 8.0),
            (4.0, 9.5),
            (2.0, 10.0)
        ]
        
        self.completed = False

        self.start_point = self.waypoints[0]
        self.end_point   = self.waypoints[-1]

        # === control parameters ===
        self.dt = 0.05
        self.goal_tol = 0.12
        # TODO: distance PID - tune the kp, ki and kd to ensure that your turtle follow the path
        self.kp_rho, self.ki_rho, self.kd_rho = 1, 0.0, 0.0
        # TODO: heading PID - tune the kp, ki and kd to ensure that your turtle makes the correct turn
        self.kp_alpha, self.ki_alpha, self.kd_alpha = 1.0, 0.0, 0.0
        # limits
        self.v_limit, self.w_limit = 5.0, 5.0

        # === state ===
        self.pose = Pose()
        self.seg_idx = 0
        self.prev_rho = 0.0
        self.int_rho = 0.0
        self.prev_alpha = 0.0
        self.int_alpha = 0.0

        # === service & topic setup ===
        self.spawn_cli = self.create_client(Spawn, '/spawn')
        self.kill_cli  = self.create_client(Kill,  '/kill')
        self._prepare_turtle()

        self.sub_pose = self.create_subscription(Pose, '/ceg_turtle/pose', self.pose_cb, 10)
        self.pub_cmd  = self.create_publisher(Twist, '/ceg_turtle/cmd_vel', 10)

        # === csv logging ===
        self.start_time = time.time()
        self.csv = open('pid_run_log.csv', 'w', newline='')
        self.log = csv.writer(self.csv)
        self.log.writerow([
            'time','x','y','theta',
            'x_ref','y_ref','rho','alpha',
            'v','w','segment'
        ])

        # === timer ===
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info("🚀 PID Runner started.")

    # ------------------------------------------------------------------
    # setup
    # ------------------------------------------------------------------
    def _prepare_turtle(self):
        """Remove existing ceg_turtle and spawn a new one at the start."""
        # ensure services
        for cli, name in [(self.spawn_cli, '/spawn'), (self.kill_cli, '/kill')]:
            cli.wait_for_service(timeout_sec=5.0)

        # kill if exists
        try:
            req = Kill.Request(); req.name = 'ceg_turtle'
            fut = self.kill_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut)
        except Exception:
            pass

        # spawn new turtle
        sx, sy = self.start_point
        req = Spawn.Request()
        req.x = float(sx)
        req.y = float(sy)
        req.theta = 0.0
        req.name = 'ceg_turtle'
        fut = self.spawn_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        self.get_logger().info(f"Spawned ceg_turtle at start ({sx:.2f}, {sy:.2f})")

    # ------------------------------------------------------------------
    # callbacks
    # ------------------------------------------------------------------
    def pose_cb(self, msg: Pose):
        self.pose = msg

    # ------------------------------------------------------------------
    # control loop
    # ------------------------------------------------------------------
    def control_loop(self):
        if self.completed:
            return
    
        if len(self.waypoints) < 2:
            return

        if self.seg_idx >= len(self.waypoints):
            self._finish()
            return

        x_ref, y_ref = self.waypoints[self.seg_idx]
        dx = x_ref - self.pose.x
        dy = y_ref - self.pose.y
        rho = math.sqrt(dx*dx + dy*dy)
        alpha = wrap_to_pi(math.atan2(dy, dx) - self.pose.theta)

        # advance to next point when close enough
        if rho < self.goal_tol:
            self.seg_idx += 1
            if self.seg_idx >= len(self.waypoints):
                self._finish()
                return
            return

        # --- PID distance control ---
        d_rho = (rho - self.prev_rho) / self.dt
        self.int_rho += rho * self.dt
        v = (self.kp_rho * rho +
             self.ki_rho * self.int_rho +
             self.kd_rho * d_rho)
        
        # TODO: you may need to do something when the turtle needs to make the turn
        
        self.prev_rho = rho

        # --- PID heading control ---
        d_alpha = (alpha - self.prev_alpha) / self.dt
        self.int_alpha += alpha * self.dt
        w = (self.kp_alpha * alpha +
             self.ki_alpha * self.int_alpha +
             self.kd_alpha * d_alpha)
        self.prev_alpha = alpha

        # --- limit commands ---
        v = max(min(v, self.v_limit), -self.v_limit)
        w = max(min(w, self.w_limit), -self.w_limit)

        # publish velocity
        cmd = Twist(); cmd.linear.x = v; cmd.angular.z = w
        self.pub_cmd.publish(cmd)

        # log
        t = time.time() - self.start_time
        self.log.writerow([
            f"{t:.3f}", f"{self.pose.x:.3f}", f"{self.pose.y:.3f}", f"{self.pose.theta:.3f}",
            f"{x_ref:.3f}", f"{y_ref:.3f}", f"{rho:.3f}", f"{alpha:.3f}",
            f"{v:.3f}", f"{w:.3f}", self.seg_idx
        ])

    # ------------------------------------------------------------------
    # stop + timing
    # ------------------------------------------------------------------
    def _finish(self):
        if self.completed:
            return
        self.completed = True
    
        """Stop the turtle and record total time."""
        total_time = time.time() - self.start_time
        
        # cancel timer so control_loop won't fire again
        try:
            self.timer.cancel()
        except Exception:
            pass
    
        self.pub_cmd.publish(Twist())  # stop
        self.get_logger().info(f"🏁 Path completed in {total_time:.2f} seconds.")
        self.csv.close()


# ----------------------------------------------------------------------
def main():
    rclpy.init()
    node = PIDRunner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
