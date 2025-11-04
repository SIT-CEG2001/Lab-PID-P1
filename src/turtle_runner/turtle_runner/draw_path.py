# draw_path.py
# ---------------------------------------------------------------------
# Draws a thick, challenging path in turtlesim immediately on launch.
# - Uses a dedicated turtle "path_turtle" to draw the line.
# - Marks start (green) and end (red) points.
# - Avoids stray lines by turning pen off before initial teleport.
# - All service calls are blocking to ensure reliability.
#
# Run: (with turtlesim_node already running)
#   ros2 run turtle_runner draw_path
# ---------------------------------------------------------------------

# draw_path.py — draw BLACK path, leave NO turtles on screen afterwards.
import rclpy
from rclpy.node import Node
from turtlesim.srv import Spawn, Kill, SetPen, TeleportAbsolute, TeleportRelative
from std_srvs.srv import Empty

class PathDrawer(Node):
    def __init__(self):
        super().__init__('draw_path')

        # --- Services ---
        self.clear_cli = self.create_client(Empty, '/clear')
        self.spawn_cli = self.create_client(Spawn, '/spawn')
        self.kill_cli  = self.create_client(Kill,  '/kill')

        # --- Config ---
        self.path_turtle_name = 'path_turtle'
        self.path_color       = (0, 0, 0)   # BLACK path
        self.pen_width        = 8
        self.marker_width     = 10
        self.remove_all_turtles_after = True  # <- set False to keep turtle1

        # Challenging path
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

        start = self.waypoints[0]; end = self.waypoints[-1]
        self.get_logger().info(f"🟢 Path START at ({start[0]:.2f}, {start[1]:.2f})")
        self.get_logger().info(f"🔴 Path END   at ({end[0]:.2f}, {end[1]:.2f})")

        self._wait_for_services()
        self._prepare_canvas_and_draw()

    # ---------- utils ----------
    def _wait_for_services(self):
        for cli, name in [(self.clear_cli,'/clear'),(self.spawn_cli,'/spawn'),(self.kill_cli,'/kill')]:
            if not cli.wait_for_service(5.0):
                raise RuntimeError(f"Service {name} not available. Start turtlesim_node first.")

    def _kill(self, name):
        try:
            req = Kill.Request(); req.name = name
            fut = self.kill_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut)
            self.get_logger().info(f" - Killed: {name}")
        except Exception:
            pass

    def _list_known_turtles_and_kill_all(self):
        # turtlesim doesn't expose a list API; kill the common ones we use.
        self.get_logger().info("Cleaning up any existing turtles...")
        for n in ('turtle1', self.path_turtle_name, 'start_marker', 'end_marker'):
            self._kill(n)

    def _spawn(self, name, x, y, theta=0.0):
        req = Spawn.Request()
        req.x = float(x); req.y = float(y); req.theta = float(theta); req.name = name
        fut = self.spawn_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        if fut.result():
            self.get_logger().info(f"Spawned: {fut.result().name} @ ({x:.2f},{y:.2f})")
        else:
            self.get_logger().error(f"Failed to spawn {name}")

    def _set_pen(self, name, r, g, b, width=3, off=False):
        cli = self.create_client(SetPen, f'/{name}/set_pen'); cli.wait_for_service(3.0)
        req = SetPen.Request()
        req.r=int(r); req.g=int(g); req.b=int(b); req.width=int(width); req.off=1 if off else 0
        fut = cli.call_async(req); rclpy.spin_until_future_complete(self, fut)

    def _tele_abs(self, name, x, y, theta=0.0):
        cli = self.create_client(TeleportAbsolute, f'/{name}/teleport_absolute'); cli.wait_for_service(3.0)
        req = TeleportAbsolute.Request(); req.x=float(x); req.y=float(y); req.theta=float(theta)
        fut = cli.call_async(req); rclpy.spin_until_future_complete(self, fut)

    def _tele_rel(self, name, linear, angular=0.0):
        cli = self.create_client(TeleportRelative, f'/{name}/teleport_relative'); cli.wait_for_service(3.0)
        req = TeleportRelative.Request(); req.linear=float(linear); req.angular=float(angular)
        fut = cli.call_async(req); rclpy.spin_until_future_complete(self, fut)

    # ---------- main flow ----------
    def _prepare_canvas_and_draw(self):
        # clear ink & remove all turtles first
        self.clear_cli.call_async(Empty.Request())
        self._list_known_turtles_and_kill_all()

        # draw using a dedicated turtle
        self._spawn(self.path_turtle_name, 1.5, 1.5, 0.0)
        # ensure services up
        self.create_client(SetPen, f'/{self.path_turtle_name}/set_pen').wait_for_service(3.0)

        # pen off → move to start → pen on → draw → pen off
        sx, sy = self.waypoints[0]
        self._set_pen(self.path_turtle_name, *self.path_color, width=self.pen_width, off=True)
        self._tele_abs(self.path_turtle_name, sx, sy)
        self._set_pen(self.path_turtle_name, *self.path_color, width=self.pen_width, off=False)
        for (x, y) in self.waypoints[1:]:
            self._tele_abs(self.path_turtle_name, x, y)
        self._set_pen(self.path_turtle_name, *self.path_color, width=self.pen_width, off=True)

        # markers as dots
        self._spawn_marker('start_marker', self.waypoints[0], (0,255,0))
        self._spawn_marker('end_marker',   self.waypoints[-1], (255,0,0))

        # remove turtles so only ink remains
        if self.remove_all_turtles_after:
            self._list_known_turtles_and_kill_all()
            self.get_logger().info("🧽 All turtles removed. Path ink remains.")
        else:
            self.get_logger().info("✅ Path drawn. Turtles left visible.")

    def _spawn_marker(self, name, pos, color):
        x, y = pos
        self._kill(name)
        self._spawn(name, x, y, 0.0)
        self._set_pen(name, color[0], color[1], color[2], width=self.marker_width, off=False)
        self._tele_rel(name, 0.01)  # tiny stroke = dot
        self._set_pen(name, color[0], color[1], color[2], width=self.marker_width, off=True)

def main():
    rclpy.init()
    node = PathDrawer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
