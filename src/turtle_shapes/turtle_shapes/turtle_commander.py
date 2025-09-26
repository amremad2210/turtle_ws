import math
import time
from typing import List, Tuple

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String
from std_srvs.srv import Empty
from turtlesim.srv import SetPen, TeleportAbsolute

Point = Tuple[float, float]

WORLD = 11.0
MARGIN = 1.0

def normalize(points: List[Point]) -> List[Point]:
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    minx, maxx = min(xs), max(xs)
    miny, maxy = min(ys), max(ys)
    sx = (WORLD - 2*MARGIN) / (maxx - minx)
    sy = (WORLD - 2*MARGIN) / (maxy - miny)
    s = min(sx, sy)
    tx = MARGIN - minx * s
    ty = MARGIN - miny * s
    return [(x*s + tx, y*s + ty) for (x, y) in points]

def heart_points(n=600) -> List[Point]:
    pts = []
    for i in range(n):
        t = 2*math.pi * i / (n-1)
        x = 16*math.sin(t)**3
        y = 13*math.cos(t) - 5*math.cos(2*t) - 2*math.cos(3*t) - math.cos(4*t)
        pts.append((x, y))
    return normalize(pts)

def rose_points(k=5, n=1200) -> List[Point]:
    pts = []
    for i in range(n):
        t = 2*math.pi * i / (n-1)
        r = math.cos(k * t)
        x = r * math.cos(t)
        y = r * math.sin(t)
        pts.append((x, y))
    return normalize(pts)


def star_points(points=5, R=1.0, r=0.42) -> List[Point]:
    pts = []
    for i in range(2*points+1):
        ang = i * math.pi / points
        rad = R if i % 2 == 0 else r
        x = rad * math.cos(ang)
        y = rad * math.sin(ang)
        pts.append((x, y))
    return normalize(pts)

def infinity_points(a=1.0, n=1000) -> List[Point]:
    # Lemniscate of Bernoulli (polar: r^2 = a^2 cos(2θ))
    pts = []
    for i in range(n):
        t = 2*math.pi * i/(n-1)
        r2 = a*a*math.cos(2*t)
        r = math.sqrt(max(r2, 0.0))
        x = r*math.cos(t)
        y = r*math.sin(t)
        pts.append((x, y))
    return normalize(pts)

def lissajous_points(A=1.0, B=1.0, a=3, b=2, delta=math.pi/2, n=1200) -> List[Point]:
    pts = []
    for i in range(n):
        t = 2*math.pi * i/(n-1)
        x = A*math.sin(a*t + delta)
        y = B*math.sin(b*t)
        pts.append((x, y))
    return normalize(pts)

def spiral_points(turns=3.0, n=1400) -> List[Point]:
    # Archimedean: r = k * t
    k = 0.15
    pts = []
    for i in range(n):
        t = (turns*2*math.pi) * i/(n-1)
        r = k*t
        x = r*math.cos(t)
        y = r*math.sin(t)
        pts.append((x, y))
    return normalize(pts)

def polygon_points(sides=6, R=1.0) -> List[Point]:
    pts = []
    for i in range(sides+1):
        ang = 2*math.pi*i/sides
        pts.append((R*math.cos(ang), R*math.sin(ang)))
    return normalize(pts)

# --- Cardioid (heart-like, symmetric) ---
def cardioid_points(a=1.0, n=1000):
    pts = []
    for i in range(n):
        t = 2*math.pi*i/(n-1)
        r = a*(1 - math.cos(t))          # r = a(1 - cos t)
        x = r*math.cos(t)
        y = r*math.sin(t)
        pts.append((x, y))
    return normalize(pts)

# --- Astroid (rounded 4-point star) ---
def astroid_points(n=1000):
    pts = []
    for i in range(n):
        t = 2*math.pi*i/(n-1)
        x = math.cos(t)**3               # x = cos^3 t
        y = math.sin(t)**3               # y = sin^3 t
        pts.append((x, y))
    return normalize(pts)

# --- Superellipse / Squircle (p controls “squareness”) ---
def superellipse_points(a=1.0, b=1.0, p=4.0, n=1000):
    # |x/a|^p + |y/b|^p = 1
    pts = []
    for i in range(n):
        t = 2*math.pi*i/(n-1)
        ct, st = math.cos(t), math.sin(t)
        x = a * math.copysign(abs(ct)**(2.0/p), ct)
        y = b * math.copysign(abs(st)**(2.0/p), st)
        pts.append((x, y))
    return normalize(pts)

# --- Lemniscate of Gerono (figure-8) ---
def lemniscate_gerono_points(n=1200):
    pts = []
    for i in range(n):
        t = 2*math.pi*i/(n-1)
        x = math.cos(t)
        y = math.sin(t)*math.cos(t)      # y = sin t cos t = 0.5 sin(2t)
        pts.append((x, y))
    return normalize(pts)

# --- Epitrochoid (Spirograph-like) ---
def epitrochoid_points(R=1.0, r=0.3, d=0.7, n=1800):
    # Rolling circle outside: (R+r) angle ratio
    pts = []
    for i in range(n):
        t = 2*math.pi*i/(n-1)
        k = (R + r) / r
        x = (R + r)*math.cos(t) - d*math.cos(k*t)
        y = (R + r)*math.sin(t) - d*math.sin(k*t)
        pts.append((x, y))
    return normalize(pts)

# --- Hypotrochoid (another spirograph) ---
def hypotrochoid_points(R=1.0, r=0.35, d=0.6, n=1800):
    # Rolling circle inside
    pts = []
    for i in range(n):
        t = 2*math.pi*i/(n-1)
        k = (R - r) / r
        x = (R - r)*math.cos(t) + d*math.cos(k*t)
        y = (R - r)*math.sin(t) - d*math.sin(k*t)
        pts.append((x, y))
    return normalize(pts)

# --- Butterfly Curve (pretty & famous) ---
def butterfly_points(n=6000):
    pts = []
    for i in range(n):
        t = 12*math.pi*i/(n-1)           # multiple lobes
        e = math.e
        r = math.exp(math.sin(t)) - 2*math.cos(4*t) + (math.sin((2*t - math.pi)/24))**5
        x = r*math.cos(t)
        y = r*math.sin(t)
        pts.append((x, y))
    return normalize(pts)



class TurtleCommander(Node):
    def __init__(self):
        super().__init__('turtleCommander')

        # Subscribers
        self.create_subscription(String, 'shape', self.on_shape, 10)

        # Service clients
        self.pen_cli = self.create_client(SetPen, '/turtle1/set_pen')
        self.teleport_cli = self.create_client(TeleportAbsolute, '/turtle1/teleport_absolute')
        self.clear_cli = self.create_client(Empty, '/clear')

        for cli, name in [(self.pen_cli, 'set_pen'),
                          (self.teleport_cli, 'teleport_absolute'),
                          (self.clear_cli, 'clear')]:
            while not cli.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f'waiting for {name} service...')

        self._drawing = False
        self.get_logger().info("turtleCommander ready. Awaiting 'shape' commands.")

    # ---- helpers ----
    def set_pen(self, r, g, b, width=3, off=0):
        req = SetPen.Request(r=r, g=g, b=b, width=width, off=off)
        self.pen_cli.call_async(req)

    def teleport(self, x, y, theta):
        req = TeleportAbsolute.Request(x=float(x), y=float(y), theta=float(theta))
        self.teleport_cli.call_async(req)

    def clear(self):
        self.clear_cli.call_async(Empty.Request())

    def draw_polyline(self, pts: List[Point], speed_delay=0.004):
        if not pts: return
        # Move (pen up) to start
        self.set_pen(0, 0, 0, width=3, off=1)
        self.teleport(pts[0][0], pts[0][1], 0.0)
        time.sleep(0.02)
        # Pen down, color
        self.set_pen(34, 197, 94, width=3, off=0)  # green-ish
        time.sleep(0.02)
        # Draw by teleporting along the path with heading
        px, py = pts[0]
        for (x, y) in pts[1:]:
            yaw = math.atan2(y - py, x - px)
            self.teleport(x, y, yaw)
            px, py = x, y
            time.sleep(speed_delay)


   
    # ---- callback ----
    def on_shape(self, msg: String):
        cmd = msg.data.strip().lower()
        if self._drawing and cmd not in ('stop', 'clear'):
            self.get_logger().warn("Already drawing. Send 'stop' or wait…")
            return

        if cmd == 'stop':
            self._drawing = False
            self.set_pen(0,0,0,off=1)  # pen up
            self.get_logger().info("Stopped.")
            return

        if cmd == 'clear':
            self.clear()
            self.get_logger().info("Cleared.")
            return

        self._drawing = True
        self.clear()

        if cmd == 'heart':
            color = (239, 68, 68)  # red-ish
            self.set_pen(*color, width=3, off=0)
            pts = heart_points()
            self.get_logger().info("Drawing HEART…")
            self.draw_polyline(pts)

        elif cmd == 'rose':
            color = (99, 102, 241)  # blue/purple
            self.set_pen(*color, width=3, off=0)
            pts = rose_points(k=5)
            self.get_logger().info("Drawing 5-petal ROSE…")
            self.draw_polyline(pts)

        elif cmd == 'star':
            color = (234, 179, 8)   # yellow
            self.set_pen(*color, width=3, off=0)
            pts = star_points(points=5)
            self.get_logger().info("Drawing STAR…")
            self.draw_polyline(pts)

        elif cmd == 'infinity':
            self._drawing = True
            self.clear()
            self.set_pen(14, 165, 233, width=3, off=0)  # cyan
            self.get_logger().info("Drawing INFINITY…")
            self.draw_polyline(infinity_points(), speed_delay=0.003)
            self._drawing = False
            self.get_logger().info("Done.")
            return

        elif cmd == 'lissajous':
            self._drawing = True
            self.clear()
            self.set_pen(99, 102, 241, width=3, off=0)  # purple
            self.get_logger().info("Drawing LISSAJOUS (a=3,b=2)…")
            self.draw_polyline(lissajous_points(a=3,b=2,delta=math.pi/2), speed_delay=0.003)
            self._drawing = False
            self.get_logger().info("Done.")
            return

        elif cmd == 'spiral':
            self._drawing = True
            self.clear()
            self.set_pen(234, 179, 8, width=3, off=0)  # yellow
            self.get_logger().info("Drawing SPIRAL…")
            self.draw_polyline(spiral_points(turns=3.0), speed_delay=0.0015)
            self._drawing = False
            self.get_logger().info("Done.")
            return

        elif cmd == 'hexagon':
            self._drawing = True
            self.clear()
            self.set_pen(34, 197, 94, width=3, off=0)  # green
            self.get_logger().info("Drawing HEXAGON…")
            self.draw_polyline(polygon_points(sides=6), speed_delay=0.003)
            self._drawing = False
            self.get_logger().info("Done.")
            return
        
        elif cmd == 'cardioid':
            self._drawing = True; self.clear()
            self.set_pen(239, 68, 68, width=3, off=0)      # red
            self.get_logger().info("Drawing CARDIOID…")
            self.draw_polyline(cardioid_points(), speed_delay=0.003)
            self._drawing = False; self.get_logger().info("Done."); 
            return

        elif cmd == 'astroid':
            self._drawing = True; self.clear()
            self.set_pen(234, 179, 8, width=3, off=0)      # yellow
            self.get_logger().info("Drawing ASTROID…")
            self.draw_polyline(astroid_points(), speed_delay=0.003)
            self._drawing = False; self.get_logger().info("Done."); 
            return

        elif cmd == 'squircle':
            self._drawing = True; self.clear()
            self.set_pen(34, 197, 94, width=3, off=0)      # green
            self.get_logger().info("Drawing SUPERELLIPSE (squircle)…")
            self.draw_polyline(superellipse_points(p=4.0), speed_delay=0.003)
            self._drawing = False; self.get_logger().info("Done."); 
            return

        elif cmd == 'gerono':
            self._drawing = True; self.clear()
            self.set_pen(14, 165, 233, width=3, off=0)     # cyan
            self.get_logger().info("Drawing LEMNISCATE OF GERONO…")
            self.draw_polyline(lemniscate_gerono_points(), speed_delay=0.003)
            self._drawing = False; self.get_logger().info("Done."); 
            return

        elif cmd == 'epitrochoid':
            self._drawing = True; self.clear()
            self.set_pen(99, 102, 241, width=3, off=0)     # purple
            self.get_logger().info("Drawing EPITROCHOID…")
            self.draw_polyline(epitrochoid_points(R=1.0, r=0.28, d=0.75), speed_delay=0.0018)
            self._drawing = False; self.get_logger().info("Done."); 
            return

        elif cmd == 'hypotrochoid':
            self._drawing = True; self.clear()
            self.set_pen(168, 85, 247, width=3, off=0)     # violet
            self.get_logger().info("Drawing HYPOTROCHOID…")
            self.draw_polyline(hypotrochoid_points(R=1.0, r=0.33, d=0.55), speed_delay=0.0018)
            self._drawing = False; self.get_logger().info("Done."); 
            return

        elif cmd == 'butterfly':
            self._drawing = True; self.clear()
            self.set_pen(244, 63, 94, width=3, off=0)      # pink/red
            self.get_logger().info("Drawing BUTTERFLY CURVE…")
            self.draw_polyline(butterfly_points(), speed_delay=0.0016)
            self._drawing = False; self.get_logger().info("Done."); 
            return



        else:
            self.get_logger().warn("Unknown shape. Use: heart | rose | star | infinity | lissajous | spiral | hexagon | smiley")
            self._drawing = False
            return

        self._drawing = False
        self.get_logger().info("Done.")

def main():
    rclpy.init()
    node = TurtleCommander()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
