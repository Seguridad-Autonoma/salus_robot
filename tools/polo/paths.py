import rclpy, time
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Path, Odometry

rclpy.init()
n = rclpy.create_node("polo_display")
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
paths = {}


def listen(name, topic, quality):
    pub = n.create_publisher(Path, "/polo_view/" + name, q)

    def update(p):
        if name not in paths or time.monotonic() - paths[name] > 8:
            print(name, p.header.frame_id, len(p.poses), flush=True)
            paths[name] = time.monotonic()
        pub.publish(p)

    n.create_subscription(Path, topic, update, quality)


listen("mission", "/route_executor/mission_path", q)
listen("controller", "/received_global_plan", 10)
listen("plan", "/plan", 10)
last = 0


def position(m):
    global last
    if time.monotonic() - last > 3:
        last = time.monotonic()
        print(
            "xy",
            round(m.pose.pose.position.x, 2),
            round(m.pose.pose.position.y, 2),
            flush=True,
        )


n.create_subscription(Odometry, "/simulation/ground_truth", position, 10)
rclpy.spin(n)
