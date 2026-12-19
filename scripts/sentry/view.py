"""Send reduced copies only to desktop RViz. Never publish navigation inputs."""
import time
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2

rclpy.init()
n = rclpy.create_node('sentry_view')
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
grid = n.create_publisher(OccupancyGrid, '/preview/global_costmap', latched)
cloud = n.create_publisher(PointCloud2, '/preview/cloud', sensor)
last_grid = last_cloud = 0.

def reduce_map(msg):
    global last_grid
    if time.monotonic()-last_grid < 0.5:
        return
    last_grid = time.monotonic()
    h, w = msg.info.height, msg.info.width
    k = 5
    if min(h,w)<k:
        return
    data = np.frombuffer(msg.data,dtype=np.int8).reshape(h,w)
    rows, cols = h//k,w//k
    cells = data[:rows*k,:cols*k].reshape(rows,k,cols,k).max(axis=(1,3))
    msg.info.width, msg.info.height = cols, rows
    msg.info.resolution *= k
    msg.data = type(msg.data)("b", cells.tobytes())
    grid.publish(msg)

def relay_cloud(msg):
    global last_cloud
    if time.monotonic()-last_cloud >= 0.18:
        last_cloud = time.monotonic()
        cloud.publish(msg)

n.create_subscription(OccupancyGrid,'/global_costmap/costmap',reduce_map,latched)
n.create_subscription(PointCloud2,'/livox/lidar_filtered',relay_cloud,sensor)
# A late RViz subscriber may discard the initial grid after TF expires.
# Reassemble deltas on the robot and deliver a current complete grid.
from map_msgs.msg import OccupancyGridUpdate
local = n.create_publisher(OccupancyGrid, '/preview/local_costmap', latched)
snapshot = None
last_local = 0.

def full(msg):
    global snapshot
    snapshot = msg
    local.publish(msg)

def delta(msg):
    global last_local
    if snapshot is None:
        return
    w, h = snapshot.info.width, snapshot.info.height
    x, y = msg.x, msg.y
    if x < 0 or y < 0 or x+msg.width>w or y+msg.height>h:
        return
    pixels = np.frombuffer(snapshot.data,dtype=np.int8).reshape(h,w)
    pixels[y:y+msg.height,x:x+msg.width] = np.frombuffer(msg.data,dtype=np.int8).reshape(msg.height,msg.width)
    if time.monotonic()-last_local > 0.2:
        snapshot.header.stamp = msg.header.stamp
        local.publish(snapshot)
        last_local = time.monotonic()

n.create_subscription(OccupancyGrid,'/local_costmap/costmap',full,latched)
n.create_subscription(OccupancyGridUpdate,'/local_costmap/costmap_updates',delta,10)
rclpy.spin(n)
