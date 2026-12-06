#!/usr/bin/env python
"""Headless trial monitor (replication helper, python2/ROS Melodic).
Waits for the random map + odometry, sends one goal on /move_base_simple/goal,
then tracks the ground-truth odometry (/visual_slam/odom) until the drone reaches
the goal, collides, or times out. Prints one '[trial] {json}' line."""
import json, math, sys, time
import numpy as np
import rospy
from scipy.spatial import cKDTree
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2

rospy.init_node('trial_monitor')
goal = np.array([rospy.get_param('~gx', 19.0), rospy.get_param('~gy', 0.0), rospy.get_param('~gz', 1.0)])
timeout = rospy.get_param('~timeout', 60.0)
reach_tol = rospy.get_param('~reach_tol', 0.5)
coll_dist = rospy.get_param('~collision_dist', 0.1)   # map resolution
label = rospy.get_param('~label', '')

st = {'tree': None, 'pos': None, 'vel': None}
def cb_map(msg):
    if st['tree'] is None:
        pts = np.array(list(pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)))
        st['tree'] = cKDTree(pts); st['npts'] = len(pts)
def cb_odom(msg):
    p = msg.pose.pose.position; v = msg.twist.twist.linear
    st['pos'] = np.array([p.x, p.y, p.z]); st['vel'] = np.array([v.x, v.y, v.z])
rospy.Subscriber('/map_generator/global_cloud', PointCloud2, cb_map)
rospy.Subscriber('/visual_slam/odom', Odometry, cb_odom)
pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1, latch=True)

t0 = time.time()
while not rospy.is_shutdown() and (st['tree'] is None or st['pos'] is None):
    if time.time() - t0 > 60: print('[trial] ' + json.dumps({'label': label, 'status': 'no_map_or_odom'})); sys.exit(2)
    time.sleep(0.1)
time.sleep(3.0)   # let the planner node finish initialising
# The SO(3) simulator starts at z=1 but, with no command, the drone drops to the ground before the first goal.
# Take off to ~takeoff_z with a hover PositionCommand (traj_server gains) so the planner starts from the air,
# as in the paper's flights. _takeoff_z:=0 keeps the upstream behaviour (start on the ground).
takeoff_z = rospy.get_param('~takeoff_z', 1.0)
got_traj = {'v': False}
def cb_traj(msg): got_traj['v'] = True
rospy.Subscriber('/planning/bspline', rospy.AnyMsg, cb_traj)
# Commanded trajectory (traj_server, 100 Hz): control cost int|a|^2 dt, jerk cost int|da/dt|^2 dt,
# and per-axis max commanded |v|, |a| (checks the iterative time adjustment's feasibility).
from quadrotor_msgs.msg import PositionCommand as _PC
cmd = {'on': False, 'prev': None, 'acc2': 0.0, 'jerk2': 0.0, 'vmax_ax': 0.0, 'amax_ax': 0.0, 'n': 0}
def cb_cmd(m):
    if not cmd['on'] or m.trajectory_id == 0: return
    t = m.header.stamp.to_sec(); a = np.array([m.acceleration.x, m.acceleration.y, m.acceleration.z])
    v = np.array([m.velocity.x, m.velocity.y, m.velocity.z])
    cmd['vmax_ax'] = max(cmd['vmax_ax'], float(np.max(np.abs(v)))); cmd['amax_ax'] = max(cmd['amax_ax'], float(np.max(np.abs(a))))
    if cmd['prev'] is not None:
        dt = t - cmd['prev'][0]
        if 1e-4 < dt < 0.1:
            cmd['acc2'] += float(a.dot(a)) * dt
            j = (a - cmd['prev'][1]) / dt; cmd['jerk2'] += float(j.dot(j)) * dt
    cmd['prev'] = (t, a); cmd['n'] += 1
rospy.Subscriber('/planning/pos_cmd', _PC, cb_cmd, queue_size=100)
if takeoff_z > 0:
    from quadrotor_msgs.msg import PositionCommand
    cpub = rospy.Publisher('/planning/pos_cmd', PositionCommand, queue_size=10)
    hold = st['pos'].copy(); hold[2] = takeoff_z
    def hover():
        c = PositionCommand(); c.header.stamp = rospy.Time.now(); c.header.frame_id = 'world'
        c.position.x, c.position.y, c.position.z = hold
        c.kx = [5.7, 5.7, 6.2]; c.kv = [3.4, 3.4, 4.0]; c.trajectory_flag = 1
        cpub.publish(c)
    t1 = time.time()
    while not rospy.is_shutdown() and time.time() - t1 < 15:
        hover(); time.sleep(0.01)
        if time.time() - t1 > 3 and abs(st['pos'][2] - takeoff_z) < 0.05 and np.linalg.norm(st['vel']) < 0.05: break
g = PoseStamped(); g.header.frame_id = 'world'; g.header.stamp = rospy.Time.now()
g.pose.position.x, g.pose.position.y, g.pose.position.z = goal; g.pose.orientation.w = 1.0
pub.publish(g)
if takeoff_z > 0:
    t1 = time.time()
    while not got_traj['v'] and time.time() - t1 < 5: hover(); time.sleep(0.01)
cmd['on'] = True
start = st['pos'].copy(); prev = start.copy()
t_goal = time.time(); t_move = None
length = 0.0; min_clear = 1e9; vmax = 0.0; status = 'timeout'
rate = rospy.Rate(50)
traj = []
while not rospy.is_shutdown():
    p, v = st['pos'].copy(), st['vel'].copy()
    sp = np.linalg.norm(v); vmax = max(vmax, sp)
    if t_move is None and sp > 0.1: t_move = time.time()
    length += np.linalg.norm(p - prev); prev = p
    d, idx = st['tree'].query(p); min_clear = min(min_clear, d)
    traj.append([round(time.time() - t_goal, 3)] + [round(x, 3) for x in p] + [round(d, 3)] + [round(x, 3) for x in st['tree'].data[idx]])
    if d < coll_dist: status = 'collision'; break
    if np.linalg.norm(p - goal) < reach_tol: status = 'reached'; break
    if time.time() - t_goal > timeout: break
    rate.sleep()
t_end = time.time(); cmd['on'] = False
res = {'label': label, 'status': status, 'start': [round(x, 2) for x in start],
       'final': [round(x, 2) for x in p], 'flight_time_s': round(t_end - (t_move or t_goal), 2),
       'path_length_m': round(length, 2), 'straight_m': round(float(np.linalg.norm(goal - start)), 2),
       'min_clearance_m': round(float(min_clear), 3), 'max_speed_mps': round(vmax, 2), 'map_points': st['npts'],
       'ctrl_cost_acc2': round(cmd['acc2'], 2), 'jerk2_integral': round(cmd['jerk2'], 2),
       'cmd_max_axis_vel': round(cmd['vmax_ax'], 2), 'cmd_max_axis_acc': round(cmd['amax_ax'], 2)}
out = rospy.get_param('~traj_csv', '')
if out:
    with open(out, 'w') as f:
        f.write('t,x,y,z,clearance,ox,oy,oz\n')
        for r in traj: f.write(','.join(str(v) for v in r) + '\n')
print('[trial] ' + json.dumps(res)); sys.stdout.flush()
sys.exit(0 if status == 'reached' else 1)
