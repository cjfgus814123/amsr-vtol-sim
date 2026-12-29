"""상자를 집게 바로 아래에 두고 닫은 뒤 5 m까지 올라가 상자가 따라오는지 본다."""
import argparse, math, subprocess, sys, time
import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rclpy.qos import qos_profile_sensor_data as SENSOR
from std_msgs.msg import Float64
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
ap = argparse.ArgumentParser()
for k in ('model', 'log', 'box'): ap.add_argument('--' + k)
ap.add_argument('--angle', type=float); ap.add_argument('--dx', type=float, default=0); ap.add_argument('--dy', type=float, default=0); ap.add_argument('--close', type=float); A = ap.parse_args()
rclpy.init(); n = rclpy.create_node('grip_test'); st = [State()]; G = {}
n.create_subscription(State, '/mavros/state', lambda m: st.__setitem__(0, m), SENSOR)
def on(m):
    for p in m.pose: G[p.name] = p
g = GzNode(); g.subscribe(Pose_V, '/world/default/dynamic_pose/info', on)
S = {i: n.create_publisher(Float64, f'/model/{A.model}/servo_{i}', 10) for i in (4, 5, 6)}
def spin(s):
    e = time.time() + s
    while time.time() < e: rclpy.spin_once(n, timeout_sec=.02)
def servo(i, v):
    for _ in range(5): S[i].publish(Float64(data=float(v))); spin(.05)
def call(t, name, **k):
    c = n.create_client(t, name); c.wait_for_service(30); f = c.call_async(t.Request(**k)); rclpy.spin_until_future_complete(n, f, timeout_sec=10); return f.result()
def rpy(q): return [round(math.degrees(v)) for v in (math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x**2+q.y**2)), math.asin(max(-1, min(1, 2*(q.w*q.y-q.z*q.x)))), math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2)))]
def show(t):
    b, a = G['test_box'], G[A.model]; print(f'{t:14s} 기체 z {a.position.z:.3f}  상자 z {b.position.z:.3f} 자세 {rpy(b.orientation)}  상자-기체 ({b.position.x-a.position.x:+.3f},{b.position.y-a.position.y:+.3f})', flush=True)
spin(12); servo(5, -1.2); servo(6, -1.2); spin(3)
a = math.radians(A.angle); cx, cy = -.3363+A.dx, A.dy; ox = cx-(.11*math.cos(a)-.06*math.sin(a)); oy = cy-(.11*math.sin(a)+.06*math.cos(a))
p = G[A.model].position
r = subprocess.run(['gz', 'service', '-s', '/world/default/create', '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req',
  f'sdf_filename: "file://{A.box}" name: "test_box" pose: {{position: {{x: {p.x+ox}, y: {p.y+oy}, z: 0.002}} orientation: {{z: {math.sin(a/2)}, w: {math.cos(a/2)}}}}}'], capture_output=True, text=True); print(r.stdout.strip())
spin(3); show('놓은 뒤'); servo(5, A.close); servo(6, A.close); spin(3); show('집게 닫음')
e = time.time() + 60
while not st[0].armed and time.time() < e: call(SetMode, '/mavros/set_mode', custom_mode='AUTO.TAKEOFF'); call(CommandBool, '/mavros/cmd/arming', value=True); spin(1.5)
print('시동', st[0].armed); z0 = G['test_box'].position.z
for i in range(9): spin(2); show(f'{2*i+2}초')
print('결과:', '들림' if G['test_box'].position.z - z0 > 2 else '안 들림')
