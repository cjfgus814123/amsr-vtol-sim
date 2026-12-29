#!/usr/bin/env python3
"""영상·비전·미션 확인 → 시동 → 비행 기록 → 결과 요약. run_mission.sh가 부른다."""
import argparse, csv, json, math, time
import cv2, rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from krac_interfaces.msg import TargetError
from mavros_msgs.msg import ExtendedState, State, StatusText, WaypointList, WaypointReached
from mavros_msgs.srv import CommandBool, SetMode
from sensor_msgs.msg import Image
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V

ap = argparse.ArgumentParser()
ap.add_argument('--model', required=True); ap.add_argument('--plan', required=True); ap.add_argument('--log', required=True)
ap.add_argument('--auto-grip', action='store_true'); ap.add_argument('--no-start', action='store_true')
ap.add_argument('--timeout', type=float, default=480)
A = ap.parse_args()
VT = {0: '-', 1: '전진천이', 2: '역천이', 3: '회전익', 4: '고정익'}


class Flight(Node):
    def __init__(self):
        super().__init__('amsr_flight')
        self.state, self.vtol, self.landed, self.pos, self.gz = State(), 0, 0, None, {}
        self.err, self.frames, self.errs, self.wps, self.reached = None, 0, 0, None, []
        self.dbg = None; self.trans = []; self.cur = None; self.last_dbg = 0; self.t0 = time.time()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s = self.create_subscription
        s(State, '/mavros/state', self.on_state, SENSOR)
        s(ExtendedState, '/mavros/extended_state', self.on_ext, SENSOR)
        s(PoseStamped, '/mavros/local_position/pose', lambda m: setattr(self, 'pos', m.pose), SENSOR)
        s(WaypointList, '/mavros/mission/waypoints', lambda m: setattr(self, 'wps', m.waypoints), latched)
        s(WaypointReached, '/mavros/mission/reached', self.on_reached, 10)
        s(StatusText, '/mavros/statustext/recv', lambda m: self.say('PX4: ' + m.text), SENSOR)
        s(Image, '/camera/image_raw', lambda m: setattr(self, 'frames', self.frames + 1), SENSOR)
        s(TargetError, '/vision/target_error', self.on_err, 10)
        s(Image, '/vision/dbg_image', self.on_dbg, 1)
        self.servo = {i: self.create_publisher(Float64, f'/model/{A.model}/servo_{i}', 10) for i in (4, 5, 6)}
        self.arm = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode = self.create_client(SetMode, '/mavros/set_mode')
        self.proceed = self.create_client(Trigger, '/cmd/mission_proceed')
        self.csv = csv.writer(open(f'{A.log}/flight.csv', 'w', newline=''))
        self.csv.writerow('t mode vtol e n z gz_x gz_y gz_z box_x box_y box_z yaw_gz box_yaw seen px py yaw'.split())
        self.create_timer(0.1, self.row)
        self.gznode = GzNode(); self.gznode.subscribe(Pose_V, '/world/default/dynamic_pose/info', self.on_gz)

    def say(self, t): print(f'  {time.time()-self.t0:6.1f}s  {t}', flush=True)

    def on_state(self, m):
        if (m.mode, m.armed) != (self.state.mode, self.state.armed): self.say(f'모드 {m.mode}, 시동 {"ON" if m.armed else "OFF"}')
        self.state = m

    def on_ext(self, m):
        if m.vtol_state != self.vtol and self.pos:
            z = self.pos.position.z; self.say(f'기체 상태 {VT.get(m.vtol_state)} (고도 {z:.1f} m)')
            if m.vtol_state in (1, 2): self.trans.append({'종류': VT[m.vtol_state], 'z0': z, 'min': z, 'max': z, 't': time.time()})
        self.vtol, self.landed = m.vtol_state, m.landed_state

    def on_reached(self, m):
        if not self.reached or self.reached[-1] != m.wp_seq: self.reached.append(m.wp_seq); self.say(f'WP {m.wp_seq} 도달')

    def on_err(self, m): self.err = m; self.errs += 1

    def on_gz(self, m):
        for p in m.pose:
            if p.name in (A.model, 'rescue_box'): q = p.orientation; self.gz[p.name] = (p.position.x, p.position.y, p.position.z, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2)), math.degrees(math.acos(max(-1, min(1, 1-2*(q.x**2+q.y**2))))))

    def on_dbg(self, m):
        # 비전이 실제로 무엇을 봤는지 남긴다
        if time.time() - self.last_dbg > 2 and (self.state.mode == 'OFFBOARD' or not self.last_dbg):
            self.last_dbg = time.time(); im = CvBridge().imgmsg_to_cv2(m, 'bgr8')
            cv2.imwrite(f'{A.log}/vision_{time.time()-self.t0:05.0f}s.jpg', im)

    def row(self):
        if not self.pos: return
        p = self.pos.position; a = self.gz.get(A.model, ('',)*5); b = self.gz.get('rescue_box', ('',)*5); e = self.err
        self.csv.writerow([round(time.time()-self.t0, 2), self.state.mode, self.vtol, p.x, p.y, p.z, *a[:3], *b[:3], a[3], b[3]]
                          + ([int(e.is_detected), e.pixel_err_x, e.pixel_err_y, e.yaw_err_rad] if e else [''] * 4))
        for t in self.trans[-1:]:
            if self.vtol in (1, 2): t['t'] = time.time()   # 천이 중 + 끝난 뒤 5초만 잰다
            if time.time() - t['t'] < 5: t['min'] = min(t['min'], p.z); t['max'] = max(t['max'], p.z)

    def until(self, cond, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond(): return True
        return False

    def call(self, cli, req):
        if not self.until(cli.service_is_ready, 10): return None
        f = cli.call_async(req); self.until(f.done, 10); return f.result() if f.done() else None

    def grip(self, v):
        for _ in range(5): self.servo[5].publish(Float64(data=v)); self.servo[6].publish(Float64(data=v)); self.until(lambda: False, 0.1)

    def z(self): return self.pos.position.z

    def box_z(self): return self.gz.get('rescue_box', (0, 0, float('nan'), 0))[2]


def main():
    rclpy.init(); f = Flight(); n = len(json.load(open(A.plan))['mission']['items']); res = []
    def check(name, ok, extra=''): res.append((name, ok, extra)); print(f'  [{"성공" if ok else "실패"}] {name} {extra}', flush=True); return ok
    ok = check('MAVROS 연결', f.until(lambda: f.state.connected and f.pos, 60))
    ok &= check('미션 항목 수', f.until(lambda: f.wps and len(f.wps) == n, 15), f'{len(f.wps or [])}/{n}')
    c = f.frames; f.until(lambda: False, 5); ok &= check('카메라 영상', f.frames - c > 10, f'{(f.frames-c)/5:.0f} Hz')
    ok &= check('비전 토픽', f.until(lambda: f.errs > 5, 60))
    if not ok: print('확인에 실패해 이륙하지 않습니다.'); return 1
    if A.no_start: print('  업로드까지 끝났습니다. QGC에서 미션을 시작하세요. 비행 기록은 계속합니다.')
    else:
        # MISSION 모드로 둔 뒤 시동. EKF 준비 전에는 거절되므로 다시 시도한다
        end = time.time() + 90
        while not f.state.armed and time.time() < end:
            f.call(f.mode, SetMode.Request(custom_mode='AUTO.MISSION')); f.until(lambda: f.state.mode == 'AUTO.MISSION', 3)
            f.call(f.arm, CommandBool.Request(value=True)); f.until(lambda: f.state.armed, 3)
        if not check('시동', f.state.armed): return 1
    if not f.until(lambda: f.state.armed and f.z() > 5, 3600 if A.no_start else 90): check('이륙', False); return 1
    check('이륙', True); tilt0 = f.gz.get('rescue_box', (0,)*5)[4]; check('상자가 똑바로 놓임', tilt0 < 10, f'기울기 {tilt0:.0f}도')
    end = time.time() + A.timeout; step = 0; low = None; seen = tot = 0; count = 0; top = 0; det = {}; land = None
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(f, timeout_sec=0.05); off = f.state.mode == 'OFFBOARD'; leg = '구조' if step < 2 else '홈'
        if off and f.err and f.errs != count and (step == 0 or step >= 2 and 13 in f.reached):
            count = f.errs; d = det.setdefault(leg, [0, 0]); d[1] += 1; d[0] += f.err.is_detected
        if step == 0 and off:
            if A.auto_grip and low is None and f.z() < 8: f.grip(-1.2); low = 0   # 집게를 벌린 채 내려간다
            if f.z() < 1.0:
                # 고도 추정이 0.5 m 넘게 틀릴 수 있어 시간으로 정하지 않고, 2초 동안 2 cm보다 덜 내려가면 착지로 본다
                e2 = time.time() + 40; f.until(lambda: False, 1.5); z1 = f.z() + 1
                while z1 - f.z() > .02 and time.time() < e2: z1 = f.z(); f.until(lambda: False, 2)
                a, b = f.gz.get(A.model), f.gz.get('rescue_box'); step = 1; box0 = f.box_z()
                if a and b:
                    # 상자 모델의 원점은 모서리이므로 가운데(0.11, 0.06)로 옮겨 잰다
                    c, d = math.cos(b[3]), math.sin(b[3]); bx, by = b[0]+.11*c-.06*d-a[0], b[1]+.11*d+.06*c-a[1]; y = a[3]
                    fw, lf = bx*math.cos(y)+by*math.sin(y)+.3363, -bx*math.sin(y)+by*math.cos(y); land = math.hypot(fw, lf)
                    ang = (math.degrees(b[3]-y)+90) % 180-90; extra = f'집게와 상자 중심 거리 {land:.3f} m (상자가 앞으로 {fw:+.3f}, 왼쪽으로 {lf:+.3f}, 각도 {ang:+.0f}도, 상자 기울기 {tilt0:.0f}도)'
                check('구조 지점 착지', True, (extra + f', 실제 높이 {a[2]:.2f} m') if land is not None else '')
                if A.auto_grip:
                    f.grip(0.5); f.until(lambda: False, 3); r = f.call(f.proceed, Trigger.Request()); check('재이륙 명령', bool(r and r.success))
                else:
                    env = ''.join(f'export {k}={v}; ' for k, v in __import__('os').environ.items() if k == 'ROS_DOMAIN_ID' or k == 'ROS_LOCALHOST_ONLY')
                    print(f'\n  새 터미널에서 집게를 닫고(2번) 재이륙시키세요:\n    {env}source ~/amsr-vtol-sim/ros2_ws/install/setup.bash\n    ros2 run krac_control gripper_test\n    ros2 service call /cmd/mission_proceed std_srvs/srv/Trigger\n', flush=True)
        elif step == 1:
            if f.z() > 10: step = 2; check('재이륙', True); f.until(lambda: False, 3); check('상자 파지', f.box_z() - box0 > 5, f'상자 높이 {f.box_z():.2f} m')
        if not f.state.armed: break
        p = f.pos.position
        if p.z > 150 or math.hypot(p.x, p.y) > 1500: check('경로 유지', False, f'고도 {p.z:.0f} m, 홈에서 {math.hypot(p.x, p.y):.0f} m'); break
    check('구조 WP에서 OFFBOARD', step > 0 or bool(det))
    for k, (a, b) in det.items(): check(f'{k} 지점 비전 검출', a > 0, f'{a}/{b} 프레임 ({100*a/b:.0f}%)')
    fw = sum(t['종류'] == '전진천이' for t in f.trans); bw = len(f.trans) - fw
    check('전진천이 2회', fw == 2, f'{fw}회'); check('역천이 2회', bw == 2, f'{bw}회')
    for t in f.trans: print(f"      {t['종류']}: 시작 {t['z0']:.1f} m, 천이 중과 직후 5초 {t['min']-t['z0']:+.1f} / {t['max']-t['z0']:+.1f} m")
    g = f.gz.get(A.model, (float('nan'),)*4); d = math.hypot(g[0], g[1])
    check('홈 착륙 후 시동 꺼짐', not f.state.armed and step == 2 and d < 5, f'홈에서 {d:.2f} m')
    bad = [r[0] for r in res if not r[1]]
    out = '\n'.join(f'{"성공" if o else "실패"}  {a}  {e}' for a, o, e in res); open(f'{A.log}/result.txt', 'w').write(out + '\n')
    print('\n결과: ' + ('모두 성공' if not bad else '실패 항목: ' + ', '.join(bad))); return bool(bad)


if __name__ == '__main__':
    try: code = main()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): code = 130
    raise SystemExit(int(code))
