"""vision_tracker.py의 수정 사본을 만든다. 사용법: fix_tracker.py 원본 사본 가중치"""
import re, sys
s = open(sys.argv[1]).read()
s = s.replace('DICT_5X5_250', 'DICT_4X4_50')    # 홈 마커는 4x4 규격(23번)
s, n = re.subn(r"(?<=self\.model = )YOLO\(.*\)", lambda m: f'YOLO({sys.argv[3]!r})', s)
a = 'yolo_theta = float(best_obb.xywhr[0][4])'
# xywhr의 각도는 가로·세로가 바뀌면 90도 틀어진다. 네 꼭짓점에서 긴 변을 골라 각도를 구한다.
# 1280x960 영상을 1024x1024로 줄여 세로가 늘어났으므로 세로를 0.75배 해서 잰다
b = '''q = best_obb.xyxyxyxy[0].cpu().numpy() * np.array([1.0, 0.75])
            e = max(q[1] - q[0], q[2] - q[1], key=lambda v: float(np.hypot(v[0], v[1])))
            yolo_theta = float(math.atan2(e[1], e[0]))
            # 상자(1번)의 긴 변은 0.238 m다. 화면 속 크기로 카메라에서 상자 윗면까지의 높이를 잰다 (고도 추정이 0.5 m 넘게 틀릴 수 있어서).
            # 가로 1픽셀 = 1/432. 외곽 상자가 다리까지 감싸 약 10% 크게 잡히므로 1.1을 곱한다. 잘려 보이면 쓰지 않는다
            c = best_obb.xyxyxyxy[0].cpu().numpy()
            if int(best_obb.cls[0]) == 1 and not is_found and c.min() > 8 and c.max() < self.img_size - 8:
                self.range_pub.publish(Float32(data=1.1 * 0.238 * 432.0 / max(float(np.hypot(e[0], e[1])), 1.0)))'''
assert n == 1 and s.count(a) == 1, '추적기 원본이 바뀌어 수정 위치를 찾지 못함'
p = "self.dbg_pub = self.create_publisher(Image, '/vision/dbg_image', 10)"
assert s.count(p) == 1 and s.count('import math') == 1
s = s.replace(p, p + "\n        self.range_pub = self.create_publisher(Float32, '/vision/box_range', 10)").replace('import math', 'import math\nfrom std_msgs.msg import Float32')
open(sys.argv[2], 'w').write(s.replace(a, b))
