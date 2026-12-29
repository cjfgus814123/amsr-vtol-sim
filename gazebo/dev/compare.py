"""같은 검증 영상에서 가중치들을 비교한다. 추적기와 같은 조건(1024, 신뢰도 0.6). 사용법: compare.py a.pt b.pt ..."""
import glob, os, sys
H = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); os.environ['YOLO_CONFIG_DIR'] = H + '/.ultralytics'
import cv2, numpy as np
from ultralytics import YOLO
bands = [(0, .6), (.6, 1.5), (1.5, 3), (3, 6), (6, 9), (9, 13)]
def iou(a, b): i, _ = cv2.intersectConvexConvex(cv2.convexHull(np.float32(a)), cv2.convexHull(np.float32(b))); return i / (cv2.contourArea(cv2.convexHull(np.float32(a))) + cv2.contourArea(cv2.convexHull(np.float32(b))) - i)
fs = sorted(glob.glob(H + '/dataset/images/val/*.jpg'))
for w in sys.argv[1:]:
    m = YOLO(w); hit = {b: [0, 0] for b in bands}; err = []; ang = []; first = [0, 0]; fp = {'빈 초록 판': [0, 0], '빈 바닥': [0, 0], '홈 마커(상자로 오인)': [0, 0]}; mk = {0: [0, 0], 2: [0, 0]}; wrong = 0
    for f in fs:
        k, z = os.path.basename(f)[:-4].split('_')[2:]; z = float(z)
        L = [(int(l.split()[0]), np.array(l.split()[1:], float).reshape(4, 2) * 1024) for l in open(f.replace('images', 'labels').replace('.jpg', '.txt'))]
        r = m(f, imgsz=1024, conf=.6, verbose=False)[0].obb; P = [(int(o.cls), o.xyxyxyxy[0].cpu().numpy(), o.xywhr[0].tolist()) for o in r]
        for c, q in L:
            ok = [p for p in P if p[0] == c and iou(p[1], q) > .5]
            if c == 1:
                b = next(b for b in bands if b[0] <= z < b[1]); hit[b][1] += 1; hit[b][0] += bool(ok); first[1] += 1; first[0] += bool(P) and P[0][0] == 1 and iou(P[0][1], q) > .5
                if ok:
                    (x, y), (a, h), t = cv2.minAreaRect(np.float32(q)); t = np.radians(t if a >= h else t + 90); err.append(np.hypot(ok[0][2][0]-x, ok[0][2][1]-y) * z / 500 * 100); ang.append(abs((np.degrees(ok[0][2][4] - t) + 90) % 180 - 90))
            else: mk[c][1] += 1; mk[c][0] += bool(ok)
        if k in 'EGM':
            n = {'E': '빈 초록 판', 'G': '빈 바닥', 'M': '홈 마커(상자로 오인)'}[k]; fp[n][1] += 1; fp[n][0] += any(p[0] == 1 for p in P) if k == 'M' else bool(P)
        elif any(p[0] != 1 for p in P): wrong += 1
    p = lambda v: f'{v[0]}/{v[1]} ({100*v[0]/max(v[1],1):.0f}%)'
    print(f'\n== {w}\n상자 검출:', p([sum(v[i] for v in hit.values()) for i in (0, 1)]), '| 추적기가 고르는 첫 검출이 상자:', p(first)); print('  고도별:', ', '.join(f'{a}~{b} m {p(v)}' for (a, b), v in hit.items()))
    print('  홈 마커 검출: vertiport', p(mk[2]), ', aruco', p(mk[0])); print('  오검출:', ', '.join(f'{k} {p(v)}' for k, v in fp.items()), f', 상자 장면에서 다른 클래스 {wrong}장')
    if err: print(f'  상자 중심 오차 중앙값 {np.median(err):.1f} cm, 95% {np.percentile(err, 95):.1f} cm / 각도 오차 중앙값 {np.median(ang):.1f}도, 95% {np.percentile(ang, 95):.1f}도')
