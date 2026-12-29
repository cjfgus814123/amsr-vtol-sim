"""구조 지점 하강 중 정렬을 1.5초마다 본다. 사용법: trace.py 로그폴더"""
import csv,sys,math
r=[x for x in csv.DictReader(open(sys.argv[1]+'/flight.csv')) if x['gz_z'] and x['box_z'] and x['mode']=='OFFBOARD' and float(x['gz_x'])<-10]
t0=float(r[0]['t']); last=-9
for x in r:
    t=float(x['t'])-t0
    if t-last<1.5: continue
    last=t; y=float(x['yaw_gz']); b=float(x['box_yaw']); c,d=math.cos(b),math.sin(b)
    bx=float(x['box_x'])+.11*c-.06*d-float(x['gz_x']); by=float(x['box_y'])+.11*d+.06*c-float(x['gz_y'])
    print(f"{t:5.1f}s z{float(x['z']):6.2f} 검출{x['seen']} 화면({float(x['px']):5.0f},{float(x['py']):5.0f}) 각도오차{math.degrees(float(x['yaw'])):5.0f} | 집게 기준 상자 앞{bx*math.cos(y)+by*math.sin(y)+.3363:+.2f} 왼{-bx*math.sin(y)+by*math.cos(y):+.2f} 각{(math.degrees(b-y)+90)%180-90:+.0f} 상자높이{float(x['box_z']):.2f}")
