#!/usr/bin/env python3
"""amsr_vtol 모델의 사본을 고쳐서 새 위치에 쓴다. 원본은 읽기만 한다.
사용법: fix_model.py 원본.sdf 새파일.sdf [now|mod]
 1) 푸셔: Gazebo 모터 플러그인은 링크의 z축으로 민다. 푸셔 링크를 앞으로 90도 눕혀 추력이 앞을 향하게 한다.
 2) 푸셔 추력: 최대 약 215 N(motorConstant 5.37e-05)을 약 34 N(8.54858e-06, PX4 standard_vtol 값)으로 낮춘다.
    34 N은 ~/amsr_sim의 푸셔 계산값과 같다. 215 N이면 천이 직후 수백 m를 솟는다.
 3) 기본 항력: LiftDrag의 항력은 cda*|받음각|이라 수평비행 때 0에 가까워 40 m/s까지 빨라진다.
    받음각과 거의 무관한 항력을 하나 더해 20 m/s에서 약 13 N이 되게 한다 (~/amsr_sim의 순항 추력).
 4) 속도 센서: 180도 돌아가 있어 전진 속도가 음수로 나온다. 앞을 보게 한다.
now나 mod를 주면 craft.json(from_jsbsim.py가 만듦)의 JSBSim 값으로 질량, CG, 모터, 공력, 조종면을 모두 바꾼다. 3)은 쓰지 않는다."""
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

src, dst = sys.argv[1:3]; craft = sys.argv[3] if len(sys.argv) > 3 else None
tree = ET.parse(src); m = tree.getroot().find('model')
link = next(l for l in m.findall('link') if l.get('name') == 'rotor_puller')
pose = link.find('pose').text.split()
if float(pose[4]) == 0:
    link.find('pose').text = ' '.join(pose[:3] + ['0', '1.5707963', '0'])
    I = link.find('inertial/inertia'); v = {k: I.find(k).text for k in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz')}
    # 몸통 x = 링크 z, 몸통 z = 링크 -x
    I.find('ixx').text, I.find('izz').text = v['izz'], v['ixx']
    I.find('ixy').text, I.find('iyz').text = str(-float(v['iyz'])), v['ixy']
    link.find('collision/pose').text = '0 0 0 0 0 0'
    p = link.find('visual/pose'); x, y, z = p.text.split()[:3]
    p.text = f'{-float(z)} {y} {x} 0 -1.5707963 0'
    j = next(j for j in m.findall('joint') if j.get('name') == 'rotor_puller_joint'); j.find('axis/xyz').text = '0 0 1'
mot = next(p for p in m.findall('plugin') if p.findtext('linkName') == 'rotor_puller')
mot.find('motorConstant').text = '8.54858e-06'
m.append(ET.fromstring("""<plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">
  <a0>1.0</a0><cla>0</cla><cda>1.0</cda><alpha_stall>1.5</alpha_stall><cla_stall>0</cla_stall><cda_stall>0</cda_stall>
  <cp>0 0 0</cp><area>0.053</area><air_density>1.2041</air_density>
  <forward>1 0 0</forward><upward>0 0 1</upward><link_name>base_link</link_name></plugin>"""))
inc = next(i for i in m.findall('include') if i.findtext('uri') == 'model://airspeed')
a = inc.find('pose').text.split(); inc.find('pose').text = ' '.join(a[:5] + ['0'])


def match_jsbsim(c):
    CG = (-.3645, 0., .0584)        # 모델 좌표(x 앞, y 왼쪽, z 위). 날개 앞전(-.2825)에서 뒤로 82 mm
    vec = lambda e: [float(x) for x in e.text.split()] if e is not None and e.text else [0.] * 6
    txt = lambda *v: ' '.join(f'{x:.6g}' for x in v)
    links = {l.get('name'): l for l in m.findall('link')}; plug = lambda k, v: next(p for p in m.findall('plugin') if p.findtext(k) == v)
    def put(e, **kv):
        for k, v in kv.items():
            x = e.find(k); x = ET.SubElement(e, k) if x is None else x; x.text = v if isinstance(v, str) else f'{v:.6g}'
    # 모터: 번호와 회전 방향을 실기체와 같게(1 앞오른쪽, 2 뒤왼쪽 CCW / 3 앞왼쪽, 4 뒤오른쪽 CW), 위치는 JSBSim, 바깥 기울임
    for name, i in (('rotor_2', 0), ('rotor_3', 1), ('rotor_0', 2), ('rotor_1', 3)):
        x, y, z = c['rotors'][i]; l = links[name]; off = vec(l.find('inertial/pose'))[2]
        l.find('pose').text = txt(CG[0] + x, CG[1] - y, CG[2] - z - off, math.copysign(math.radians(c['tilt']), y), 0, 0)
        put(plug('linkName', name), motorNumber=str(i), turningDirection='ccw' if i < 2 else 'cw', **c['lift'])
    put(plug('linkName', 'rotor_puller'), **c['pusher'])
    # 전체 질량, CG, 관성이 JSBSim과 같아지도록 base_link에서 나머지 부품 몫을 뺀다
    parts = [(.015, (-.01, 0., .01)), (.05, (-.1, 0., -.03))]      # model://airspeed, model://mono_cam
    for n, l in links.items():
        if n == 'base_link': continue
        q = l.find('pose'); a, b = vec(q), vec(l.find('inertial/pose')); ref = vec(links[q.get('relative_to')].find('pose')) if q.get('relative_to') else [0.] * 3
        parts.append((float(l.findtext('inertial/mass')), tuple(a[k] + b[k] + ref[k] for k in range(3))))
    b = links['base_link']; o = vec(b.find('pose')); mb = c['mass'] - sum(q for q, _ in parts); pb = [(c['mass'] * CG[k] - sum(q * r[k] for q, r in parts)) / mb for k in range(3)]
    I = b.find('inertial/inertia'); put(b.find('inertial'), mass=mb, pose=txt(*(pb[k] - o[k] for k in range(3)), 0, 0, 0))
    J = [c['inertia'][k] - sum(q * sum((r[j] - CG[j])**2 for j in range(3) if j != k) for q, r in parts + [(mb, pb)]) for k in range(3)]
    J[2] = min(J[2], .999 * (J[0] + J[1]))      # 실제 물체는 izz <= ixx+iyy. 어기면 Gazebo가 모델을 거부한다
    put(I, ixx=J[0], iyy=J[1], izz=J[2], ixy='0', ixz='0', iyz='0')
    # 조종면 반응: 원래는 게인 1, 감쇠 1이라 명령을 따라가는 데 약 1초 걸린다. JSBSim처럼 0.03초로
    for j in c['surfaces']:
        next(x for x in m.findall('joint') if x.get('name') == j).find('axis/dynamics/damping').text = '0.03'
        put(plug('joint_name', j), p_gain='1', i_gain='0', d_gain='0')
    # 공력
    for p in [p for p in m.findall('plugin') if 'lift-drag' in p.get('filename')]: m.remove(p)
    cp = [CG[k] - o[k] for k in range(3)]; ref = dict(area=c['fin']['area'], air_density=c['air_density'], link_name='base_link', forward='1 0 0')
    a = ET.SubElement(m, 'plugin', filename='gz-sim-advanced-lift-drag-system', name='gz::sim::systems::AdvancedLiftDrag')
    put(a, **ref, upward='0 0 1', cp=txt(*cp), num_ctrl_surfaces=str(len(c['surfaces'])), **c['aero'])
    for j, k in c['surfaces'].items():
        e = ET.SubElement(a, 'control_surface'); put(e, name=j, direction='1', CD_ctrl='0', **{n + '_ctrl': v for n, v in k.items()})
    f = ET.SubElement(m, 'plugin', filename='gz-sim-lift-drag-system', name='gz::sim::systems::LiftDrag')
    put(f, **ref, upward='0 1 0', cp=txt(cp[0] + c['fin']['x'], 0, cp[2] + c['fin']['z']), a0='0', cla=c['fin']['cla'], cda='0', alpha_stall='0.35', cla_stall='0', cda_stall='0')


if craft: match_jsbsim(json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'craft.json')))[craft])
tree.write(dst, encoding='utf-8', xml_declaration=True)
