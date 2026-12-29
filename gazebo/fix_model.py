#!/usr/bin/env python3
"""amsr_vtol 모델의 사본을 고쳐서 새 위치에 쓴다. 원본은 읽기만 한다.
사용법: fix_model.py 원본.sdf 새파일.sdf
 1) 푸셔: Gazebo 모터 플러그인은 링크의 z축으로 민다. 푸셔 링크를 앞으로 90도 눕혀 추력이 앞을 향하게 한다.
 2) 푸셔 추력: 최대 약 215 N(motorConstant 5.37e-05)을 약 34 N(8.54858e-06, PX4 standard_vtol 값)으로 낮춘다.
    34 N은 ~/amsr_sim의 푸셔 계산값과 같다. 215 N이면 천이 직후 수백 m를 솟는다.
 3) 기본 항력: LiftDrag의 항력은 cda*|받음각|이라 수평비행 때 0에 가까워 40 m/s까지 빨라진다.
    받음각과 거의 무관한 항력을 하나 더해 20 m/s에서 약 13 N이 되게 한다 (~/amsr_sim의 순항 추력).
 4) 속도 센서: 180도 돌아가 있어 전진 속도가 음수로 나온다. 앞을 보게 한다."""
import sys
import xml.etree.ElementTree as ET

src, dst = sys.argv[1:]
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
tree.write(dst, encoding='utf-8', xml_declaration=True)
