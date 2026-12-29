"""24회 VTOL의 JSBSim 모델 생성. python gen_model.py <new|old> [질량kg] [CG x m]
좌표: x 뒤, y 오른쪽, z 위, 원점은 날개 앞전. 정적 계수는 OpenVSP(results_page/compare_page), 항력은 전체 형상 CFD, 댐핑은 VSPAERO.
실속 뒤와 옆바람 90도 근처는 해석값이 아니라 가정한 곡선(옆 90도는 호버 옆바람 CFD에 맞춤)."""
import sys,os,json,numpy as np
H=os.path.dirname(os.path.abspath(__file__)); IK=1.; CK=1.
S,B,C=.419192,2.122,.201456
def make(kind='new',m=7.8,xcg=.082,out=None):
    # new40: 확대 조종면 + 꼬리 40도 (tail40.json: OpenVSP 26조건, 감쇠, 옆바람 5 m/s 호버 CFD)
    X=json.load(open(H+'/data/tail40.json')) if kind=='new40' else dict(damp=dict(CLq=8.,Clp=-.64,Clr=.15,Cmq=-13.,Cnp=-.087,Cnr=-.036),Y90=9.2,N90=1.29)
    dm=X['damp']; A=X['cases'] if kind=='new40' else json.load(open(H+'/data/cases.json'))['n' if kind=='new' else 'o']; q=lambda k,n:A[k]['coef'][n]; z=lambda k,n:q(k,n)-q('a2',n)
    a=[-4,-2,0,2,4,6,8]; r=np.radians
    # 실속: 보고서 CLmax 1.37
    CL=[(-180,0),(-135,.9),(-90,0),(-45,-.95),(-25,-.75),(-16,-.75),(-10,-.5)]+[(x,q(f'a{x}','CL')) for x in a]+[(10,1.345),(11.5,1.37),(14,1.2),(18,1.0),(25,.95),(45,1.0),(90,0),(135,-.9),(180,0)]
    Cm=[(-180,0),(-90,.45),(-45,.35),(-20,.25),(-10,.21)]+[(x,q(f'a{x}','Cm')) for x in a]+[(10,-.15),(14,-.24),(20,-.32),(45,-.5),(90,-.45),(180,0)]
    f=.0267/S; pro=.0080/S; k2=[.03554979669101131,-.00026364796793462475,.003404905670936747]; cl=lambda x:np.interp(x,*zip(*CL))
    CD=[]
    for x in(-180,-135,-90,-45,-25,-14,-8,-4,-2,0,2,4,6,8,10,12,14,18,25,45,90,135,180):
        c=cl(x); d=f+pro*(1+1.4*max(0,abs(c)-1)**2)+np.polyval(k2,c); s=abs(np.sin(r(x))); d=max(d,f+pro+1.7*s*s) if abs(x)>11 else d; CD.append((x,d))
    # 옆미끄럼: 15도까지 해석, 90도는 CFD(5 m/s 옆바람: 9.2 N, 1.29 N·m)
    qs=.5*1.225*25*S; Yb=[(0,0)]+[(b,z(f'b{b}','CY')) for b in(5,10,15)]+[(30,-.24*X['Y90']/9.2),(60,-.95*X['Y90']/9.2),(90,-X['Y90']/qs)]; Nb=[(0,0)]+[(b,z(f'b{b}','Cn')) for b in(5,10,15)]+[(30,.017*X['N90']/1.29),(60,.06*X['N90']/1.29),(90,X['N90']/qs/B)]; Lb=[(0,0)]+[(b,z(f'b{b}','Cl')) for b in(5,10,15)]+[(30,-.02),(60,-.03),(90,-.038)]
    odd=lambda t:[(-x,-y) for x,y in t[:0:-1]]+t
    # 조종면: 각도별 해석값 x 효율(NeuralFoil + 힌지 틈)
    ET=dict(zip((0,5,10,15,20,25),(.8,.8,.8,.8,.70,.63))); EA=dict(zip((0,5,10,15,20,25),(.7,.7,.7,.7,.65,.61))); E=lambda p,n,E_,v:[(x,0. if x==0 else z(f'{p}{x}',n)*E_[abs(x)]) for x in v]
    de=[-25,-15,-5,0,5,15,25]; dd=[0,5,10,15,20,25]
    T=lambda v,t:'<table><independentVar>%s</independentVar><tableData>\n%s\n</tableData></table>'%(v,'\n'.join(f'{x} {y:.6f}' for x,y in t))
    al,be='aero/alpha-deg','aero/beta-deg'; cb='<pow><cos><property>aero/beta-rad</property></cos><value>2</value></pow>'
    Q='<property>aero/qbar-psf</property><property>metrics/Sw-sqft</property>'; bw='<property>metrics/bw-ft</property>'; cw='<property>metrics/cbarw-ft</property>'
    F=lambda n,*x:f'<function name="aero/{n}"><product>{"".join(x)}</product></function>\n'; V=lambda x:f'<value>{x}</value>'; P=lambda p:f'<property>{p}</property>'
    p_,q_,r_=(P(f'velocities/{x}-aero-rad_sec') for x in 'pqr'); bi,ci=P('aero/bi2vel'),P('aero/ci2vel')
    da,del_,dr=('fcs/da-deg','fcs/de-deg','fcs/dr-deg')
    ax=dict(LIFT=F('L0',Q,cb,T(al,CL))+F('Lde',Q,cb,T(del_,E('de','CL',ET,de)))+F('Lq',Q,cb,V(dm['CLq']),ci,q_),
     DRAG=F('D0',Q,T(al,CD))+F('Dctl',Q,V(3e-5),f'<sum><pow>{P(da)}<value>2</value></pow><pow>{P(del_)}<value>2</value></pow><pow>{P(dr)}<value>2</value></pow></sum>'),
     SIDE=F('Yb',Q,T(be,odd(Yb)))+F('Ydr',Q,cb,T(dr,odd(E('dr','CY',ET,dd)))),
     ROLL=F('lb',Q,bw,T(be,odd(Lb)))+F('lda',Q,bw,cb,T(da,odd([(a_,b_*CK) for a_,b_ in E('da','Cl',EA,dd)])))+F('ldr',Q,bw,cb,T(dr,odd(E('dr','Cl',ET,dd))))+F('lp',Q,bw,V(dm['Clp']),bi,p_)+F('lr',Q,bw,V(dm['Clr']),bi,r_),
     PITCH=F('m0',Q,cw,cb,T(al,Cm))+F('mde',Q,cw,cb,T(del_,E('de','Cm',ET,de)))+F('mq',Q,cw,V(dm['Cmq']),ci,q_),
     YAW=F('nb',Q,bw,T(be,odd(Nb)))+F('ndr',Q,bw,cb,T(dr,odd(E('dr','Cn',ET,dd))))+F('nda',Q,bw,cb,V(-.0002*.7),P(da))+F('np',Q,bw,V(dm['Cnp']),bi,p_)+F('nr',Q,bw,V(dm['Cnr']),bi,r_))
    k=m/7.066; I=[.945*k*IK,.581*k*IK,1.520*k*IK]; zc=-.0556
    con=''.join(f'<contact type="STRUCTURE" name="g{i}"><location unit="M"><x>{x}</x><y>{y}</y><z>-.33</z></location><static_friction>.8</static_friction><dynamic_friction>.6</dynamic_friction><spring_coeff unit="N/M">3000</spring_coeff><damping_coeff unit="N/M/SEC">250</damping_coeff></contact>\n' for i,(x,y) in enumerate(((-.12,.2),(-.12,-.2),(.32,.2),(.32,-.2))))
    ext=''.join(f'<force name="F{n}" frame="BODY"><location unit="M"><x>{xcg}</x><y>0</y><z>{zc}</z></location><direction><x>{d[0]}</x><y>{d[1]}</y><z>{d[2]}</z></direction></force><moment name="M{n}" frame="BODY"><direction><x>{d[0]}</x><y>{d[1]}</y><z>{d[2]}</z></direction></moment>\n' for n,d in zip('xyz',((1,0,0),(0,1,0),(0,0,1))))
    x=f'''<?xml version="1.0"?>
<fdm_config name="amsr" version="2.0" release="ALPHA">
<fileheader><author>Claude</author><filecreationdate>2026-12-26</filecreationdate><description>A-tail lift+cruise VTOL, {kind} ruddervator, {m} kg</description></fileheader>
<metrics><wingarea unit="M2">{S}</wingarea><wingspan unit="M">{B}</wingspan><chord unit="M">{C}</chord><htailarea unit="M2">.13</htailarea><htailarm unit="M">.45</htailarm><vtailarea unit="M2">.0</vtailarea><vtailarm unit="M">.45</vtailarm>
<location name="AERORP" unit="M"><x>.082</x><y>0</y><z>{zc}</z></location><location name="EYEPOINT" unit="M"><x>{xcg}</x><y>0</y><z>{zc}</z></location><location name="VRP" unit="M"><x>{xcg}</x><y>0</y><z>{zc}</z></location></metrics>
<mass_balance><ixx unit="KG*M2">{I[0]}</ixx><iyy unit="KG*M2">{I[1]}</iyy><izz unit="KG*M2">{I[2]}</izz><ixz unit="KG*M2">0</ixz><emptywt unit="KG">{m}</emptywt><location name="CG" unit="M"><x>{xcg}</x><y>0</y><z>{zc}</z></location></mass_balance>
<ground_reactions>{con}</ground_reactions><external_reactions>{ext}</external_reactions><propulsion/>
<flight_control name="FCS"><property value="0">fcs/da-deg</property><property value="0">fcs/de-deg</property><property value="0">fcs/dr-deg</property></flight_control>
<aerodynamics>{''.join(f'<axis name="{n}">{v}</axis>' for n,v in ax.items())}</aerodynamics></fdm_config>'''
    d=out or H+'/aircraft/amsr'; os.makedirs(d,exist_ok=True); open(d+'/amsr.xml','w').write(x); return x
if __name__=='__main__': make(*(sys.argv[1:2] or ['new']),*(float(v) for v in sys.argv[2:4]))
