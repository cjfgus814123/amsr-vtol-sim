"""기울기 보정식이 비행 기록과 맞는지 본다. 사용법: tilt_check.py 로그폴더 t시작 t끝"""
import csv,glob,sys,numpy as np
from pyulog import ULog
d,T0,T1=sys.argv[1],float(sys.argv[2]),float(sys.argv[3])
u=ULog(glob.glob(d+'/px4/log/*/*.ulg')[0],['vehicle_attitude','vehicle_local_position'])
g=lambda n:next(q.data for q in u.data_list if q.name==n); a=g('vehicle_attitude'); p=g('vehicle_local_position')
r=[x for x in csv.DictReader(open(d+'/flight.csv')) if x['gz_z'] and T0<float(x['t'])<T1]
c=lambda k:np.array([float(x[k]) for x in r]); t=c('t'); tp=p['timestamp']/1e6; ta=a['timestamp']/1e6; hp=lambda v:v-np.convolve(v,np.ones(41)/41,'same')
off=max(np.arange(0,15,.02),key=lambda o:np.corrcoef(hp(np.interp(t+o,tp,p['y'])),hp(c('e')))[0,1]+np.corrcoef(hp(np.interp(t+o,tp,p['x'])),hp(c('n')))[0,1])
print('시각차 %.2f, 상관 %.3f'%(off,np.corrcoef(hp(np.interp(t+off,tp,p['y'])),hp(c('e')))[0,1]))
yaw=c('yaw_gz'); h=c('z')+.06; E,N=c('gz_x'),c('gz_y'); s=c('seen')==1
tf=-(E*np.cos(yaw)+N*np.sin(yaw))+.1; tl=E*np.sin(yaw)-N*np.cos(yaw); f,l=-c('py')/576,c('px')/432
for lag in np.arange(-.1,.41,.05):
    q=np.array([np.interp(t+off-lag,ta,a[f'q[{i}]']) for i in range(4)]); q/=np.linalg.norm(q,axis=0); w,x,y,z=q
    ro=np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)); P=-np.arcsin(2*(w*y-z*x))
    B=l*np.sin(ro)-np.cos(ro); vx=f*np.cos(P)+B*np.sin(P); vy=l*np.cos(ro)+np.sin(ro); vz=-f*np.sin(P)+B*np.cos(P)
    e1=np.hypot(f*h-tf,l*h-tl)[s]; e2=np.hypot(vx/-vz*h-tf,vy/-vz*h-tl)[s]
    print('지연 %.2f s: 중앙값 %.2f→%.2f m, 95%% %.2f→%.2f m'%(lag,np.median(e1),np.median(e2),*np.percentile(e1,95,keepdims=True),*np.percentile(e2,95,keepdims=True)))
