"""24회 기체 추진계 모델: 리프트 로터(17x5.8, MAD 5008 400KV), 푸셔(APC 12x8, X3520 560KV), 배터리(6S 10Ah).
리프트 표는 같은 급 T-Motor MN5008 KV400 + P17x5.8의 제조사 추력표(23 V 안팎). MAD 원표를 구하지 못해 대신 씀(최대 추력 3.98 대 4.07 kgf)."""
import numpy as np
G=9.80665; RHO=1.225
T_G=np.array([917,1170,1447,1712,1963,2230,2491,2757,3090,3697,3982.]); PW=np.array([87,121,163,207,253,305,362,421,495,655,740.]); RPM=np.array([3348,3777,4192,4540,4867,5175,5478,5770,6062,6610,6860.]); TQ=np.array([.18,.23,.28,.33,.38,.44,.49,.55,.61,.73,.78]); THR=np.array([40,45,50,55,60,65,70,75,80,90,100.])
D_L=.4318; A_L=np.pi*D_L**2/4
def lift_power(T):
    """모터 하나의 추력[N] -> 전력[W]. 표 구간 밖은 T^1.5"""
    g=T/G*1e3; return np.where(g<T_G[0],PW[0]*(np.maximum(g,0)/T_G[0])**1.5,np.interp(g,T_G,PW))
def elec_eff(T):
    """모터+변속기 효율: 축동력/전력"""
    g=T/G*1e3; return np.interp(g,T_G,TQ*RPM*2*np.pi/60/PW)
def fm(T): return T**1.5/np.sqrt(2*RHO*A_L)/(lift_power(T)*elec_eff(T))
def vi_forward(T,V,ang):
    """Glauert 전진비행 유도속도. ang: 디스크가 바람에 기운 각[rad]"""
    vh=np.sqrt(T/(2*RHO*A_L)); v=vh
    for _ in range(200): v=.5*v+.5*vh**2/np.hypot(V*np.cos(ang),V*np.sin(ang)+v)
    return v
def lift_power_fwd(T,V,ang):
    """유도동력만 전진속도에 따라 줄이고, 형상동력은 (1+4.65 mu^2)"""
    vh=np.sqrt(T/(2*RHO*A_L)); Ph=T*vh; sh=lift_power(T)*elec_eff(T); kap=1.15; Pi=kap*Ph; P0=sh-Pi
    om=np.interp(T/G*1e3,T_G,RPM)*2*np.pi/60; mu=V*np.cos(ang)/(om*D_L/2)
    return (kap*T*vi_forward(T,V,ang)+T*V*np.sin(ang)+P0*(1+4.65*mu**2))/elec_eff(T)
# --- 푸셔: 블레이드 요소-운동량. APC 12x8E 근사 형상이고 실측표와 비교하지 않아 토크를 5% 크게 잡음
R=.1524; r=np.linspace(.15,.985,28)*R; x=r/R
C=R*np.interp(x,[.15,.3,.45,.6,.75,.9,1],[.14,.19,.205,.19,.155,.105,.04]); TW=np.arctan(8*.0254/(2*np.pi*r)); B_=2
def _pol(a,Re):
    a=np.clip(a,-.35,.6); cl=np.where(a<.2,5.9*(a+.052),5.9*.252-(a-.2)*1.2); cl=np.maximum(cl,-.8); cd=(.013+.018*(cl-.5)**2+np.where(a>.17,1.3*(a-.17),0))*(1e5/np.maximum(Re,2e4))**.35; return cl,cd
def pusher(V,rpm):
    om=rpm*2*np.pi/60; phi=np.arctan2(V+1.,om*r)
    a=np.full_like(r,2.); w=V+a; ut=np.zeros_like(r)
    for _ in range(400):
        U=np.hypot(V+a,om*r-ut); phi=np.arctan2(V+a,om*r-ut); cl,cd=_pol(TW-phi,U*C/1.5e-5); sp=np.maximum(np.abs(np.sin(phi)),1e-3)
        F=2/np.pi*np.arccos(np.exp(-np.minimum(B_/2*(R-r)/(r*sp),50))); dT=.5*RHO*U**2*B_*C*(cl*np.cos(phi)-cd*np.sin(phi)); dQ=.5*RHO*U**2*B_*C*(cl*np.sin(phi)+cd*np.cos(phi))*r
        an=(-V+np.sqrt(np.maximum(V*V+dT/(np.pi*r*RHO*np.maximum(F,.05)),0)))/2; un=dQ/(4*np.pi*r**2*RHO*np.maximum(V+a,1)*np.maximum(F,.05)); a=.8*a+.2*an; ut=.8*ut+.2*un
    T=np.trapezoid(dT,r); Q=np.trapezoid(dQ,r); return T,Q
KV,RM,I0=560,.030,1.3
def motor(Q,rpm):
    I=Q*2*np.pi*KV/60+I0; Vm=rpm/KV+I*RM; return Vm,I
_V=np.arange(0,30.1,2.); _N=np.arange(2000,14001,500.); _T=_Q=None
def _tab():
    global _T,_Q
    if _T is None: Z=np.array([[pusher(v,n) for n in _N] for v in _V]); _T,_Q=Z[...,0],Z[...,1]
def _col(V):
    _tab(); i=int(min(V//2,len(_V)-2)); w=(V-_V[i])/2; nn=np.linspace(_N[0],_N[-1],2401); return nn,np.interp(nn,_N,_T[i]*(1-w)+_T[i+1]*w),np.interp(nn,_N,_Q[i]*(1-w)+_Q[i+1]*w)
def pusher_at(V,T):
    """요구 추력[N] -> (rpm, 전력W, 프로펠러 효율, 전체 효율, 모터전압)"""
    n,t,q=_col(V); q=q/.95; i=int(np.argmax(t>=T)); vm,I=motor(q[i],n[i]); P=vm*I/.95; return n[i],P,t[i]*V/(q[i]*n[i]*2*np.pi/60),t[i]*V/P,vm
def pusher_max(V,vbat=21.6,imax=40.):
    """전압 또는 변속기 전류 한계까지 돌렸을 때 (rpm, 추력, 전류)"""
    n,t,q=_col(V); vm,I=motor(q/.95,n); ok=(vm<=vbat)&(I<=imax); i=np.flatnonzero(ok)[-1]; return n[i],t[i],I[i]
if __name__=='__main__':
    for T in(15,19.13,25): print('lift',T,lift_power(T),elec_eff(T),fm(T))
    for rp in(4000,6000,8000,10000): t,q=pusher(0,rp); n=rp/60; print('static',rp,t,'Ct',t/(RHO*n*n*(2*R)**4),'Cp',q*2*np.pi/(RHO*n*n*(2*R)**5))
    for J in(.3,.5,.6,.7,.8): n=100; V=J*n*2*R; t,q=pusher(V,6000); print('J',J,'Ct',t/(RHO*n*n*(2*R)**4),'Cp',q*2*np.pi/(RHO*n*n*(2*R)**5),'eta',t*V/(q*n*2*np.pi))
    for T in(8,10,12,14): print(T,[round(z,3) for z in pusher_at(20.25,T)])
    for V in(0,12,20,25): print('max',V,pusher_max(V))
