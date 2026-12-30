# Accelerometer physics vs the Vive tracker: IMU position relative to the tracker (lever arm),
# accelerometer scale/cross-axis check, Basalt error split into timing vs lever.
#   python tools/analysis/imu_lever_and_accel.py
import os
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pipeline_vs_tracker.py')).read().split("print()")[0])
from numpy.fft import rfft, irfft
I_=st['imu']; OFF=(I_[:,0]-I_[:,1]).min()
ti=(I_[:,1]+OFF)*1e-6; F_=I_[:,2:5]
# common grid
t0_,t1_=max(tu[0],ts[0],ti[0])+0.5,min(tu[-1],ts[-1],ti[-1])-0.5
g=np.arange(t0_,t1_,0.005)
def lp(X,fc=12,dt=0.005):
    n=len(X); f=np.fft.rfftfreq(n,dt); H=np.exp(-(f/fc)**4)
    return np.array([irfft(rfft(X[:,j])*H,n) for j in range(X.shape[1])]).T
# head orientation (driver world from head) from sent quats
Rs_=interpR(g,ts,q2R(S[:,5:9]))
# tracker point in driver world
ptr_std=(pk_u-c)@W   # = W^T (pk-c)  rows
ptr_drv=(interp(g,tu,ptr_std)-t0)@R0  # R0^T (p - t0)
P=lp(ptr_drv); V=np.gradient(P,0.005,axis=0); A=lp(np.gradient(V,0.005,axis=0))
# body angular velocity from orientation
dR=np.einsum('nji,njk->nik',Rs_[:-1],Rs_[1:]); w=logR(dR)/0.005; w=np.vstack([w,w[-1]]); w=lp(w)
al=lp(np.gradient(w,0.005,axis=0))
f=lp(interp(g,ti,F_))
gw=np.array([0,-9.81,0])
lhs=f-np.einsum('nji,nj->ni',Rs_,A-gw)   # f - R^T (a_trk - g)
def skew(v): 
    Z=np.zeros((len(v),3,3)); Z[:,0,1]=-v[:,2];Z[:,0,2]=v[:,1];Z[:,1,0]=v[:,2];Z[:,1,2]=-v[:,0];Z[:,2,0]=-v[:,1];Z[:,2,1]=v[:,0]; return Z
Mx=skew(al)+np.einsum('nij,njk->nik',skew(w),skew(w))
sl=slice(100,-100)
Amat=np.concatenate([Mx[sl].reshape(-1,3),np.tile(np.eye(3),(len(g[sl]),1))],1)
sol,*_=np.linalg.lstsq(Amat,lhs[sl].reshape(-1),rcond=None)
res=lhs[sl].reshape(-1)-Amat@sol
d=sol[:3]
print("IMU position relative to the Vive tracker (head frame: x right, y up, z back), from accelerometer physics: %s cm"%np.round(d*100,1))
print("accel bias %s m/s^2, fit residual %.2f m/s^2 (signal rms %.2f)"%(np.round(sol[3:],3),np.sqrt((res**2).mean()),np.sqrt((lhs[sl]**2).mean())))
# time-shift sensitivity of imu
for sh in (-0.01,0,0.01):
    f2=lp(interp(g+sh,ti,F_)); l2=f2-np.einsum('nji,nj->ni',Rs_,A-gw)
    s2,*_=np.linalg.lstsq(Amat,l2[sl].reshape(-1),rcond=None); print("  imu shifted %+d ms: d %s cm"%(sh*1000,np.round(s2[:3]*100,1)))
B_=np.einsum('nji,nj->ni',Rs_,A-gw)
for k,n in enumerate('xyz'):
    a=f[sl,k]-f[sl,k].mean(); b=B_[sl,k]-B_[sl,k].mean()
    print(n,"imu accel rms %.2f, tracker-derived rms %.2f, corr %.2f, means %.2f vs %.2f"%(a.std(),b.std(),np.corrcoef(a,b)[0,1],f[sl,k].mean(),B_[sl,k].mean()))
print("tracker accel rms (world)",np.round(A[sl].std(0),2), " pos span",np.round(np.ptp(P[sl],0),3))
print()
rows=np.array([0,2])
Mm=Mx[sl][:,rows,:]; L_=lhs[sl][:,rows]
n=len(Mm)
Am=np.concatenate([Mm.reshape(-1,3),np.tile(np.eye(3)[rows],(n,1))],1); bm=L_.reshape(-1)
w8=np.ones(len(bm))
for it in range(8):
    sol,*_=np.linalg.lstsq(Am*w8[:,None],bm*w8,rcond=None); r=bm-Am@sol
    s=1.4826*np.median(np.abs(r)); w8=np.where(np.abs(r)<2.5*s,1.0,2.5*s/np.abs(r))
print("x/z rows, robust: IMU relative to tracker %s cm, residual rms %.2f (lhs rms %.2f)"%(np.round(sol[:3]*100,1),np.sqrt(np.mean((r*w8)**2)),bm.std()))
# how much of lhs is explained by rotation terms at all
print("rotation-term magnitude rms (for d=10cm):",np.round(np.sqrt((np.einsum('nij,j->ni',Mx[sl],np.array([0,0,0.1]))**2).mean(0)),2))
print()
dI=sol[:3]  # imu relative to tracker point, head frame
Ptrue=P+np.einsum('nij,j->ni',Rs_,dI)           # true IMU point (driver world), lowpassed
B=st['basalt']; tb=(B[:,1]+OFF)*1e-6; mb=(tb>g[0]+0.6)&(tb<g[-1]-0.6)
tb=tb[mb]; pb=B[mb,2:5]
pt=interp(tb,g,Ptrue); vt=interp(tb,g,np.gradient(Ptrue,0.005,axis=0)); Rb=interpR(tb,g,Rs_)
e=pb-pt
def hpi2(t_,X):
    out=np.empty_like(X)
    for j in range(3):
        u=np.interp(g,t_,X[:,j]); m=np.convolve(u,np.ones(200)/200,'same'); out[:,j]=X[:,j]-np.interp(t_,g,m)
    return out
eh=hpi2(tb,e); vh=hpi2(tb,vt)
Rd=np.stack([hpi2(tb,Rb[:,:,k]) for k in range(3)],2)   # hp of R columns
Am=np.concatenate([vh.reshape(-1,1),Rd.reshape(-1,3)],1)
s3,*_=np.linalg.lstsq(Am,eh.reshape(-1),rcond=None); r=eh.reshape(-1)-Am@s3
print("Basalt IMU-point error vs truth: fast rms %.2f cm"%(np.sqrt((eh**2).sum(1).mean())*100))
print(" explained as: timing %+.1f ms and a lever error %s cm (head frame) -> leftover %.2f cm"%(s3[0]*1000,np.round(s3[1:]*100,1),np.sqrt((r.reshape(-1,3)**2).sum(1).mean())*100))
for only in ('timing','lever'):
    A1=Am[:,:1] if only=='timing' else Am[:,1:]
    s4,*_=np.linalg.lstsq(A1,eh.reshape(-1),rcond=None); r4=eh.reshape(-1)-A1@s4
    print("  %s only: %s -> leftover %.2f cm"%(only,np.round(s4*(1000 if only=='timing' else 100),1),np.sqrt((r4.reshape(-1,3)**2).sum(1).mean())*100))
# slow drift vs cumulative rotation
print()
ftrue=np.einsum('nji,nj->ni',Rs_,A-gw)+np.einsum('nij,j->ni',Mx,dI)
X_=np.concatenate([ftrue[sl],np.ones((len(g[sl]),1))],1)
for k,n in enumerate('xyz'):
    y=f[sl,k]; w8=np.ones(len(y))
    for it in range(8):
        cf,*_=np.linalg.lstsq(X_*w8[:,None],y*w8,rcond=None); r=y-X_@cf; s=1.4826*np.median(np.abs(r)); w8=np.where(np.abs(r)<2.5*s,1,2.5*s/np.abs(r))
    print("IMU accel %s = %s * true(x,y,z) %+.3f   (robust residual %.2f)"%(n,np.round(cf[:3],4),cf[3],s))
# gravity-only check: static-ish samples: |f| vs 9.81
st_=np.linalg.norm(w[sl],axis=1)<0.2
print("near-still samples: mean |imu accel| %.3f m/s^2 (should be 9.81)"%np.linalg.norm(f[sl][st_],axis=1).mean())
