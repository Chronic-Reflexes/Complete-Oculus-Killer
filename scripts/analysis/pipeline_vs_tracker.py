# Pipeline vs Vive tracker: per-stage drift, fast error and timing, error vs turning speed, and
# drift vs cumulative turning. Usage (from the repo root, after 27-tracker-check.py):
#   python tools/analysis/pipeline_vs_tracker.py
import os
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'load.py')).read())
S=st['sent']; ts=S[:,0]*1e-6
m=(th>ts[0]+0.1)&(th<ts[-1]-0.1)
Ps=interp(th[m],ts,S[:,2:5]); R0,t0=kabsch(Ps,ph[m])
toStd=lambda P:P@R0.T+t0
# hand-eye on steamvr current
def logR(A):
    c=np.clip((np.trace(A,axis1=1,axis2=2)-1)/2,-1,1); a=np.arccos(c)
    v=np.stack([A[:,2,1]-A[:,1,2],A[:,0,2]-A[:,2,0],A[:,1,0]-A[:,0,1]],1); s=np.sin(a); s[s<1e-6]=1e-6
    return v/(2*s)[:,None]*a[:,None]
tu=np.arange(th[0]+0.2,th[-1]-0.2,0.005)
Rh_u=interpR(tu,th,Rh); Rk_u=interpR(tu,th,Rk); ph_u=interp(tu,th,ph); pk_u=interp(tu,th,pk); php_u=interp(tu,th,php); Rhp_u=interpR(tu,th,Rhp)
st_=20
ah=logR(np.einsum('nji,njk->nik',Rh_u[:-st_],Rh_u[st_:])); ak=logR(np.einsum('nji,njk->nik',Rk_u[:-st_],Rk_u[st_:]))
w=np.linalg.norm(ah,axis=1)>0.05
H=ak[w].T@ah[w]; U_,Ss,Vt=np.linalg.svd(H.T); D=np.diag([1,1,np.sign(np.linalg.det(Vt.T@U_.T))]); XT=Vt.T@D@U_.T
Ws=np.einsum('nij,jk,nlk->nil',Rk_u,XT,Rh_u); U_,Ss,Vt=np.linalg.svd(Ws.sum(0)); W=U_@Vt
A=np.zeros((3*len(tu),6)); b=(pk_u-ph_u@W.T).reshape(-1)
for i in range(len(tu)): A[3*i:3*i+3,:3]=np.eye(3); A[3*i:3*i+3,3:]=W@Rh_u[i]
def hp(X,win=200):
    k=np.ones(win)/win; return X-np.array([np.convolve(X[:,j],k,'same') for j in range(3)]).T
Lc=np.stack([hp(np.einsum('ij,nj->ni',W,Rh_u[:,:,cc])) for cc in range(3)],2)[200:-200]
y=(hp(pk_u)-hp(ph_u@W.T))[200:-200]
x,*_=np.linalg.lstsq(Lc.reshape(-1,3),y.reshape(-1),rcond=None)
c=np.median(pk_u-ph_u@W.T-np.einsum('ij,njk,k->ni',W,Rh_u,x),0)
print("tracker offset from headset origin (head frame, cm):",np.round(x*100,1))
def implied(Pstd,Rstd): return Pstd@W.T+np.einsum('ij,njk,k->ni',W,Rstd,x)+c
dfi=np.array([0.000295,0.0190975,0.068692])
# stages -> implied tracker position
B=st['basalt']; tb_arr=B[:,0]*1e-6; I_=st['imu']; OFF=(I_[:,0]-I_[:,1]).min(); tb_cap=(B[:,1]+OFF)*1e-6
Rb=q2R(B[:,8:12]); origin_b=B[:,2:5]+np.einsum('nij,j->ni',Rb,-dfi)
imp_b=implied(toStd(origin_b),np.einsum('ij,njk->nik',R0,Rb))
Rsent=q2R(S[:,5:9]); imp_sent=implied(toStd(S[:,2:5]),np.einsum('ij,njk->nik',R0,Rsent))
imp_cur=implied(ph_u,Rh_u); imp_pred=implied(php_u,Rhp_u)
truth=lambda tq: interp(tq,tu,pk_u)
def hpi(t_,e):  # remove the slow drift (1 s moving average) for irregular times
    out=np.empty_like(e)
    for j in range(3):
        cs=np.interp(t_,tu,np.convolve(np.interp(tu,t_,e[:,j]),np.ones(200)/200,'same')); out[:,j]=e[:,j]-cs
    return out
def stat(name,t_,imp,lagset=np.arange(-0.12,0.0801,0.005)):
    mm=(t_>tu[0]+0.15)&(t_<tu[-1]-0.15)
    best=None
    for L in lagset:
        e=imp[mm]-truth(t_[mm]+L); e=hpi(t_[mm],e); r=np.sqrt((e**2).sum(1).mean())
        if best is None or r<best[1]: best=(L,r)
    e=imp[mm]-truth(t_[mm]); dr=e-e.mean(0); e=hpi(t_[mm],e)
    print("%-36s drift %5.1f cm rms | fast error %.2f cm rms; best if compared with the tracker %+4d ms later: %.2f cm"%(name,np.sqrt((dr**2).sum(1).mean())*100,np.sqrt((e**2).sum(1).mean())*100,round(best[0]*1000),best[1]*100))
print()
stat("camera tracking at its capture time",tb_cap,imp_b)
stat("camera tracking at arrival",tb_arr,imp_b)
stat("sent to SteamVR",ts,imp_sent)
stat("SteamVR current pose",tu,imp_cur)
stat("SteamVR predicted pose (+25 ms)",tu,imp_pred)
np.savez(U+'recordings/res.npz',tu=tu,pk=pk_u,tb_cap=tb_cap,tb_arr=tb_arr,imp_b=imp_b,ts=ts,imp_sent=imp_sent,imp_cur=imp_cur,imp_pred=imp_pred,
         Rh=Rh_u,Rk=Rk_u,XT=XT,W=W)

# error vs turning speed / moving speed (fast part, sent)
wk=np.degrees(np.linalg.norm(logR(np.einsum('nji,njk->nik',Rk_u[:-1],Rk_u[1:])),axis=1))/0.005
wk=np.r_[wk,wk[-1]]; vk=np.linalg.norm(np.gradient(pk_u,tu,axis=0),axis=1)
for name,t_,imp in (("camera tracking",tb_cap,imp_b),("sent",ts,imp_sent)):
    mm=(t_>tu[0]+0.15)&(t_<tu[-1]-0.15)
    e=hpi(t_[mm],imp[mm]-truth(t_[mm])); en=np.linalg.norm(e,axis=1)
    W_=np.interp(t_[mm],tu,wk); V_=np.interp(t_[mm],tu,vk)
    print(name)
    for lo,hi in ((0,30),(30,100),(100,200),(200,2000)):
        q=(W_>=lo)&(W_<hi)
        if q.sum()>10: print("   turning %3d-%4d deg/s: %.2f cm rms (n %d)"%(lo,hi,np.sqrt((en[q]**2).mean())*100,q.sum()))
    # drift growth: slow error vs cumulative rotation
dr_t=interp(tu,ts,imp_sent)-pk_u
cumrot=np.cumsum(wk)*0.005
for k in range(0,len(tu),600): print("t %5.1f s  cumulative turning %5.0f deg  slow error %5.1f cm"%(tu[k]-tu[0],cumrot[k],np.linalg.norm(dr_t[k]-dr_t[0])*100))
np.savez(U+'recordings/res2.npz',tu=tu,pk=pk_u,tb=tb_cap,imp_b=imp_b,ts=ts,imp_sent=imp_sent,imp_pred=imp_pred,wk=wk)
