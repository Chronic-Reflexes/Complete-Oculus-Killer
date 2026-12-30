# Shared loader for the tracker/pipeline analyses. Reads, relative to DEOCULUS_ROOT (default: .):
#   recordings/tracker-check.csv                         (27-tracker-check.py: SteamVR head + Vive tracker)
#   driver/deoculus/slam/pipeline.csv         (driver pipeline recording, same stretch)
import numpy as np, csv
import os, sys
U=os.environ.get('DEOCULUS_ROOT', '.').rstrip('/\\')+'/'
T=np.loadtxt(U+'recordings/tracker-check.csv',delimiter=',',skiprows=1)
th=T[:,49]*1e-6  # host seconds
def M(off):
    m=T[:,1+off:13+off].reshape(-1,3,4); return m[:,:,:3].copy(),m[:,:,3].copy()
Rh,ph=M(0); Rk,pk=M(12); Rhp,php=M(24)
st={}
for r in csv.reader(open(U+'driver/deoculus/slam/pipeline.csv')):
    if r[0]=='stage': continue
    st.setdefault(r[0],[]).append([float(x) for x in r[1:] if x!=''])
st={k:np.array(v) for k,v in st.items()}
def q2R(q):
    w,x,y,z=q.T
    return np.stack([np.stack([1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],-1),np.stack([2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],-1),np.stack([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)],-1)],1)
def kabsch(A,B):  # R,t with B ~ R A + t
    ca,cb=A.mean(0),B.mean(0); H=(A-ca).T@(B-cb); U_,S,Vt=np.linalg.svd(H); D=np.diag([1,1,np.sign(np.linalg.det(Vt.T@U_.T))]); R=Vt.T@D@U_.T; return R,cb-R@ca
def interp(tq,t,X): return np.array([np.interp(tq,t,X[:,k]) for k in range(X.shape[1])]).T
def interpR(tq,t,Rs): 
    X=interp(tq,t,Rs.reshape(len(Rs),9)).reshape(-1,3,3); U_,S,Vt=np.linalg.svd(X); return U_@Vt
