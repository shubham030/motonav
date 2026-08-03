#!/usr/bin/env python3.11
"""Recompute lean offline with the fused estimator and write patched ride CSVs.
Frame is recovered exactly: up from gravity + the device's 4-way forward pick chosen
to reproduce the logged lean (the calibration the firmware stored but didn't log)."""
import csv, glob, math, os, shutil
import numpy as np
G=9.80665
SRC="../../toolkit/examples/goa-chorla/"
DST="./out/gc_fused/"
os.makedirs(DST,exist_ok=True)

def unit(v):
    n=np.linalg.norm(v);return v/n if n>1e-9 else v
def align(s,r,m):
    if m.sum()<20:return 1.0
    c=np.corrcoef(s[m],r[m])[0,1];return -1.0 if (np.isfinite(c) and c<0) else 1.0
def wrap(x):return (x+180)%360-180
def medfilt(x,k=5):
    k|=1;p=k//2;xp=np.pad(x,p,mode="edge")
    return np.array([np.median(xp[i:i+k]) for i in range(len(x))])

def fuse(rows):
    def col(n,cast=float,d=0.0):
        o=[]
        for r in rows:
            try:o.append(cast(r.get(n,"")))
            except:o.append(d)
        return np.array(o)
    t=col("t_ms")/1000; v=col("speed_kmh")/3.6; head=col("heading")
    base=col("lean"); fix=col("fix",int,0)
    A=np.column_stack([col("ax"),col("ay"),col("az")]); Gy=np.column_stack([col("gx"),col("gy"),col("gz")])
    n=len(t); dt=np.clip(np.gradient(t),1e-3,0.5); amag=np.linalg.norm(A,axis=1)

    gm=np.linalg.norm(Gy,axis=1); rest=(v<0.6)&(gm<8)&(np.abs(amag-1)<0.15)
    seed=np.where(rest&(np.arange(n)<n*0.5))[0]
    up=unit(A[seed[:200]].mean(0)) if len(seed) else unit(A[:50].mean(0))
    ref=np.array([1.,0,0]);
    if abs(ref@up)>0.9:ref=np.array([0,1.,0])
    e1=unit(ref-up*(ref@up)); e2=np.cross(up,e1)

    # 4-way forward pick = the SENSOR's own horizontal axes (device forward pick is
    # 0/90/180/270 about the sensor), choose the one reproducing the logged lean.
    def projh(a):return unit(a-up*(a@up))
    cands=[projh(np.array([1.,0,0])),projh(np.array([0,1.,0]))]
    cands=[c for c in cands if np.linalg.norm(c)>0.3]; cands=cands+[-c for c in cands]
    best=(e1,-9)
    for f in cands:
        lat=np.cross(up,f); ra=np.degrees(np.arctan2(A@lat,A@up))
        m=np.abs(base)>3
        c=np.corrcoef(ra[m],base[m])[0,1] if m.sum()>20 else -9
        if np.isfinite(c) and c>best[1]:best=(f,c)
    fwd=best[0]; lat=np.cross(up,fwd)
    a_lat=A@lat; a_up=A@up; roll_rate=medfilt(Gy@fwd,5)
    yaw=medfilt(np.clip(Gy@up,-150,150),5)                     # median kills gyro glitches
    yaw*=align(np.arctan(v*np.radians(yaw)),base,(v>4)&(np.abs(base)>4))

    gate=v>2.2
    phi_d=np.clip(np.degrees(np.arctan(v*np.radians(yaw)/G)),-50,50); phi_d[~gate]=0
    # accel-magnitude from lateral+vertical only (excludes braking on the fwd axis)
    lv=np.sqrt(np.clip(a_lat**2+a_up**2,1e-6,None))
    phi_mag=medfilt(np.degrees(np.arccos(np.clip(1/lv,-1,1)))*np.sign(yaw),7)
    phi_mag=np.clip(phi_mag,-50,50); phi_mag[v<2.2]=0

    # raw accel roll in the recovered bike frame -> ~0 in a steady corner, so adding the
    # coordinated term does NOT double-count (the firmware's smoothed lean would).
    phi_acc=np.degrees(np.arctan2(a_lat,a_up))
    straight=(v>5)&(np.abs(yaw)<3)&(fix>0)               # moving-straight zero = sidestand-safe
    bias=np.median(phi_acc[straight]) if straight.sum()>20 else (np.median(phi_acc[v<0.6]) if (v<0.6).any() else 0.0)
    phi_acc=phi_acc-bias

    has_gps=(fix>0)&gate
    tgt=np.where(has_gps,np.clip(phi_acc+phi_d,-52,52),np.clip(phi_mag,-52,52))
    tgt=medfilt(tgt,5)
    x=np.array([phi_acc[0],0.]);P=np.diag([25.,4.]);H=np.array([[1.,0.]]);fused=base.copy()
    for i in range(1,n):
        F=np.array([[1,-dt[i]],[0,1]]);x=F@x+np.array([roll_rate[i]*dt[i],0])
        P=F@P@F.T+np.array([[3*dt[i],0],[0,0.02*dt[i]]])
        conf=(9 if has_gps[i] else 20)*(1+6*max(0,abs(amag[i]-1)-0.15))
        innov=wrap(tgt[i]-x[0])
        if abs(innov)>22: conf*=(abs(innov)/22)**2             # Huber: reject spikes
        S=P[0,0]+conf;K=P[:,0:1]/S;x=x+(K.flatten()*innov);P=(np.eye(2)-K@H)@P
        fused[i]=np.clip(x[0],-48,48)
    return medfilt(fused,3), best[1]

tot_old=tot_new=cnt=0
for f in sorted(glob.glob(SRC+"ride_*.csv")):
    rows=list(csv.DictReader(open(f)))
    if len(rows)<50:
        shutil.copy(f,DST+os.path.basename(f)); continue
    fused,framecorr=fuse(rows)
    old=np.array([float(r["lean"]) for r in rows])
    for i,r in enumerate(rows): r["lean"]=f"{fused[i]:.1f}"
    with open(DST+os.path.basename(f),"w",newline="") as o:
        w=csv.DictWriter(o,fieldnames=rows[0].keys()); w.writeheader(); w.writerows(rows)
    # quick corner stat
    tot_old+=np.nanmax(np.abs(old)); tot_new+=np.nanmax(np.abs(fused)); cnt+=1
    print(f"{os.path.basename(f):12} frame-match r={framecorr:.2f}  maxlean {np.nanmax(np.abs(old)):4.1f} -> {np.nanmax(np.abs(fused)):4.1f}")
print(f"\npatched {cnt} rides -> {DST}")
