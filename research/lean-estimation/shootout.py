#!/usr/bin/env python3.11
"""
Lean-angle filter shootout across all rides. Estimators:
  base   firmware today          accel-direction complementary        (IMU)
  mag    accel magnitude         acos(1/|a|)                          (IMU, no GPS)
  coord  Mimmo coordinated turn  atan(V*yaw/g), fused w/ gyro          (IMU+GPS)
  omega  2021 gyro-ratio         atan(wy/wz) (null-pitch)             (IMU, no accel/GPS)
  ekf21  2021 EKF                W*phi_d + (1-W)*phi_omega             (IMU+GPS)
  ekf22  2022 two-step KF        accel-mag yaw + arcsin roll          (IMU+GPS)
  freq   Savino freq-separation  hp(int roll rate)+lp(phi_omega)      (IMU)
  gpsref phi_gnss from GPS course (independent judge)                 (GPS)

No ground truth exists, so the score is correlation with the GPS-course estimate
(the only one using neither the gyro nor the accelerometer). Methods that need the
bike LATERAL axis are frame-limited offline (weak forward reconstruction) and are
flagged (*) -- they belong on-device where the frame is calibrated.
"""
import csv, glob, math
import numpy as np
G=9.80665

def load(p):
    rows=list(csv.DictReader(open(p)))
    def c(n,cast=float,d=0.0):
        o=[]
        for r in rows:
            try:o.append(cast(r.get(n,"")))
            except:o.append(d)
        return np.array(o)
    return dict(t=c("t_ms")/1000,spd=c("speed_kmh")/3.6,head=c("heading"),
        lean=c("lean"),fix=c("fix",int,0),
        ax=c("ax"),ay=c("ay"),az=c("az"),gx=c("gx"),gy=c("gy"),gz=c("gz"))

def unit(v):
    n=np.linalg.norm(v); return v/n if n>1e-9 else v
def align(sig,ref,m):
    if m.sum()<20: return 1.0
    c=np.corrcoef(sig[m],ref[m])[0,1]; return -1.0 if (np.isfinite(c) and c<0) else 1.0
def wrap(x): return (x+180)%360-180

def analyse(path):
    d=load(path); n=len(d["t"]); t=d["t"]
    A=np.column_stack([d["ax"],d["ay"],d["az"]]); Gy=np.column_stack([d["gx"],d["gy"],d["gz"]])
    dt=np.clip(np.gradient(t),1e-3,0.5); amag=np.linalg.norm(A,axis=1)
    v=d["spd"]; fix=d["fix"]; phi_base=d["lean"]

    # up axis (reliable), horizontal basis
    gm=np.linalg.norm(Gy,axis=1); rest=(v<0.6)&(gm<8)&(np.abs(amag-1)<0.15)
    seed=np.where(rest & (np.arange(n)<n*0.5))[0]
    up=unit(A[seed[:200]].mean(0)) if len(seed) else unit(A[:50].mean(0))
    ref=np.array([1.,0,0]);
    if abs(ref@up)>0.9: ref=np.array([0,1.,0])
    e1=unit(ref-up*(ref@up)); e2=np.cross(up,e1)

    yaw=np.clip(Gy@up,-150,150)                       # yaw rate about up (deg/s), reliable
    yaw*=align(np.arctan(v*np.radians(yaw)),phi_base,(v>4)&(np.abs(phi_base)>4))
    gate=v>2.2
    phi_d=np.clip(np.degrees(np.arctan(v*np.radians(yaw)/G)),-55,55); phi_d[~gate]=0

    # pick lateral axis so gyro-ratio phi_omega agrees with coordinated phi_d (resolve
    # the offline forward ambiguity; GPS-course judge is NOT used here, stays independent)
    cm0=(v>4)&(np.abs(phi_d)>4)&(fix>0)
    best=(0,-9)
    for deg in range(0,360,3):
        a=math.radians(deg); lat=math.cos(a)*e1+math.sin(a)*e2
        wy=Gy@lat; wz=Gy@up
        po=np.degrees(np.arctan(wy/np.where(np.abs(wz)<1e-3,np.nan,wz)))
        m=cm0&np.isfinite(po)
        if m.sum()<30: continue
        c=np.corrcoef(po[m],phi_d[m])[0,1]
        if np.isfinite(c) and c>best[1]: best=(deg,c)
    a=math.radians(best[0]); lat=math.cos(a)*e1+math.sin(a)*e2; fwd=np.cross(up,lat)
    a_lat=A@lat; a_up=A@up; roll_rate=Gy@fwd; wy=Gy@lat; wz=Gy@up

    # ---- estimators ----
    # mag (IMU-only): total accel magnitude
    mag=np.degrees(np.arccos(np.clip(1/np.maximum(amag,1e-6),-1,1)))*np.sign(yaw)
    phi_mag=np.convolve(mag,np.ones(5)/5,mode="same"); phi_mag[v<2.2]=0

    # coord: complementary toward phi_base+phi_d
    phi_av=np.clip(phi_base+phi_d,-60,60); rr=np.gradient(phi_base)/dt
    x=phi_base[0];P=25.;phi_coord=np.zeros(n)
    for i in range(1,n):
        x+=rr[i]*dt[i];P+=4*dt[i]
        r=9*(1+6*max(0,abs(amag[i]-1)-0.15));K=P/(P+r);x+=K*wrap(phi_av[i]-x);P=(1-K)*P
        phi_coord[i]=np.clip(x,-60,60)

    # omega (2021 gyro-ratio, IMU-only, *frame): atan(wy/wz)
    phi_om=np.degrees(np.arctan(wy/np.where(np.abs(wz)<1e-2,np.nan,wz)))
    phi_om=np.where(np.abs(wz)>2, phi_om, 0.0)          # only trust while actually turning
    phi_om=np.nan_to_num(np.convolve(np.nan_to_num(phi_om),np.ones(5)/5,mode="same"))
    phi_om*=align(phi_om,phi_base,(np.abs(phi_base)>4)&(np.abs(wz)>3))

    # ekf21 (2021): [phi,bias]; predict phi+=dt(roll_rate-b); meas W*phi_d+(1-W)*phi_om
    Wt=np.exp(-(np.radians(phi_d)**2)/0.04)
    z21=Wt*phi_d+(1-Wt)*phi_om
    x2=np.array([phi_base[0],0.]);Pm=np.diag([25.,4.]);H=np.array([[1.,0.]])
    phi_ekf21=np.zeros(n)
    for i in range(1,n):
        F=np.array([[1,-dt[i]],[0,1]]);x2=F@x2+np.array([roll_rate[i]*dt[i],0])
        Pm=F@Pm@F.T+np.array([[3*dt[i],0],[0,0.02*dt[i]]])
        S=Pm[0,0]+9;Kk=Pm[:,0:1]/S;x2=x2+(Kk.flatten()*wrap(z21[i]-x2[0]));Pm=(np.eye(2)-Kk@H)@Pm
        phi_ekf21[i]=np.clip(x2[0],-60,60)

    # ekf22 (2022, *frame): yaw from accel-mag, roll from arcsin coordinate transform
    psi=np.sign(wz)*np.sqrt(np.clip(a_lat**2+a_up**2-1,0,None))*G/np.maximum(v,1.0)  # rad/s
    psi[~gate]=0
    phi22=np.zeros(n)
    for i in range(1,n):
        num=a_lat[i]*G*math.cos(math.radians(phi22[i-1])) - v[i]*psi[i]
        den=a_up[i]*G if abs(a_up[i])>0.2 else 0.2*G
        phi22[i]=math.degrees(math.asin(max(-1,min(1,num/den)))) if gate[i] else phi22[i-1]
    phi22=np.convolve(phi22,np.ones(5)/5,mode="same"); phi22=np.clip(phi22,-60,60)
    phi22*=align(phi22,phi_base,np.abs(phi_base)>4)

    # freq (Savino freq-separation): integrate roll_rate, drift-correct slowly to phi_om
    xf=phi_base[0];phi_freq=np.zeros(n);tau=1.5
    for i in range(1,n):
        xf+=roll_rate[i]*dt[i]; k=dt[i]/tau; xf+=k*wrap(phi_om[i]-xf)
        phi_freq[i]=np.clip(xf,-60,60)

    # gps-course reference
    hu=np.degrees(np.unwrap(np.radians(d["head"])))
    cr=np.convolve(np.gradient(hu)/dt,np.ones(9)/9,mode="same"); cr[fix==0]=0
    cr*=align(np.arctan(v*np.radians(cr)),phi_base,(v>4)&(np.abs(phi_base)>4))
    gpsref=np.clip(np.degrees(np.arctan(v*np.radians(cr)/G)),-55,55); gpsref[~gate]=0

    ests={"base":phi_base,"mag":phi_mag,"coord":phi_coord,"omega*":phi_om,
          "ekf21":phi_ekf21,"ekf22*":phi22,"freq*":phi_freq,"gpsref":gpsref}
    yr=np.abs(np.convolve(yaw,np.ones(7)/7,mode="same"))
    cm=(v>4)&(yr>6)&(fix>0)
    good=cm&(np.abs(gpsref)>0)
    out={}
    for k,ph in ests.items():
        mn=np.nanmean(np.abs(ph[cm])) if cm.any() else np.nan
        r=np.corrcoef(ph[good],gpsref[good])[0,1] if good.sum()>20 else np.nan
        out[k]=(mn,r)
    return out,int(cm.sum()),ests,cm,best[1]

if __name__=="__main__":
    base="../../toolkit/examples/goa-chorla/"
    files=sorted(glob.glob(base+"ride_*.csv"))
    order=["base","mag","coord","omega*","ekf21","ekf22*","freq*","gpsref"]
    agg={k:[] for k in order}
    print(f"{'ride':10}{'corners':>8}  "+"".join(f"{k:>8}" for k in order)+"   (r vs GPS)")
    for f in files:
        res,ncm,ests,cm,fc=analyse(f)
        # only aggregate rides with a usable GPS reference
        usable = np.isfinite(res["gpsref"][1]) and ncm>200
        line=f"{f.split('/')[-1].replace('.csv',''):10}{ncm:8}  "
        for k in order:
            r=res[k][1]; line+=f"{r:8.2f}" if np.isfinite(r) else f"{'-':>8}"
            if usable and np.isfinite(r): agg[k].append(r)
        print(line+("" if usable else "  (skip:lowGPS)"))
    print("\n=== aggregate: median r vs GPS-course  &  median mean|lean| in corners ===")
    print(f"{'estimator':10}{'medias r':>10}{'n rides':>9}")
    # recompute mean|lean| medians
    meanl={k:[] for k in order}
    for f in files:
        res,ncm,_,_,_=analyse(f)
        if np.isfinite(res['gpsref'][1]) and ncm>200:
            for k in order:
                if np.isfinite(res[k][0]): meanl[k].append(res[k][0])
    for k in order:
        rr=np.median(agg[k]) if agg[k] else float('nan')
        ml=np.median(meanl[k]) if meanl[k] else float('nan')
        print(f"{k:10}{rr:10.2f}{len(agg[k]):9}   mean|lean|~{ml:4.1f}deg")
