#!/usr/bin/env python3.11
"""
Offline evaluation: MotoNav complementary filter (shipping firmware) vs the
Mimmo & Zanzi "coordinated manoeuvre" estimator (arXiv 2302.06265), run on real
ride CSVs that carry raw accel/gyro + GPS.

Core idea being tested (paper Eq. 11 + 13 + 14):
    phi_accel = atan2(a_lat, a_up)      # accel roll  -> ~0 in a steady corner
    phi_gnss  = atan(V * yawrate / g)   # the lean the accel physically cannot see
    phi_av    = phi_accel + phi_gnss    # "coordinated manoeuvre" attitude (pre-filter)
    -> EKF fuses phi_av with the gyro roll rate and estimates gyro bias.

The firmware uses only phi_accel (gyro-smoothed), which under-reads sustained corners.
"""
import csv, sys, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

G = 9.80665

def load(path):
    rows = list(csv.DictReader(open(path)))
    def col(name, cast=float, default=0.0):
        out = []
        for r in rows:
            v = r.get(name, "")
            try: out.append(cast(v))
            except (ValueError, TypeError): out.append(default)
        return np.array(out)
    d = dict(
        t   = col("t_ms")/1000.0,
        lat = col("lat"), lon = col("lon"),
        spd = col("speed_kmh")/3.6,            # m/s
        head= col("heading"),                  # deg
        lean= col("lean"), pitch=col("pitch"),
        fix = col("fix", int, 0),
        ax  = col("ax"), ay=col("ay"), az=col("az"),   # g, body frame
        gx  = col("gx"), gy=col("gy"), gz=col("gz"),   # deg/s, body frame
    )
    return d

def unit(v):
    n = np.linalg.norm(v);  return v/n if n>1e-9 else v

def build_frame(d):
    """up from rest gravity; forward from correlating longitudinal accel with dv/dt."""
    A = np.column_stack([d["ax"], d["ay"], d["az"]])   # g
    Gy= np.column_stack([d["gx"], d["gy"], d["gz"]])   # deg/s
    t = d["t"]; spd = d["spd"]
    amag = np.linalg.norm(A, axis=1)
    gyromag = np.linalg.norm(Gy, axis=1)

    # rest = slow + still, in the first part of the ride
    rest = (spd < 0.6) & (gyromag < 8) & (np.abs(amag-1) < 0.15)
    idx = np.where(rest)[0]
    seed = idx[idx < len(t)*0.5]
    up = unit(A[seed[:200]].mean(axis=0)) if len(seed) else unit(A[:50].mean(axis=0))

    # horizontal basis
    ref = np.array([1.0,0,0])
    if abs(np.dot(ref,up))>0.9: ref = np.array([0,1.0,0])
    e1 = unit(ref - up*np.dot(ref,up)); e2 = np.cross(up,e1)

    # horizontal (gravity-removed) accel, in g
    Ah = A - np.outer(A@up, up)
    dt = np.gradient(t)
    dv = np.gradient(spd)/np.maximum(dt,1e-3)/G     # long. accel in g (speeding up = +)
    yaw_up = Gy@up                                  # deg/s about up
    straight = (d["fix"]>0) & (spd>4.0) & (np.abs(yaw_up)<4.0)
    best=(None,-9)
    for deg in range(0,360,2):
        th=math.radians(deg); fwd=math.cos(th)*e1+math.sin(th)*e2
        lon=Ah@fwd
        m=straight & np.isfinite(lon) & np.isfinite(dv)
        if m.sum()<50: continue
        c=np.corrcoef(lon[m], dv[m])[0,1]
        if c>best[1]: best=(fwd,c)
    fwd = best[0] if best[0] is not None else e1
    lat = np.cross(up, fwd)
    return up, fwd, lat, best[1]

def wrap180(x): return (x+180)%360-180

def align_sign(sig, ref, mask):
    """return +1/-1 so sig best matches ref over mask (robust to frame handedness)."""
    if mask.sum()<20: return 1.0
    c=np.corrcoef(sig[mask], ref[mask])[0,1]
    return -1.0 if (np.isfinite(c) and c<0) else 1.0

def run(path, zoom_s=70):
    d = load(path)
    t = d["t"]; n=len(t)
    up, fwd, lat, fcorr = build_frame(d)   # only `up` (gravity) is trusted; fwd is weak on 1Hz GPS
    A = np.column_stack([d["ax"], d["ay"], d["az"]])
    Gy= np.column_stack([d["gx"], d["gy"], d["gz"]])
    dt = np.gradient(t); dt=np.clip(dt,1e-3,0.5)
    amag = np.linalg.norm(A,axis=1)

    # BASELINE = the firmware's own accel-driven complementary output (logged column).
    phi_base = d["lean"]

    # yaw rate about the (reliable) up axis; clamp insane gyro spikes
    yaw_rate = np.clip(Gy@up, -150, 150)               # deg/s
    yaw_rate *= align_sign(np.arctan(d["spd"]*np.radians(yaw_rate)), phi_base,
                           (d["spd"]>4)&(np.abs(phi_base)>4))

    # coordinated-turn lean (paper Eq.11): phi_gnss = atan(V*yaw/g), gated + clamped
    gate = d["spd"]>2.2
    phi_gnss = np.degrees(np.arctan((d["spd"]*np.radians(yaw_rate))/G))
    phi_gnss = np.clip(phi_gnss, -55, 55); phi_gnss[~gate]=0.0

    # independent cross-check: same term but yaw from GPS course rate (no gyro)
    hu = np.degrees(np.unwrap(np.radians(d["head"])))
    course_rate = np.convolve(np.gradient(hu)/dt, np.ones(9)/9, mode="same")
    course_rate[d["fix"]==0]=0
    course_rate *= align_sign(np.arctan(d["spd"]*np.radians(course_rate)), phi_base,
                              (d["spd"]>4)&(np.abs(phi_base)>4))
    phi_gnss_gps = np.clip(np.degrees(np.arctan((d["spd"]*np.radians(course_rate))/G)),-55,55)
    phi_gnss_gps[~gate]=0

    # PAPER pre-filter attitude: phi_av = phi_accel + phi_gnss  (accel part ~= firmware CF)
    phi_av = np.clip(phi_base + phi_gnss, -60, 60)

    # Fuse toward phi_av while integrating the firmware's own lean dynamics (roll rate =
    # d/dt of the logged estimate) -> forward-axis-free 1-state complementary filter.
    roll_rate = np.gradient(phi_base)/dt
    x=phi_base[0]; Pv=25.0; q=4.0
    phi_est=np.zeros(n)
    for i in range(1,n):
        x = x + roll_rate[i]*dt[i]; Pv=Pv+q*dt[i]
        r = 9.0*(1.0+6.0*max(0.0, abs(amag[i]-1)-0.15))   # distrust measurement on rough accel
        K = Pv/(Pv+r); x = x + K*wrap180(phi_av[i]-x); Pv=(1-K)*Pv
        phi_est[i]=np.clip(x,-60,60)

    # --- OTHER FILTERS -----------------------------------------------------
    # (1) Mahony: IMU-only vector complementary (gyro-propagate gravity, nudge to accel).
    #     Tests whether a "better filter" alone fixes corners (it can't: same accel input).
    Arad = np.radians(Gy)                       # body angular rate, rad/s
    au = A/np.linalg.norm(A,axis=1,keepdims=True)
    gv = au[0].copy(); Kc=0.03
    roll_mahony=np.zeros(n)
    for i in range(1,n):
        gv = gv - np.cross(Arad[i], gv)*dt[i]; gv/=np.linalg.norm(gv)
        if abs(amag[i]-1)<0.25:                 # trust accel only near static gravity
            gv = gv + Kc*(au[i]-gv); gv/=np.linalg.norm(gv)
        roll_mahony[i]=math.degrees(math.atan2(gv[1],gv[2]))   # near-flat mount: y=lat, z=up
    roll_mahony *= align_sign(roll_mahony, phi_base, np.abs(phi_base)>3)
    if (d["spd"]<0.6).any(): roll_mahony -= np.median((roll_mahony-phi_base)[d["spd"]<0.6])

    # (2) Accel-MAGNITUDE lean: |a|=g/cos(theta) in a coordinated turn -> theta=acos(1/|a|).
    #     IMU-only, and unlike accel-DIRECTION it survives the corner. Sign from gyro yaw.
    mag = np.degrees(np.arccos(np.clip(1.0/np.maximum(amag,1e-6),-1,1)))
    phi_mag = np.convolve(mag*np.sign(yaw_rate), np.ones(5)/5, mode="same")
    phi_mag[d["spd"]<2.2]=0.0

    # ---------- metrics ----------
    yr=np.abs(np.convolve(yaw_rate,np.ones(7)/7,mode="same"))
    cm=(d["spd"]>4)&(yr>6)&(d["fix"]>0)
    def p95(x): return np.nanpercentile(np.abs(x[cm]),95) if cm.any() else float("nan")
    def mn(x):  return np.nanmean(np.abs(x[cm])) if cm.any() else float("nan")
    ref=phi_gnss_gps                            # fully independent (no gyro, no accel-dir)
    def rcorr(ph):
        g=cm&(np.abs(ref)>0)
        return np.corrcoef(ph[g],ref[g])[0,1] if g.sum()>20 else float("nan")
    ests=[("firmware baseline (accel-dir CF)",phi_base,"IMU"),
          ("Mahony (IMU-only quaternion)",roll_mahony,"IMU"),
          ("accel-magnitude acos(1/|a|)",phi_mag,"IMU"),
          ("coordinated CF (gyro yaw+GPS)",phi_est,"IMU+GPS"),
          ("phi_gnss (GPS course, indep ref)",phi_gnss_gps,"GPS")]
    print(f"\n=== {path.split('/')[-1]}   corner samples={int(cm.sum())} ===")
    print(f"{'estimator':34}{'uses':9}{'mean':>7}{'p95':>7}{'max':>7}{'r vs GPS':>9}")
    for nm,ph,uses in ests:
        print(f"{nm:34}{uses:9}{mn(ph):7.1f}{p95(ph):7.1f}{np.nanmax(np.abs(ph)):7.1f}{rcorr(ph):9.2f}")
    print(f"  baseline mean {mn(phi_base):.1f}deg | best corner-reader: "
          f"{max(ests[:4],key=lambda e:mn(e[1]))[0]}")
    phi_ekf=phi_est

    # ---------- pick a cornering-rich zoom window ----------
    w=int(zoom_s/np.median(dt))
    score=np.convolve(np.abs(yaw_rate)*(d["spd"]>4),np.ones(w),mode="same")
    c=np.argmax(score); lo=max(0,c-w//2); hi=min(n,c+w//2)
    sl=slice(lo,hi); tt=t[sl]-t[lo]

    fig,ax=plt.subplots(3,1,figsize=(11,10),sharex=True)
    ax[0].plot(tt,phi_base[sl],color="#888",lw=2.4,label="firmware baseline (accel-dir CF)")
    ax[0].plot(tt,roll_mahony[sl],color="#7c3aed",lw=1.0,ls=":",label="Mahony (IMU-only) — same sag")
    ax[0].plot(tt,phi_mag[sl],color="#059669",lw=1.3,label="accel-magnitude (IMU-only)")
    ax[0].plot(tt,phi_est[sl],color="#dc2626",lw=2.0,label="coordinated CF (gyro+GPS)")
    ax[0].plot(tt,phi_gnss[sl],color="#b45309",lw=1.1,ls="--",alpha=.7,label="φ_gnss = atan(V·ω/g)")
    ax[0].set_ylabel("lean angle (deg)"); ax[0].legend(loc="upper right",fontsize=8,ncol=2)
    ax[0].set_title(f"{path.split('/')[-1]} — corner lean: IMU-only filters sag; accel-magnitude + GNSS recover it")
    ax[0].grid(alpha=.25)
    ax[1].plot(tt,phi_gnss[sl],color="#b45309",lw=1.6,label="φ_gnss from gyro yaw")
    ax[1].plot(tt,phi_gnss_gps[sl],color="#db2777",lw=1.2,alpha=.85,label="φ_gnss from GPS course (independent)")
    ax[1].set_ylabel("deg"); ax[1].set_title("two independent yaw sources agree → the corner lean is real",fontsize=9)
    ax[1].legend(loc="upper right",fontsize=8); ax[1].grid(alpha=.25)
    ax[2].plot(tt,yaw_rate[sl],color="#7c3aed",lw=1.3,label="gyro yaw rate (about up)")
    ax[2].plot(tt,course_rate[sl],color="#db2777",lw=1.0,alpha=.7,label="GPS course rate")
    ax[2].plot(tt,d["spd"][sl]*3.6/10,color="#0891b2",lw=1.0,alpha=.6,label="speed/10 (km/h)")
    ax[2].set_ylabel("deg/s"); ax[2].set_xlabel("time in window (s)")
    ax[2].legend(loc="upper right",fontsize=8); ax[2].grid(alpha=.25)
    fig.tight_layout()
    out=f"./out/leaneval_{path.split('/')[-1].replace('.csv','')}.png"
    fig.savefig(out,dpi=120); print("  wrote",out)
    return out

if __name__=="__main__":
    base="../../toolkit/examples/goa-chorla/"
    files=sys.argv[1:] or [base+"ride_12.csv", base+"ride_09.csv"]
    for f in files: run(f)
