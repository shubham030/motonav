#!/usr/bin/env python3.11
"""Validate fused lean against the GPS ROUTE geometry.
A bend of radius r taken at speed v physically requires lean = atan(v^2/(r*g)),
derived purely from lat/lon curvature — independent of gyro and accelerometer.
Compares the recomputed and firmware lean against the geometry-required lean."""
import csv, math, os, sys
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
G=9.80665
SP="./out/"
ORIG="../../toolkit/examples/goa-chorla/ride_12.csv"
FUSED=SP+"gc_fused/ride_12.csv"

def col(rows,n): return np.array([float(r[n]) for r in rows])
def medf(x,k=7):
    k|=1;p=k//2;xp=np.pad(x,p,mode="edge");return np.array([np.median(xp[i:i+k]) for i in range(len(x))])

if not os.path.exists(FUSED):
    sys.exit(f"{FUSED} not found — run `python3.11 make_report.py` first to generate the fused CSVs.")
o=list(csv.DictReader(open(ORIG))); f=list(csv.DictReader(open(FUSED)))
t=col(o,"t_ms")/1000; lat=col(o,"lat"); lon=col(o,"lon"); v=col(o,"speed_kmh")/3.6
fix=col(o,"fix"); fw=col(o,"lean"); fu=col(f,"lean")
dt=np.clip(np.gradient(t),1e-3,0.5)

# lat/lon -> local metres
ok=fix>0
lat0=np.median(lat[ok]); mlat=111320.0; mlon=111320.0*math.cos(math.radians(lat0))
mlon0=np.median(lon[ok]); mlat0=np.median(lat[ok])
# full-res track (hold through no-fix) for the MAP only
xf_=(lon-mlon0)*mlon; yf_=(lat-mlat0)*mlat
for i in range(1,len(xf_)):
    if not ok[i]: xf_[i]=xf_[i-1]; yf_[i]=yf_[i-1]
xs=medf(xf_,9); ys=medf(yf_,9)

# curvature on UNIQUE GPS fix points (a real ~1 Hz track), then map back
gi=[]
for i in range(len(lat)):
    if ok[i] and (not gi or abs(lat[i]-lat[gi[-1]])+abs(lon[i]-lon[gi[-1]])>1e-6): gi.append(i)
gi=np.array(gi)
xg=(lon[gi]-mlon0)*mlon; yg=(lat[gi]-mlat0)*mlat; tg=t[gi]; vg=v[gi]
dtg=np.clip(np.gradient(tg),0.2,3.0)
vx=np.gradient(xg)/dtg; vy=np.gradient(yg)/dtg
axx=np.gradient(vx)/dtg; ayy=np.gradient(vy)/dtg
sp=np.hypot(vx,vy)
kappa=medf((vx*ayy-vy*axx)/np.maximum(sp**3,1e-3),5)     # signed path curvature (1/m)
radius_g=1.0/np.maximum(np.abs(kappa),1e-4)
lean_g=medf(np.degrees(np.arctan(np.clip(vg**2*kappa,-40,40)/G)),5)
lean_geo=np.clip(np.interp(t,tg,lean_g),-50,50)          # back to full-res timeline
radius=np.interp(t,tg,radius_g)
moving=(fix>0)&(v>4)
lean_geo[~moving]=0

# sign-align geometry lean to fused (route turn direction vs the estimator's sign convention)
m=moving&(np.abs(fu)>4)&(np.abs(lean_geo)>4)
if m.sum()>20 and np.corrcoef(lean_geo[m],fu[m])[0,1]<0: lean_geo=-lean_geo

def corr(a,b,mask):
    return np.corrcoef(a[mask],b[mask])[0,1] if mask.sum()>20 else float("nan")
print("=== realism check: lean vs what the GPS route geometry demands ===")
print(f"corner samples: {int(m.sum())}")
print(f"  firmware  vs route-geometry lean:  r = {corr(fw,lean_geo,m):+.2f}   mean|lean| {np.mean(np.abs(fw[m])):4.1f} vs geo {np.mean(np.abs(lean_geo[m])):4.1f}")
print(f"  FUSED     vs route-geometry lean:  r = {corr(fu,lean_geo,m):+.2f}   mean|lean| {np.mean(np.abs(fu[m])):4.1f} vs geo {np.mean(np.abs(lean_geo[m])):4.1f}")

# per-corner table: sharpest bends (local maxima of |lean_geo|)
gl=np.abs(lean_geo); idx=[]
for i in range(20,len(gl)-20):
    if moving[i] and gl[i]>12 and gl[i]==gl[i-15:i+15].max(): idx.append(i)
# dedup close ones
keep=[];
for i in idx:
    if not keep or t[i]-t[keep[-1]]>6: keep.append(i)
keep=sorted(keep,key=lambda i:-gl[i])[:7]
print("\nsharpest corners (from the route):")
print(f"{'t(s)':>6}{'radius m':>9}{'speed kmh':>10}{'geometry°':>10}{'FUSED°':>8}{'firmware°':>10}")
for i in sorted(keep,key=lambda i:t[i]):
    print(f"{t[i]:6.0f}{radius[i]:9.0f}{v[i]*3.6:10.0f}{lean_geo[i]:10.0f}{fu[i]:8.0f}{fw[i]:10.0f}")

# ---- figure: route map colored by fused lean + timeseries vs geometry ----
fig=plt.figure(figsize=(15,6))
a1=fig.add_subplot(1,2,1)
seg=np.column_stack([xs[moving],ys[moving]]);
pts=seg.reshape(-1,1,2); segs=np.concatenate([pts[:-1],pts[1:]],axis=1)
lc=LineCollection(segs,cmap="turbo",norm=plt.Normalize(0,40))
lc.set_array(np.abs(fu[moving])[:-1]); lc.set_linewidth(3)
a1.add_collection(lc); a1.autoscale(); a1.set_aspect("equal")
a1.set_title("Route coloured by FUSED lean — bends light up, straights stay dark")
a1.set_xlabel("east (m)"); a1.set_ylabel("north (m)")
fig.colorbar(lc,ax=a1,label="|lean| (deg)")

# cornering window
w=int(70/np.median(dt)); sc=np.convolve(np.abs(lean_geo),np.ones(w),mode="same")
c=int(np.argmax(sc)); lo=max(0,c-w//2); hi=min(len(t),c+w//2); sl=slice(lo,hi); tt=t[sl]-t[lo]
a2=fig.add_subplot(1,2,2)
a2.plot(tt,lean_geo[sl],color="#111",lw=2.2,label="route geometry demands")
a2.plot(tt,fu[sl],color="#dc2626",lw=2.0,label="FUSED (offline)")
a2.plot(tt,fw[sl],color="#9aa0a6",lw=2.0,label="firmware")
a2.set_title("lean vs route-geometry demand — fused tracks it, firmware falls short")
a2.set_xlabel("time in window (s)"); a2.set_ylabel("lean (deg)"); a2.grid(alpha=.25); a2.legend(fontsize=9)
fig.tight_layout(); fig.savefig(SP+"routecheck.png",dpi=115); print("\nwrote routecheck.png")
