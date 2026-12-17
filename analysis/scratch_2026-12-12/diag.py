import sys, csv, numpy as np
b, run = sys.argv[1], int(sys.argv[2])
d = f"results/tracking/{b}/runs/run_{run:03d}"
T = list(csv.DictReader(open(f"{d}/trace.csv"))); C = list(csv.DictReader(open(f"{d}/controller.csv")))
ct = np.array([float(r["controller_time"]) for r in C]); cm = [r["mode"] for r in C]
st = np.array([float(r["sim_time"]) for r in T])
idx = np.clip(np.searchsorted(ct, st, side="right")-1, 0, len(C)-1)
walk = np.array([float(r["walk_time"]) for r in T]); w = np.array([int(r["walking"]) for r in T])==1
mode = np.array([cm[i] for i in idx]); dh = np.array([float(r["dist_horizontal_to_person"]) for r in T])
sees = np.array([int(r["drone_sees"]) for r in T]); wall = np.array([float(r["dist_nearest_building"]) for r in T])
px = np.array([float(r["person_x"]) for r in T]); py = np.array([float(r["person_y"]) for r in T])
walk,mode,dh,sees,wall = walk[w],mode[w],dh[w],sees[w],wall[w]; px,py=px[w],py[w]
def segs(key, keep=None):
    out=[]; s=0
    for i in range(1,len(key)+1):
        if i==len(key) or key[i]!=key[s]:
            out.append((key[s], round(walk[s],1), round(walk[i-1],1))); s=i
    return out
print(b, run)
print(" modes  :", [(m[:3],x,y) for m,x,y in segs(mode)])
print(" hidden :", [(x,y) for v,x,y in segs(sees) if v==0 and y-x>=0.5])
o = dh>15
if o.any():
    print(f" dh>15  : {walk[o][0]:.1f}..{walk[o][-1]:.1f} s, max {dh.max():.1f} at {walk[dh.argmax()]:.1f} s in {mode[dh.argmax()]}; modes while >15: {dict(zip(*np.unique(mode[o],return_counts=True)))}")
print(f" wall   : min {wall.min():.2f} m at {walk[wall.argmin()]:.1f} s ({mode[wall.argmin()]})")
