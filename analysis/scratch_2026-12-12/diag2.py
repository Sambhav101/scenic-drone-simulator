import sys, csv, numpy as np
b, run, t0, t1, step = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
d = f"results/tracking/{b}/runs/run_{run:03d}"
T = list(csv.DictReader(open(f"{d}/trace.csv"))); C = list(csv.DictReader(open(f"{d}/controller.csv")))
ct = np.array([float(r["controller_time"]) for r in C])
print("walk  mode  seen  person(x,y)   drone(x,y,z)   goal(x,y)   dh   wall  sees")
last=-1e9
for r in T:
    if r["walking"]!="1": continue
    w=float(r["walk_time"])
    if w<t0 or w>t1 or w-last<step: continue
    last=w
    i=int(np.clip(np.searchsorted(ct,float(r["sim_time"]),side="right")-1,0,len(C)-1)); c=C[i]
    g=(c["goal_x"],c["goal_y"])
    f=lambda s: float(s) if s not in ("",None) else float("nan")
    print(f"{w:5.1f} {c['mode'][:4]:5} {c['seen']:>3} ({float(r['person_x']):6.1f},{float(r['person_y']):6.1f}) ({float(r['drone_x']):6.1f},{float(r['drone_y']):6.1f},{float(r['drone_z']):4.1f}) ({f(g[0]):6.1f},{f(g[1]):6.1f}) {float(r['dist_horizontal_to_person']):5.1f} {float(r['dist_nearest_building']):5.2f} {r['drone_sees']}")
