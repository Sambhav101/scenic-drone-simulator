import json, csv, math, numpy as np
from drone.walk import Walk, default_walk_settings
from drone.geometry import segment_hits_box
from scipy.stats import spearmanr
def hidden_total(sc):
    s={**default_walk_settings(), **{k:v for k,v in sc["walk_settings"].items() if k in default_walk_settings()}}
    w=Walk(sc["walk"]["waypoints"], sc["walk"]["speed_mps"]); lag=s["follow_distance_m"]/w.speed
    ts=np.arange(lag,w.duration+1e-9,s["sight_check_step_s"]); n=0; ep=0; prev=False
    for t in ts:
        eye=(*w.position(t),s["eye_height_m"]); fol=(*w.position(t-lag),s["follow_height_m"])
        h=any(segment_hits_box(fol,eye,b) for b in sc["obstacles"]); n+=h; ep+=(h and not prev); prev=h
    return n*s["sight_check_step_s"], ep
rows=[]
for b,base in (("baseline","results/tracking/baseline"),("baseline_new","../scenic-run-v1/results/tracking/baseline_new")):
    for r in csv.DictReader(open(f"results/tracking/{b}/robustness.csv")):
        sc=json.load(open(f"{base}/runs/{r['run']}/scene.json"))
        ht,ep=hidden_total(sc)
        rows.append((ht,ep,sc["walk"]["speed_mps"],r["satisfied"]=="False",r["layout"] if "layout" in r else ""))
A=np.array([(a,b,c,d) for a,b,c,d,_ in rows],float)
print("scenes",len(A),"failing",int(A[:,3].sum()))
print("ideal-follower hidden time per scene (s): min %.1f median %.1f max %.1f; episodes median %d"%(A[:,0].min(),np.median(A[:,0]),A[:,0].max(),np.median(A[:,1])))
for name,col,edges in (("ideal hidden time (s)",0,[0,1,2,4,99]),("hidden episodes",1,[0,1,2,3,99]),("walk speed (m/s)",2,[0,1.0,1.3,1.5,9])):
    print(name)
    for lo,hi in zip(edges[:-1],edges[1:]):
        m=(A[:,col]>=lo)&(A[:,col]<hi) if col!=1 else (A[:,col]>=lo)&(A[:,col]<hi)
        if m.sum(): print(f"  [{lo},{hi}) n={m.sum():2d} failing {int(A[m,3].sum()):2d} ({100*A[m,3].mean():.0f}%)")
print("spearman fail~hidden time", spearmanr(A[:,0],A[:,3]), "fail~speed", spearmanr(A[:,2],A[:,3]))
