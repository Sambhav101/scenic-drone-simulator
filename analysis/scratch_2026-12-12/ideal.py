import json, math, numpy as np
from drone.walk import Walk, default_walk_settings
from drone.geometry import segment_hits_box, horizontal_distance
def longest_hidden(walk, boxes, s):
    lag = s["follow_distance_m"]/walk.speed
    ts = np.arange(lag, walk.duration+1e-9, s["sight_check_step_s"]); hid=[]
    for t in ts:
        eye=(*walk.position(t), s["eye_height_m"]); fol=(*walk.position(t-lag), s["follow_height_m"])
        hid.append(any(segment_hits_box(fol, eye, b) for b in boxes))
    best=cur=0; segs=[]; start=None
    for t,h in zip(ts,hid):
        if h and start is None: start=t
        if not h and start is not None: segs.append((round(start,1),round(t,1))); start=None
    if start is not None: segs.append((round(start,1),round(ts[-1],1)))
    return segs
def run(b, r):
    sc=json.load(open(f"results/tracking/{b}/runs/run_{r:03d}/scene.json"))
    s={**default_walk_settings(), **{k:v for k,v in sc["walk_settings"].items() if k in default_walk_settings()}}
    w=Walk(sc["walk"]["waypoints"], sc["walk"]["speed_mps"])
    boxes=sc["obstacles"]
    # tightest approach of the walk to any wall
    pts=[w.position(t) for t in np.arange(0,w.duration,0.5)]
    mind=min(min(horizontal_distance(p,bx) for bx in boxes) for p in pts)
    segs=longest_hidden(w,boxes,s)
    print(f"{b} run_{r:03d} seed {sc['seed']} speed {w.speed:.2f} ideal-follower hidden (walk-time): {segs}  walk min wall dist {mind:.2f}")
for b,r in [("L30",25),("L30",31),("L30",36),("L30_new",12),("L30_new",35),("L30_new",39)]: run(b,r)
