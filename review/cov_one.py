import json, math, sys, time
from shapely.geometry import LineString
name, mode = sys.argv[1], sys.argv[2]
pos=[tuple(r[1]) for r in json.load(open(f'results/vacuum/traces/{name}.json'))['results']['VacuumPosition']]
# sample k at t=k*0.26; last k with t<=300 is 1153; every-2nd subsampling uses up to 1152
pts=pos[:1153:2]
if mode=='filter':
    k=[pts[0]]
    for p in pts[1:]:
        if math.dist(p,k[-1])>=0.001: k.append(p)
    pts=k
t=time.time()
a=LineString(pts).buffer(0.1675).area/25.0
print(name,mode,len(pts),'%.6f'%a,'%.1fs'%(time.time()-t))
