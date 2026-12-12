def apply(p, edits):
    s=open(p).read()
    for a,b in edits:
        assert s.count(a)==1,(p,a[:70],s.count(a)); s=s.replace(a,b)
    open(p,"w").write(s)
E=[
(r"""The baseline fails 14 of 40 design scenes (13 of 40 unseen) because its position hold leaves it 9.2\,m behind the target on average. A pursuit lead of 3.0\,s restores the nominal
6\,m, cutting the failures to 3 of 40 on both scene sets and the wall hits to 0. A speed limit alone removes the hits but costs tracking.""",
 r"""The baseline fails 14 of 40 design scenes (13 of 40 unseen), and its position hold leaves it 9.2\,m behind the target on average. A pursuit lead of 3.0\,s restores the nominal
6\,m, cutting the failures to 3 of 40 on both scene sets and the wall hits to 0; a speed limit alone removes the hits but costs tracking. The lead still fails 11\,\% of the new walk scenes and 10\,\% of unselected walks, and a search for failing scenes found no more."""),
]
for p in ("body.tex","finalreport.tex"): apply(p,E)
