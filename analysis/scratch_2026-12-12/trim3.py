def apply(p, edits):
    s=open(p).read()
    for a,b in edits:
        assert s.count(a)==1,(p,a[:70],s.count(a)); s=s.replace(a,b)
    open(p,"w").write(s)
E=[
("Low buildings & 14 (4) & 2 (0) \\\\\n","Low buildings & 14 (4) & 2 (0) \\\\\nUnselected walks (30, no occlusion filter) & 11 (6) & 3 (2) \\\\\n"),
(r"""A fifth family, narrow roads between two buildings,""",
 r"""The scenes above keep the filter that an ideal follower loses sight once, so we also flew 30 scenes without it (unselected walks; the drone loses sight at least once in 17 baseline and 9 lead flights): the baseline still fails 11 (37\,\%, 95\,\% interval 22--54; 6 by a wall hit) and the lead 3 (10\,\%, 3--26; 2 by a wall hit). The selection therefore does not make the baseline fail, and failures were not rare in any set we flew.
A fifth family, narrow roads between two buildings,"""),
]
for p in ("body.tex","finalreport.tex"): apply(p,E)
