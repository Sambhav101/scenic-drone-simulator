def apply(p, edits):
    s=open(p).read()
    for a,b in edits:
        assert s.count(a)==1,(p,a[:70],s.count(a)); s=s.replace(a,b)
    open(p,"w").write(s)
E=[
(r"""The same model reproduces the 9\,m and 6\,m following distances of the baseline and the lead to 0.01\,m, proves $G(d_h\le15)$ for 23\,\% of lead windows against 3\,\% of baseline windows, and flags no lead switch.""",
 r"""The same model reproduces the 9\,m and 6\,m following distances to 0.01\,m and proves $G(d_h\le15)$ for 23\,\% of lead windows against 3\,\% of baseline windows."""),
(r"""A speed limit alone removes the hits but costs tracking, so the number of failing scenes does not improve.
""",r"""A speed limit alone removes the hits but costs tracking.
"""),
(r"""The tube flags all 37 with six false alarms; the sound zonotope flags 157 and 91.""",r"""The tube flags all 37 with six false alarms."""),
]
for p in ("body.tex","finalreport.tex"): apply(p,E)
