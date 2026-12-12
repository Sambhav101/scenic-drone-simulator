def apply(p, edits):
    s=open(p).read()
    for a,b in edits:
        assert s.count(a)==1,(p,a[:70],s.count(a)); s=s.replace(a,b)
    open(p,"w").write(s)
E=[
("Proven, zonotope $e=0$ & 88 & 166 & 96 & 166 \\\\\n",""),
("2.0 & 6 & 3 & 4 / 2 & & 6 & 2 & 4 / 2 \\\\\n",""),
(r"""\includegraphics[width=\linewidth]{lead_follow}""",r"""\includegraphics[width=0.82\linewidth]{lead_follow}"""),
("With $e=0$ the sound proof covers 49\\,\\% and 77\\,\\%. Applying","Applying"),
]
for p in ("body.tex","finalreport.tex"): apply(p,E)
