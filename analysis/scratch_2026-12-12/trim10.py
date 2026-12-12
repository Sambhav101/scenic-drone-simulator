def apply(p, edits):
    s=open(p).read()
    for a,b in edits:
        assert s.count(a)==1,(p,a[:70],s.count(a)); s=s.replace(a,b)
    open(p,"w").write(s)
E=[
("Narrow road 3.5\\,m (10) & 0 (0) & 0 (0) & -- \\\\\nNarrow road 3.0\\,m (10) & 10 (0) & 7 (0) & -- \\\\\nNarrow road 2.5\\,m (10) & 10 (4) & 9 (5) & -- \\\\",
 "Narrow road 3.5 / 3.0 / 2.5\\,m (10 each) & 0 / 10 / 10 (0 / 0 / 4) & 0 / 7 / 9 (0 / 0 / 5) & -- \\\\"),
]
for p in ("body.tex","finalreport.tex"): apply(p,E)
