def apply(p, edits):
    s=open(p).read()
    for a,b in edits:
        assert s.count(a)==1,(p,a[:70],s.count(a)); s=s.replace(a,b)
    open(p,"w").write(s)
E=[
(r"width=0.7\linewidth]{lead_follow}",r"width=0.55\linewidth]{lead_follow}"),
("we\nfalsify by the same score over Scenic parameters, by random sampling.","we\nfalsify by the same score over Scenic parameters, by sampling and a small cross-entropy search."),
(r"""A 6\,m
cutting""",r"""A 6\,m
cutting"""),
]
E=E[:2]
for p in ("body.tex","finalreport.tex"): apply(p,E)
