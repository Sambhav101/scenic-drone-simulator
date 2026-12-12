def apply(p, edits):
    s=open(p).read()
    for a,b in edits:
        assert s.count(a)==1,(p,a[:70],s.count(a)); s=s.replace(a,b)
    open(p,"w").write(s)
E=[
(r"""The lead was tuned on one distribution, so we flew 30 new scenes (unseen seeds) of each of four families with the baseline and the 3.0\,s lead, with no retuning (Table~\ref{tab:fam}).
The families change only the scene generator and keep the filter that an ideal follower loses sight once: U-turn walks (half the legs turn back by $180^\circ\pm15^\circ$), zigzag walks (3--7\,m legs, alternate turns of $60$--$110^\circ$), curved walks (arcs of 8--20\,m radius) and low buildings (3 of 6 buildings 3--7\,m tall, below the 8\,m flight height, which the planner still avoids as obstacles).""",
 r"""The lead was tuned on one distribution, so we flew 30 unseen scenes of each of four families with no retuning (Table~\ref{tab:fam}); each keeps the filter that an ideal follower loses sight once: U-turn walks (half the legs turn back), zigzag walks (3--7\,m legs, alternate turns of $60$--$110^\circ$), curved walks (arcs of 8--20\,m radius) and low buildings (3 of 6 buildings 3--7\,m tall, below the flight height but still obstacles)."""),
(r"""\textbf{Scene families.} The unchanged model on the 150 scenes per controller of the five families of Sec.~\ref{sec:repair} predicts the logged $d_h$ with a largest window error of 0.57\,m (baseline) and 0.48\,m (lead), against 0.42\,m before.
The sound zonotope proves $G(d_h\le15)$ in 7\,\% of 671 baseline windows and 24\,\% of 792 lead windows; 37 and 5 windows really exceed 15\,m, and the error tube never misses one.
Of the switches, 184 baseline and 94 lead ones can be analysed; 30 and 7 end within 0.5\,m of a wall. The tube flags all 37 with six false alarms.
The lead's seven violations are in zigzag (3), narrow-road (2), U-turn (1) and curved (1) scenes, none in low buildings (per family: \emph{lead\_family\_table.txt} in the repository).""",
 r"""\textbf{Scene families.} On the 150 scenes per controller of the five families of Sec.~\ref{sec:repair} the unchanged model predicts the logged $d_h$ with a largest window error of 0.57\,m (baseline) and 0.48\,m (lead), against 0.42\,m before.
The sound zonotope proves $G(d_h\le15)$ in 7\,\% of 671 baseline windows and 24\,\% of 792 lead windows; 37 and 5 windows really exceed 15\,m, and the error tube never misses one.
Of the switches, 184 baseline and 94 lead ones can be analysed; 30 and 7 end within 0.5\,m of a wall, and the tube flags all 37 with six false alarms (per family: \emph{lead\_family\_table.txt} in the repository)."""),
(r"""Over the 61 switches of the lead batches, a drone slower than 0.6\,m/s half a second before the loss stays hidden a median 2.6\,s against 1.3\,s above 1.2\,m/s, and 6 of those 13 slow switches are in failing scenes.""",
 r"""Over the 61 lead switches, a drone slower than 0.6\,m/s half a second before the loss stays hidden a median 2.6\,s against 1.3\,s above 1.2\,m/s."""),
(r"""It found no more failures: 3, 3 and 1 of 24 flights fail (round 0 is uniform sampling: 12\,\%, interval 4--31\,\%); with about three failures per round the elite set mostly held scenes that did not fail.""",
 r"""It found no more failures: 3, 3 and 1 of 24 flights fail (round 0 is uniform sampling: 12\,\%, interval 4--31\,\%), and with about three failures per round most elites did not fail."""),
(r"""(fitted on the same 40 flights they are tested on, apart from the held-out prediction check)""",r"""(fitted on the same 40 flights they are tested on, apart from the held-out prediction check)"""),
]
for p in ("body.tex","finalreport.tex"): apply(p,E)
