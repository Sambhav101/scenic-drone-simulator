def apply(p, edits):
    s=open(p).read()
    for a,b in edits:
        assert s.count(a)==1,(p,a[:60],s.count(a)); s=s.replace(a,b)
    open(p,"w").write(s)

old1=r"Three scenes still fail with the 3.0\,s lead (design: 1 city and 2 road)."
new1=r"Six scenes still fail with the 3.0\,s lead (three per set, none by a wall hit); we come back to them below."
whatfails=r"""\textbf{What still fails.} Five of the six flights that still fail with the 3.0\,s lead have a target walking at 1.5\,m/s or faster: 5 of 23 such scenes fail against 1 of 57 slower ones (Fisher exact $p=0.007$; we chose the 1.5\,m/s cut after seeing the failures, so this is exploratory).
In the logs the drone follows the planner's route from corner point to corner point and slows to a near stop at each one before taking the next, so it is slow just when the target turns a corner.
In three flights the drone moves at 0.4\,m/s, with the next point 10--12\,m away, when the target disappears, and sees it again only after 5.6--5.8\,s (limit 5\,s) where the ideal follower of the walk generator is hidden for 1.5--2\,s;
a fourth is hidden 4.7\,s and ends 15.6\,m behind. In a fifth, the drone stays at one corner point for 13\,s with the target in view and falls 21\,m behind, because the first point of its route flips between that corner point and a far one as the drone creeps (replaying the planner on the logged positions reproduces the flip).
In the sixth the target walks through a 2.4\,m gap between two buildings, which the drone cannot enter (1.5\,m margin on both sides), so its route to the last sighting is 51\,m instead of 16\,m and it stays hidden for 22\,s, the same cause as the narrow roads below.
Over the 61 switches of the two lead batches, a drone slower than 0.6\,m/s half a second before the loss stays hidden for a median 2.6\,s against 1.3\,s above 1.2\,m/s, and 6 of those 13 slow switches belong to failing scenes.
We did not change the route follower, so this is a reading of the logs, not a tested cause.

"""
fam=r"""\textbf{Scene families.} With the model unchanged we ran the same analysis on the 150 scenes per controller of the five families of Sec.~\ref{sec:repair}. The prediction stays close: the largest window error is 0.57\,m (baseline) and 0.48\,m (lead), against 0.42\,m on the original scenes.
The sound zonotope proves $G(d_h\le15)$ in 7\,\% of 671 baseline windows and 24\,\% of 792 lead windows (3\,\% and 23\,\% on the original scenes); 37 baseline and 5 lead windows really exceed 15\,m, and the error tube never misses one.
Of the Follow$\to$Reacquire switches, 184 baseline and 94 lead ones can be analysed (the lead loses sight about half as often); 30 baseline and 7 lead ones end within 0.5\,m of a wall.
The tube flags all 37 with six false alarms; the sound zonotope with $e$ flags 157 and 91, so it again separates nothing. The seven lead violations are in zigzag (3), narrow-road (2), U-turn (1) and curved (1) scenes, none in low buildings (per family: \texttt{results/reach/lead\_family\_table.txt}).
"""
conc_old=r"and we did not analyse why three lead flights still fail. Not done: polygon (non-box) buildings, a street grid with 90-degree turns, reachability on the new families, a repair round for zigzag walks, and the learned target predictor from the midterm plan."
conc_new=r"and the model was not refitted on the new families. The diagnosis of the six remaining lead failures comes from logs and one planner replay; the route-follower change it points to was not tried. Not done: polygon (non-box) buildings, a street grid with 90-degree turns, a repair round for zigzag walks and for the route follower, and the learned target predictor from the midterm plan."
next_old=r"\textbf{Next.} A tighter disturbance model for the rate-limited phase (it limits every sound proof here), reachability across the Reacquire mode, and the wider scenes."
next_new=r"\textbf{Next.} A route follower that does not stop at corner points, a tighter disturbance model for the rate-limited phase (it limits every sound proof here), and reachability across the Reacquire mode."
anchor=r"\textbf{Other scene families.}"
fig_old=r"""\label{fig:lead}
\end{figure}
"""
for p in ("body.tex","finalreport.tex"):
    apply(p,[(old1,new1),(anchor,whatfails+anchor),(fig_old,fig_old+"\n"+fam),(conc_old,conc_new),(next_old,next_new)])
print("ok")
