def apply(p, edits):
    s=open(p).read()
    for a,b in edits:
        assert s.count(a)==1,(p,a[:70],s.count(a)); s=s.replace(a,b)
    open(p,"w").write(s)
E=[
# speed limits paragraph
(r"""Only a limit on the speed \emph{before} the switch removed the wall hits. A 2\,m/s slew limit removes all six on the 40 design scenes and halves the city failures (14 to 7), but the road scenes, which the baseline always passes, then fail 7 of 10, so the total stays 14 (13 on unseen scenes).
Limits of 3.0, 2.5, 2.0 and 1.5\,m/s give 16, 14, 14 and 21 failing scenes and 5, 3, 0 and 0 wall hits. A speed limit trades one failure for another; the lead removes the cause.""",
 r"""Only a limit on the speed \emph{before} the switch removed the wall hits. A 2\,m/s slew limit removes all six on the 40 design scenes and halves the city failures (14 to 7), but the road scenes, which the baseline always passes, then fail 7 of 10, so the total stays 14 (13 on unseen scenes). A speed limit trades one failure for another; the lead removes the cause."""),
# reach paragraph rate limiter detail
(r"""for the model far more often, but most windows stay unproven because the rate limiter widens the set (in one window of baseline run 3 the $y$ tilt is rate-limited in 99.5\,\% of rows; the 8\,s bound there is 7, 10, 18, 32\,m at 2, 4, 6, 8\,s).""",
 r"""for the model far more often, but most windows stay unproven because the rate limiter widens the set."""),
# what still fails: tighter
(r"""In the logs the drone follows the planner's route from corner point to corner point and slows to a near stop at each one before taking the next, so it is slow just when the target turns a corner.
In three flights the drone moves at 0.4\,m/s, with the next point 10--12\,m away, when the target disappears, and sees it again only after 5.6--5.8\,s (limit 5\,s) where the ideal follower of the walk generator is hidden for 1.5--2\,s;
a fourth is hidden 4.7\,s and ends 15.6\,m behind. In a fifth, the drone stays at one corner point for 13\,s with the target in view and falls 21\,m behind, because the first point of its route flips between that corner point and a far one as the drone creeps (replaying the planner on the logged positions reproduces the flip).
In the sixth the target walks through a 2.4\,m gap between two buildings, which the drone cannot enter (1.5\,m margin on both sides), so its route to the last sighting is 51\,m instead of 16\,m and it stays hidden for 22\,s, the same cause as the narrow roads below.
Over the 61 switches of the two lead batches, a drone slower than 0.6\,m/s half a second before the loss stays hidden for a median 2.6\,s against 1.3\,s above 1.2\,m/s, and 6 of those 13 slow switches belong to failing scenes.
We did not change the route follower, so this is a reading of the logs, not a tested cause.""",
 r"""In the logs the drone follows the planner's route from corner point to corner point and slows to a near stop at each one, so it is slow just when the target turns a corner.
In three flights it moves at 0.4\,m/s, the next point 10--12\,m away, when the target disappears, and sees it again only after 5.6--5.8\,s (limit 5\,s) where the ideal follower is hidden 1.5--2\,s;
a fourth is hidden 4.7\,s and ends 15.6\,m behind. In a fifth, the drone sits at one corner point for 13\,s with the target in view and falls 21\,m behind, because the first point of its route flips between that point and a far one (replaying the planner on the logged positions reproduces the flip).
In the sixth the target walks through a 2.4\,m gap that the drone cannot enter (1.5\,m margin each side), so its route to the last sighting is 51\,m instead of 16\,m and it stays hidden 22\,s, the cause of the narrow-road failures below.
Over the 61 switches of the lead batches, a drone slower than 0.6\,m/s half a second before the loss stays hidden a median 2.6\,s against 1.3\,s above 1.2\,m/s, and 6 of those 13 slow switches are in failing scenes.
We did not change the route follower, so this is a reading of the logs, not a tested cause."""),
# family reach paragraph
(r"""\textbf{Scene families.} With the model unchanged we ran the same analysis on the 150 scenes per controller of the five families of Sec.~\ref{sec:repair}. The prediction stays close: the largest window error is 0.57\,m (baseline) and 0.48\,m (lead), against 0.42\,m on the original scenes.
The sound zonotope proves $G(d_h\le15)$ in 7\,\% of 671 baseline windows and 24\,\% of 792 lead windows (3\,\% and 23\,\% on the original scenes); 37 baseline and 5 lead windows really exceed 15\,m, and the error tube never misses one.
Of the Follow$\to$Reacquire switches, 184 baseline and 94 lead ones can be analysed (the lead loses sight about half as often); 30 baseline and 7 lead ones end within 0.5\,m of a wall.
The tube flags all 37 with six false alarms; the sound zonotope with $e$ flags 157 and 91, so it again separates nothing. The seven lead violations are in zigzag (3), narrow-road (2), U-turn (1) and curved (1) scenes, none in low buildings (per family: \emph{lead\_family\_table.txt} in the repository).""",
 r"""\textbf{Scene families.} The unchanged model on the 150 scenes per controller of the five families of Sec.~\ref{sec:repair} predicts the logged $d_h$ with a largest window error of 0.57\,m (baseline) and 0.48\,m (lead), against 0.42\,m before.
The sound zonotope proves $G(d_h\le15)$ in 7\,\% of 671 baseline windows and 24\,\% of 792 lead windows; 37 and 5 windows really exceed 15\,m, and the error tube never misses one.
Of the switches, 184 baseline and 94 lead ones can be analysed; 30 and 7 end within 0.5\,m of a wall. The tube flags all 37 with six false alarms; the sound zonotope flags 157 and 91.
The lead's seven violations are in zigzag (3), narrow-road (2), U-turn (1) and curved (1) scenes, none in low buildings (per family: \emph{lead\_family\_table.txt} in the repository)."""),
# zigzag diagnosis sentences
(r"""on zigzag walks it still hits a wall in 5 of 30 scenes. In three of those five (and three of the baseline's nine) the drone hits the wall while following and seeing the target. In the one run we traced, the target turns along a wall and the drone, still moving at 1.9\,m/s and 6\,m from its setpoint, reaches 0.2\,m from the wall: the lag of Sec.~\ref{sec:repair} cuts the corner and the planner's 1.5\,m margin does not cover it. We did not test this on the other runs or repair it.""",
 r"""on zigzag walks it still hits a wall in 5 of 30 scenes. In three of those five the drone hits the wall while following and seeing the target. In the one run we traced, the target turns along a wall and the drone, moving at 1.9\,m/s and 6\,m from its setpoint, reaches 0.2\,m from the wall: the lag cuts the corner and the 1.5\,m margin does not cover it. We did not test this on the other runs or repair it."""),
]
for p in ("body.tex","finalreport.tex"): apply(p,E)
print("ok")
