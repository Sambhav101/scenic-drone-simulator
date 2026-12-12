def apply(p, edits):
    s=open(p).read()
    for a,b in edits:
        assert s.count(a)==1,(p,a[:70],s.count(a)); s=s.replace(a,b)
    open(p,"w").write(s)
E=[
(r"width=0.82\linewidth]{lead_follow}",r"width=0.7\linewidth]{lead_follow}"),
(r"""Before the lead we tried seven edits aimed at the switch itself, each a planner setting that is off by default (slew limit on the setpoint, braking rule, setpoint filter, slew only after a switch, guard-aware slew, predicted search goal, cap on the setpoint distance).
Only a limit on the speed \emph{before} the switch removed the wall hits. A 2\,m/s slew limit removes all six on the 40 design scenes and halves the city failures (14 to 7), but the road scenes, which the baseline always passes, then fail 7 of 10, so the total stays 14 (13 on unseen scenes). A speed limit trades one failure for another; the lead removes the cause.""",
 r"""Before the lead we tried seven edits aimed at the switch itself, each a planner setting that is off by default (slew limit, braking rule, setpoint filter, slew only after a switch, guard-aware slew, predicted search goal, cap on the setpoint distance).
Only a limit on the speed \emph{before} the switch removed the wall hits: a 2\,m/s slew limit removes all six on the design scenes and halves the city failures (14 to 7), but the road scenes, which the baseline always passes, then fail 7 of 10, so the total stays 14 (13 unseen). A speed limit trades one failure for another; the lead removes the cause."""),
(r"""A 4.0\,s lead scores 1 failing scene on the design scenes but holds only
5.3\,m, closer than the nominal 6\,m, so we do not count it as a better controller: part of its gain is following closer.""",
 r"""A 4.0\,s lead scores 1 failing scene but holds only 5.3\,m, closer than the nominal 6\,m, so we do not count it as the controller."""),
(r"""The scenes were selected so that sight is lost at least once, so the baseline rate is for hard scenes. Forty scenes per set means a difference of a few scenes is within sampling noise, and the lead was chosen on
the design set.""",
 r"""Most scenes were selected so that sight is lost at least once (the unselected set is the exception). A difference of a few scenes out of 30 or 40 is within sampling noise, and the lead was chosen on the design set."""),
]
for p in ("body.tex","finalreport.tex"): apply(p,E)
