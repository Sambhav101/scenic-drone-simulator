## What
- **Pursuit lead** (`lead_s` in `drone/follow_planner.py`, off by default; baseline re-flights reproduce exactly): the baseline drone sits 9.2 m behind the target, not 6 m. A 3.0 s lead restores 6.1 m and cuts failing scenes from 14 to 3 of 40 (design seeds) and from 13 to 3 of 40 (unseen seeds 6000/7000), wall hits 6 to 0. Lead 4.0 s holds 5.3 m, so it is reported as over-lead, not as the controller.
- **Other repairs tried** (all settings, off by default): slew limit, braking rule, filter, post-switch slew, guard-aware slew, predicted search goal, setpoint distance cap. Speed limits remove the wall hits but lose road scenes (total stays 14 / 13); the others do not remove the hits.
- **`reach/`:** grey-box model (known position-hold law replayed from logs plus fitted plant) and zonotope reachability around Follow to Reacquire switches, extended to the Follow lag and the lead (`reach/lead.py`): the 15 m property is proven in 23% of lead windows vs 3% of baseline windows. Limits in `reach/README.md`.
- **Scene families** (`drone/walk.py` `style`, `tracking_city.scenic` `lowBuildings`, `analysis/family_table.py`): U-turn, zigzag and curved walks, low buildings, narrow roads, each flown with baseline and lead 3.0 (30 scenes per family, 10 per narrow width). Pooled over the 120 walk and low-building scenes: baseline 55% failing, lead 11%. Zigzag is the weak family (5 of 30 wall hits). Narrow roads under 3 m are a stress case where both controllers fail.
- **Six remaining lead failures** (3 design + 3 unseen) diagnosed from logs: 5 of 6 walk at >= 1.5 m/s (exploratory cut); the drone slows to a near stop at route corner points (4), the route's first point flips between two nodes (1), or the target uses a 2.4 m gap the drone cannot enter (1). Not repaired.
- **Unselected walks** (`require_occlusion: false`, 30 scenes): baseline fails 11, lead 3; failures are not rare without the occlusion filter. Reachability run on all five families (`python -m reach.lead families`): the tube never misses a real violation (30 of 184 baseline, 7 of 94 lead switches end within 0.5 m of a wall).
- **Corner advance** (`advance_radius_m` 2 m, `advance_margin_m` 1.0 m, off by default; set before flying, not tuned): failing scenes 3 to 1 on the design set and 3 to 1 on the unseen set, no wall hit. At the full 1.5 m margin it never fired (flights identical to the lead). On fresh families the gain is within noise (zigzag 5 to 4, dense 4 to 3). The gap scene and the route-flip flight still fail.
- **Adversarial search** (`analysis/adversary.py`, cross-entropy over speed, walk style, buildings; 3 x 24 flights): 3, 3, 1 failing, so no gain over uniform sampling. A post-hoc signal (9-10 buildings, p = 0.009) did not replicate on 30 fresh dense scenes (lead 4 of 30, baseline 19 of 30).
- **`switch_analysis`** script and tests, 4-panel Fig. 2.
- **`finalreport/`:** IEEEtran report (5 pages), sources, figures, PDF.

## Not done / caveats
- Not done: polygon buildings, street grid, a repair for narrow gaps and zigzag walls, a route planner that does not flip between points, the learned target predictor.
- The zigzag wall-hit mechanism (PD lag cutting corners) is shown in one traced run only.
- Lead size chosen on the design scenes, then checked on unseen seeds and the new families without retuning; small samples, so a few scenes of difference is sampling noise.
- Reach bound and tube are empirical, fitted on baseline data; proofs hold for the model, not Webots. Reachability runs replay logged setpoints rather than closing the loop with the planner.
- 175 tests pass. The report dropped Fig. 5 and the lead-reachability table to stay at 5 pages (numbers are in the text).

🤖 Generated with [Claude Code](https://claude.com/claude-code)
