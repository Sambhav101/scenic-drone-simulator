"""Pure logic of analysis/adversary.py (no Webots)."""

import numpy as np

from analysis import adversary as adv


def test_round_zero_samples_the_whole_space_with_distinct_seeds():
    rng = np.random.default_rng(0)
    thetas = adv.sample(adv.Distribution(), 400, rng, 100)
    assert [t.seed for t in thetas] == list(range(100, 500))
    assert all(adv.SPEED_RANGE[0] <= t.speed <= adv.SPEED_RANGE[1] for t in thetas)
    assert {t.style for t in thetas} == set(adv.STYLES) and {t.buildings for t in thetas} == set(adv.BUILDINGS)


def test_refit_moves_towards_the_elites_and_keeps_every_option_possible():
    rng = np.random.default_rng(1)
    thetas = [adv.Theta(1.75, "zigzag", 6, i) for i in range(8)]
    dist = adv.refit(adv.Distribution(), thetas)
    assert dist.speed_mean > 1.3 and not dist.uniform
    assert dist.style_p[adv.STYLES.index("zigzag")] > 0.25 and min(dist.style_p) > 0.0
    assert min(dist.buildings_p) > 0.0 and abs(sum(dist.style_p) - 1) < 1e-9 and abs(sum(dist.buildings_p) - 1) < 1e-9
    for _ in range(10):                                   # repeated refits do not collapse the distribution
        dist = adv.refit(dist, thetas)
    assert dist.speed_std >= 0.05 and min(dist.style_p) > 0.0
    later = adv.sample(dist, 200, rng, 0)
    assert np.mean([t.speed for t in later]) > 1.5 and sum(t.style == "zigzag" for t in later) > 100


def test_elites_are_the_lowest_robustness_scenes():
    thetas = [adv.Theta(1.0, "mixed", 6, i) for i in range(6)]
    picked = adv.elites_of(thetas, [3.0, -1.0, 2.0, -5.0, 0.5, 4.0], 0.33)
    assert [t.seed for t in picked] == [3, 1]


def test_jobs_group_scenes_by_style_with_one_run_each():
    thetas = [adv.Theta(1.5, "zigzag", 5, 10), adv.Theta(1.2, "mixed", 7, 11), adv.Theta(1.7, "zigzag", 9, 12)]
    jobs = adv.jobs_for(thetas, {"lead_s": 3.0}, "results/adversary/x/r0")
    assert set(jobs) == {"zigzag", "mixed"}
    job = jobs["zigzag"]
    assert job["walk"] == {"style": "zigzag"} and job["follow"] == {"lead_s": 3.0}
    assert job["out_dir"] == "results/adversary/x/r0_zigzag"
    assert [(g["base_seed"], g["num_runs"], g["params"]["walkSpeed"], g["params"]["numBuildings"]) for g in job["groups"]] == [
        (10, 1, 1.5, 5), (12, 1, 1.7, 9)]
