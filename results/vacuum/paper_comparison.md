# Vacuum: our results against the paper

Written by `analysis/compare_paper.py`. Paper: Vin et al., arXiv 2307.03325v1, Section 3.1.
Paper means are measured from the dots of Fig. 5; ours score the first 300 s against 1/3.

| toys | paper mean robustness | our mean robustness | ours - paper | our standard error | our failures |
|---|---|---|---|---|---|
| 0 | 0.121 | 0.112 | -0.009 | 0.027 | 3/25 |
| 1 | 0.126 | 0.095 | -0.031 | 0.031 | 3/25 |
| 2 | 0.069 | 0.079 | +0.010 | 0.033 | 6/25 |
| 4 | 0.060 | 0.050 | -0.010 | 0.028 | 7/25 |
| 8 | 0.032 | 0.053 | +0.021 | 0.027 | 5/25 |
| 16 | 0.006 | 0.028 | +0.022 | 0.024 | 11/25 |

- Drop in mean robustness from 0 to 16 toys: paper 0.115, ours 0.084.
- Failure rate at 16 toys: paper 44%, ours 44%. The paper states no other failure rate.

## Does the way of scoring explain the gap?

| scoring | our means (0, 1, 2, 4, 8, 16 toys) | our failures | largest gap to paper |
|---|---|---|---|
| first 300 s, threshold 1/3 | 0.112, 0.095, 0.079, 0.050, 0.053, 0.028 | 3, 3, 6, 7, 5, 11 | 0.031 |
| first 300 s, threshold 0.33 | 0.115, 0.098, 0.082, 0.053, 0.056, 0.031 | 3, 3, 6, 6, 5, 10 | 0.028 |
| whole trace, threshold 1/3 | 0.121, 0.101, 0.086, 0.055, 0.057, 0.036 | 3, 3, 6, 7, 5, 10 | 0.030 |
| whole trace, threshold 0.33 | 0.124, 0.104, 0.089, 0.058, 0.060, 0.039 | 3, 3, 6, 6, 5, 9 | 0.033 |

## Our clutter effect, 0 against 16 toys, paired by seed

Chosen after the sweep was seen, so read it as exploratory. Only the two end levels are compared.

- Mean drop in robustness 0.084, 95% interval 0.010 to 0.159 (the interval assumes a normal spread).
- p-values for that drop: paired t-test 0.029, sign-flip permutation 0.029, Wilcoxon signed-rank 0.008.
- Seeds that failed only at 0 toys: 2; only at 16 toys: 10 (exact McNemar p = 0.039).
