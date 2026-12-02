| evaluation | method | trained on | test | n | success [95% CI] | relative SR | placement xy mean / p95 [cm] | time [s] | EE path [m] | jerk rms | delta_a | gripper switches | recovery [steps] | data | training time |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sac_L2_seed0_20261012_1406_wp_1500000_deterministic_cr0_seed1000_20261126_1230 | SAC | L2 | L2 | 100 | 0.96 [0.90-0.98] | - | 2.22 / 3.78 | 3.5 | 1.18 | 525.2 | 0.316 | 4.6 | - | 1.50M steps | 9.3 h |
| dp_L2_seed0_20261104_2122_epoch500_seed1000_20261126_1223 | DP | L2 | L2 | 100 | 0.90 [0.83-0.94] | - | 1.43 / 2.66 | 8.0 | 1.34 | 255.3 | 0.147 | 1.8 | - | 250 demos / 27555 steps, 10.9 min | ~1.0 h |

Motion and placement metrics from successful episodes (medians); `-` = no data (evaluation predates the metric, or zero successes). `~` = training time estimated from file timestamps.

CSV: evaluation/reports/report_L2.csv
