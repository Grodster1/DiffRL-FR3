| evaluation | method | trained on | test | n | success [95% CI] | relative SR | placement xy mean / p95 [cm] | time [s] | EE path [m] | jerk rms | delta_a | gripper switches | recovery [steps] | data | training time |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sac_L1_seed0_20261117_1053_wp_600000_deterministic_cr0_seed1000_20261126_1218 | SAC | L1 | L1 | 50 | 0.98 [0.90-1.00] | - | 2.28 / 3.12 | 3.1 | 1.02 | 453.3 | 0.290 | 2.1 | - | 0.60M steps | 3.7 h |
| dp_L1_seed0_20261028_1129_epoch2000_seed1000_20261126_1214 | DP | L1 | L1 | 50 | 0.96 [0.87-0.99] | - | 1.48 / 2.19 | 7.7 | 1.29 | 246.0 | 0.104 | 2.0 | - | 100 demos / 10448 steps, 4.3 min | ~1.7 h |

Motion and placement metrics from successful episodes (medians); `-` = no data (evaluation predates the metric, or zero successes). `~` = training time estimated from file timestamps.

CSV: evaluation/reports/report_L1.csv
