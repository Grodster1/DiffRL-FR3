| evaluation | method | trained on | test | n | success [95% CI] | relative SR | placement xy mean / p95 [cm] | time [s] | EE path [m] | jerk rms | delta_a | gripper switches | recovery [steps] | data | training time |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sac_L2_seed0_20261012_1406_wp_1500000_deterministic_displace_cr0_seed1000_20261126_1242 | SAC | L2 | L3 displace | 100 | 0.95 [0.89-0.98] | - | 2.36 / 3.80 | 3.7 | 1.21 | 519.3 | 0.312 | 5.0 | 61 | 1.50M steps | 9.3 h |
| dp_L2_seed0_20261104_2122_epoch500_displace_seed1000_20261126_1233 | DP | L2 | L3 displace | 100 | 0.15 [0.09-0.23] | - | 1.81 / 3.07 | 9.3 | 1.49 | 241.0 | 0.184 | 2.6 | 109 | 250 demos / 27555 steps, 10.9 min | ~1.0 h |

Motion and placement metrics from successful episodes (medians); `-` = no data (evaluation predates the metric, or zero successes). `~` = training time estimated from file timestamps.

CSV: evaluation/reports/report_L3_displace_zero_shot.csv
