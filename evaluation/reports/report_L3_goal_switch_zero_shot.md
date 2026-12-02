| evaluation | method | trained on | test | n | success [95% CI] | relative SR | placement xy mean / p95 [cm] | time [s] | EE path [m] | jerk rms | delta_a | gripper switches | recovery [steps] | data | training time |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sac_L2_seed0_20261012_1406_wp_1500000_deterministic_goal_switch_cr0_seed1000_20261126_1246 | SAC | L2 | L3 goal_switch | 100 | 0.61 [0.51-0.70] | - | 1.45 / 2.85 | 5.3 | 1.90 | 638.1 | 0.379 | 4.6 | 62 | 1.50M steps | 9.3 h |
| dp_L2_seed0_20261104_2122_epoch500_goal_switch_seed1000_20261201_1301 | DP | L2 | L3 goal_switch | 100 | 0.95 [0.89-0.98] | - | 1.28 / 2.53 | 11.4 | 1.90 | 261.5 | 0.129 | 1.8 | 94 | 250 demos / 27555 steps, 10.9 min | ~1.0 h |

Motion and placement metrics from successful episodes (medians); `-` = no data (evaluation predates the metric, or zero successes). `~` = training time estimated from file timestamps.

CSV: evaluation/reports/report_L3_goal_switch_zero_shot.csv
