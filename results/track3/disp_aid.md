# Bounded network-displacement aid on handheld (tested, not kept)

GPT's suggestion: a small capped pull toward the network's displacement, handheld only (`--disp-aid`, off by default). Better on TUM-VI rooms 1-4 (in network training), worse on the unseen rooms 5-6 at every seed (checkpoints 0.879 -> 0.938 m), so not kept. Tables from `disp_aid.json`.


### Development sweep (11 development recordings, seed 42; mean metres)

| inputs | setting | ATE | checkpoints | blind 5 s | dropouts | drift 1 s | Machine Hall ATE / blind | Vicon ATE / blind | TUM-VI ATE / blind | rows ok |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| dev, seed 42 | entry | 1.312 | 1.188 | 1.375 | 1.171 | 0.310 | 2.42 / 2.30 | 1.26 / 1.40 | 0.53 / 0.65 | 11/11 |
| dev, seed 42 | standing still | 2.295 | 2.139 | 2.323 | 2.095 | 0.740 | 4.19 / 4.68 | 2.01 / 2.21 | 1.16 / 0.66 | 11/11 |
| dev, seed 42 | aid 0.03 | 1.299 | 1.172 | 1.374 | 1.155 | 0.299 | 2.42 / 2.30 | 1.26 / 1.40 | 0.49 / 0.65 | 11/11 |
| dev, seed 42 | aid 0.08 | 1.287 | 1.157 | 1.371 | 1.140 | 0.290 | 2.42 / 2.30 | 1.26 / 1.40 | 0.46 / 0.64 | 11/11 |
| dev, seed 42 | aid 0.18 | 1.281 | 1.151 | 1.369 | 1.131 | 0.284 | 2.42 / 2.30 | 1.26 / 1.40 | 0.44 / 0.64 | 11/11 |
| dev, seed 42 | aid 0.4 | 1.282 | 1.152 | 1.369 | 1.131 | 0.283 | 2.42 / 2.30 | 1.26 / 1.40 | 0.45 / 0.64 | 11/11 |
| dev, seed 42 | aid 0.08 max 0.1 | 1.287 | 1.157 | 1.371 | 1.140 | 0.290 | 2.42 / 2.30 | 1.26 / 1.40 | 0.46 / 0.64 | 11/11 |

### Check of the frozen variant (mean metres)

| inputs | setting | ATE | checkpoints | blind 5 s | dropouts | drift 1 s | Machine Hall ATE / blind | Vicon ATE / blind | TUM-VI ATE / blind | rows ok |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| held-out 6, seed 42 | entry | 2.004 | 1.861 | 1.499 | 1.906 | 0.606 | 3.23 / 1.94 | 1.85 / 1.91 | 0.92 / 0.64 | 6/6 |
| held-out 6, seed 42 | standing still | 3.209 | 3.015 | 2.202 | 3.020 | 0.838 | 6.84 / 4.12 | 1.82 / 1.98 | 0.97 / 0.51 | 6/6 |
| held-out 6, seed 42 | aid 0.08 | 2.037 | 1.883 | 1.503 | 1.937 | 0.612 | 3.23 / 1.94 | 1.85 / 1.91 | 1.02 / 0.65 | 6/6 |
| all 17, seed 42 | entry | 1.556 | 1.426 | 1.419 | 1.430 | 0.414 | 2.75 / 2.16 | 1.46 / 1.57 | 0.66 / 0.65 | 17/17 |
| all 17, seed 42 | standing still | 2.618 | 2.448 | 2.281 | 2.421 | 0.775 | 5.25 / 4.46 | 1.95 / 2.14 | 1.09 / 0.61 | 17/17 |
| all 17, seed 42 | aid 0.08 | 1.552 | 1.413 | 1.418 | 1.421 | 0.404 | 2.75 / 2.16 | 1.46 / 1.57 | 0.65 / 0.65 | 17/17 |
| all 17, seed 1 | entry | 1.588 | 1.460 | 1.603 | 1.462 | 0.419 | 2.82 / 2.65 | 1.49 / 1.72 | 0.66 / 0.61 | 17/17 |
| all 17, seed 1 | standing still | 2.617 | 2.448 | 2.277 | 2.439 | 0.774 | 5.25 / 4.44 | 1.95 / 2.14 | 1.09 / 0.61 | 17/17 |
| all 17, seed 1 | aid 0.08 | 1.586 | 1.447 | 1.605 | 1.455 | 0.411 | 2.82 / 2.65 | 1.49 / 1.72 | 0.66 / 0.61 | 17/17 |
| all 17, seed 7 | entry | 1.572 | 1.442 | 1.694 | 1.441 | 0.411 | 2.78 / 2.83 | 1.48 / 1.80 | 0.65 / 0.64 | 17/17 |
| all 17, seed 7 | standing still | 2.617 | 2.448 | 2.278 | 2.441 | 0.775 | 5.25 / 4.45 | 1.95 / 2.13 | 1.09 / 0.61 | 17/17 |
| all 17, seed 7 | aid 0.08 | 1.567 | 1.430 | 1.693 | 1.431 | 0.400 | 2.78 / 2.83 | 1.48 / 1.80 | 0.64 / 0.63 | 17/17 |
| all 17, seed 2026 | entry | 1.547 | 1.422 | 1.487 | 1.424 | 0.406 | 2.71 / 2.39 | 1.47 / 1.58 | 0.65 / 0.64 | 17/17 |
| all 17, seed 2026 | standing still | 2.616 | 2.448 | 2.279 | 2.452 | 0.775 | 5.25 / 4.45 | 1.95 / 2.13 | 1.09 / 0.61 | 17/17 |
| all 17, seed 2026 | aid 0.08 | 1.545 | 1.410 | 1.486 | 1.416 | 0.397 | 2.71 / 2.39 | 1.47 / 1.58 | 0.65 / 0.63 | 17/17 |

Not better than standing still (ATE, checkpoints, dropouts, drift): s42_accel_first euroc:V1_03_difficult ate_rmse_m 1.80 vs 1.58; s42_accel_first euroc:V1_03_difficult checkpoints_m 1.72 vs 1.50; s42_accel_first euroc:V1_03_difficult dropout_m 1.66 vs 1.35; s42_accel_first tumvi:room5 ate_rmse_m 1.03 vs 0.93; s42_accel_first tumvi:room5 dropout_m 0.93 vs 0.91; s42_accel_first tumvi:room6 ate_rmse_m 1.02 vs 1.00; s42_accel_first tumvi:room6 checkpoints_m 1.17 vs 1.08; s1_accel_first euroc:V1_03_difficult ate_rmse_m 1.69 vs 1.58; s1_accel_first euroc:V1_03_difficult checkpoints_m 1.65 vs 1.50; s1_accel_first euroc:V1_03_difficult dropout_m 1.59 vs 1.41; s1_accel_first tumvi:room5 ate_rmse_m 1.03 vs 0.93; s1_accel_first tumvi:room5 dropout_m 0.91 vs 0.90; s1_accel_first tumvi:room6 ate_rmse_m 1.01 vs 1.00; s1_accel_first tumvi:room6 checkpoints_m 1.17 vs 1.08; s7_accel_first euroc:V1_03_difficult ate_rmse_m 1.87 vs 1.58; s7_accel_first euroc:V1_03_difficult checkpoints_m 1.84 vs 1.50; s7_accel_first euroc:V1_03_difficult dropout_m 1.77 vs 1.42; s7_accel_first tumvi:room5 ate_rmse_m 1.02 vs 0.93; s7_accel_first tumvi:room5 dropout_m 0.92 vs 0.90; s7_accel_first tumvi:room6 ate_rmse_m 1.01 vs 1.00; s7_accel_first tumvi:room6 checkpoints_m 1.15 vs 1.08; s2026_accel_first euroc:V1_03_difficult ate_rmse_m 1.69 vs 1.58; s2026_accel_first euroc:V1_03_difficult checkpoints_m 1.68 vs 1.50; s2026_accel_first euroc:V1_03_difficult dropout_m 1.54 vs 1.34; s2026_accel_first euroc:V2_03_difficult ate_rmse_m 2.07 vs 2.06; s2026_accel_first euroc:V2_03_difficult checkpoints_m 1.85 vs 1.84; s2026_accel_first tumvi:room5 ate_rmse_m 1.02 vs 0.93; s2026_accel_first tumvi:room5 dropout_m 0.93 vs 0.91; s2026_accel_first tumvi:room6 ate_rmse_m 1.01 vs 1.00; s2026_accel_first tumvi:room6 checkpoints_m 1.16 vs 1.08
