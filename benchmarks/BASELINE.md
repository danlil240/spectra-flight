## Benchmark Summary (`unknown`, v0.3.0)

- Created: `2026-12-21T18:18:50Z`
- Suites: `synthetic, sitl, real`

| Metric | Value |
| --- | ---: |
| `roll_error_strict_pct` | 0.07 % |
| `pitch_error_strict_pct` | 0.73 % |
| `yaw_error_strict_pct` | 1.10 % |
| `roll_error_conditional_pct` | 0.50 % |
| `pitch_error_conditional_pct` | 0.94 % |
| `yaw_error_conditional_pct` | 1.12 % |
| `thrust_bias_pct` | -0.01 % |
| `motor_lag_error_ms` | -0.01 ms |
| `damping_bias_pct` | -0.69 % |
| `ci_coverage_pct` | 85.71 % |

### Case Details

#### `synthetic:standard_excited`

| Metric | Value |
| --- | ---: |
| `roll_error_strict_pct` | 0.068 |
| `pitch_error_strict_pct` | 0.728 |
| `yaw_error_strict_pct` | 1.104 |
| `thrust_bias_strict_pct` | -0.011 |
| `roll_error_conditional_pct` | 0.499 |
| `pitch_error_conditional_pct` | 0.941 |
| `yaw_error_conditional_pct` | 1.118 |
| `thrust_bias_conditional_pct` | -0.011 |
| `roll_h1s_strict_pct` | 0.068 |
| `roll_h2s_strict_pct` | 0.069 |
| `roll_h5s_strict_pct` | 0.062 |
| `roll_h10s_strict_pct` | 0.060 |
| `pitch_h1s_strict_pct` | 0.729 |
| `pitch_h2s_strict_pct` | 0.727 |
| `pitch_h5s_strict_pct` | 0.705 |
| `pitch_h10s_strict_pct` | 0.913 |
| `yaw_h1s_strict_pct` | 1.104 |
| `yaw_h2s_strict_pct` | 1.035 |
| `yaw_h5s_strict_pct` | 0.990 |
| `yaw_h10s_strict_pct` | 0.935 |
| `thrust_param_bias_pct` | -0.075 |
| `motor_lag_error_ms` | -0.009 |
| `damping_bias_pct` | -1.986 |
| `r2_z` | 0.999 |
| `r2_x` | 0.985 |
| `r2_y` | 0.982 |
| `r2_yaw` | 0.938 |

#### `synthetic:short_60s`

| Metric | Value |
| --- | ---: |
| `damping_bias_pct` | -0.685 |
| `motor_lag_error_ms` | -0.098 |
| `ci_coverage_pct` | 85.714 |
| `n_seeds` | 8.000 |

#### `synthetic:multiflight_quiet_excited`

| Metric | Value |
| --- | ---: |
| `motor_lag_error_ms` | -0.016 |
| `motor_lag_shift_ms` | -0.006 |
| `r2_x` | 0.985 |
| `r2_y` | 0.982 |

#### `synthetic:multiflight_diff_delay`

| Metric | Value |
| --- | ---: |
| `shared_tau_m_error_ms` | -0.348 |
| `recovered_tau_d_spread_ms` | 19.949 |
| `target_tau_d_spread_ms` | 20.000 |

#### `sitl:sih_stock`
Notes: train=flight.ulg, test=flight.ulg

| Metric | Value |
| --- | ---: |
| `roll_error_strict_pct` | 14.610 |
| `pitch_error_strict_pct` | 8.282 |
| `yaw_error_strict_pct` | 5.198 |
| `thrust_bias_strict_pct` | 1.853 |
| `roll_error_conditional_pct` | 14.623 |
| `pitch_error_conditional_pct` | 8.283 |
| `yaw_error_conditional_pct` | 5.197 |
| `thrust_bias_conditional_pct` | 1.818 |
| `lag_total_ms` | 50.145 |

#### `sitl:gazebo_x500`
Notes: train=flight.ulg, test=flight.ulg, vehicle=gz-x500.yaml

| Metric | Value |
| --- | ---: |
| `roll_error_strict_pct` | 20.460 |
| `pitch_error_strict_pct` | 18.518 |
| `yaw_error_strict_pct` | 3.237 |
| `thrust_bias_strict_pct` | 0.012 |
| `roll_error_conditional_pct` | 19.797 |
| `pitch_error_conditional_pct` | 17.393 |
| `yaw_error_conditional_pct` | 2.803 |
| `thrust_bias_conditional_pct` | 0.012 |
| `lag_total_ms` | 24.494 |

#### `sitl:fw_standardplane`
Notes: log=standardplane_model.ulg, holdout_every=2

| Metric | Value |
| --- | ---: |
| `roll_error_strict_pct` | n/a |
| `pitch_error_strict_pct` | 335.503 |
| `yaw_error_strict_pct` | n/a |
| `roll_error_conditional_pct` | n/a |
| `pitch_error_conditional_pct` | 335.503 |
| `yaw_error_conditional_pct` | n/a |

#### `sitl:fw_sih`
Notes: train=sih-fw-train.ulg, test=sih-fw-test.ulg

| Metric | Value |
| --- | ---: |
| `roll_error_strict_pct` | 16.228 |
| `pitch_error_strict_pct` | 93.950 |
| `yaw_error_strict_pct` | n/a |
| `roll_error_conditional_pct` | 11.168 |
| `pitch_error_conditional_pct` | 59.893 |
| `yaw_error_conditional_pct` | n/a |

#### `sitl:vtol_sih`
Notes: train=sih-vtol-train.ulg, test=sih-vtol-test.ulg

| Metric | Value |
| --- | ---: |
| `roll_error_strict_pct` | 64.677 |
| `pitch_error_strict_pct` | 166.465 |
| `yaw_error_strict_pct` | n/a |
| `thrust_bias_strict_pct` | -29.623 |
| `roll_error_conditional_pct` | 15.111 |
| `pitch_error_conditional_pct` | 50.632 |
| `yaw_error_conditional_pct` | n/a |
| `thrust_bias_conditional_pct` | -29.623 |

#### `real:eschmann_all4`
Notes: logs=4

| Metric | Value |
| --- | ---: |
| `lag_total_ms` | 42.701 |
| `tau_m_ms` | 19.620 |

#### `real:eschmann_holdout_65`
Notes: test=log_65_2024-1-8-16-40-52.ulg

| Metric | Value |
| --- | ---: |
| `roll_error_strict_pct` | 70.459 |
| `pitch_error_strict_pct` | 53.410 |
| `yaw_error_strict_pct` | 92.933 |
| `thrust_bias_strict_pct` | 1.430 |
| `roll_error_conditional_pct` | 55.778 |
| `pitch_error_conditional_pct` | 45.004 |
| `yaw_error_conditional_pct` | 90.480 |
| `thrust_bias_conditional_pct` | 1.430 |

#### `real:public_0e913883`
Notes: log=0e913883-de30-43f4-8539-aa82b6da9375.ulg, holdout_every=4

| Metric | Value |
| --- | ---: |
| `roll_error_strict_pct` | n/a |
| `pitch_error_strict_pct` | 162.446 |
| `yaw_error_strict_pct` | n/a |
| `thrust_bias_strict_pct` | 0.647 |
| `roll_error_conditional_pct` | n/a |
| `pitch_error_conditional_pct` | 162.446 |
| `yaw_error_conditional_pct` | n/a |
| `thrust_bias_conditional_pct` | 0.647 |
| `lag_total_ms` | n/a |

#### `real:public_fe53b4ce`
Notes: log=fe53b4ce-501f-4772-9b26-0740dc411402.ulg, holdout_every=4

| Metric | Value |
| --- | ---: |
| `roll_error_strict_pct` | n/a |
| `pitch_error_strict_pct` | 42.321 |
| `yaw_error_strict_pct` | n/a |
| `thrust_bias_strict_pct` | 1.829 |
| `roll_error_conditional_pct` | n/a |
| `pitch_error_conditional_pct` | 42.321 |
| `yaw_error_conditional_pct` | n/a |
| `thrust_bias_conditional_pct` | 1.829 |
| `lag_total_ms` | 63.090 |

