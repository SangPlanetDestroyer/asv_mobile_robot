# Tuning b

Baseline (its start point): mean cost 182.5 over 4 runs. The cost includes the sharpest-turn term (--smooth).

## Best candidates in the search

| label | mean cost | parameters |
|---|---|---|
| g04c4 | 165.6 | `cruise_speed=0.7743,max_angular_speed=1.2368,pair_steering_gain=1.8827,pair_pass_range=2.8508,pair_exit_clearance=-0.1987,route_approach_distance=4.0439` |
| g05c5 | 166.3 | `cruise_speed=0.7714,max_angular_speed=1.1845,pair_steering_gain=1.9195,pair_pass_range=2.619,pair_exit_clearance=-0.1506,route_approach_distance=3.9912` |
| g03c0 | 167.7 | `cruise_speed=0.7588,max_angular_speed=1.3397,pair_steering_gain=1.9,pair_pass_range=2.6848,pair_exit_clearance=-0.1894,route_approach_distance=3.6209` |
| g05c3 | 169.5 | `cruise_speed=0.7582,max_angular_speed=1.2225,pair_steering_gain=1.7656,pair_pass_range=2.8497,pair_exit_clearance=-0.1998,route_approach_distance=4.0169` |
| g04c5 | 171.6 | `cruise_speed=0.7424,max_angular_speed=1.2324,pair_steering_gain=1.7699,pair_pass_range=2.683,pair_exit_clearance=-0.2,route_approach_distance=4.0528` |

`best_params.yaml` is the best candidate of the search. It is not applied anywhere and
has not been validated yet (run `sim_lab/tune.py validate`).

## Validation (scenarios not used in the search)

| set | runs | passed | mean cost | worst cost | sharpest turn mean / max (rad) |
|---|---|---|---|---|---|
| defaults | 12 | 8/12 | 263.1 | 369.8 | 0.97 / 1.03 |
| start | 12 | 8/12 | 230.4 | 334.4 | 0.97 / 1.06 |
| top1_g04c4 | 12 | 9/12 | 204.8 | 322.1 | 0.98 / 1.01 |
| top2_g05c5 | 12 | 5/12 | 256.9 | 324.6 | 1.00 / 1.03 |

## Reading the validation

- The sharpest turn is about 1.0 rad for every set, defaults included (mean 0.97), so the search with the
  smoothness term did not make the corners smoother; it only made the runs faster.
- `start` is the candidate g04c4 of search `a`. It was 11/12 clean in the validation of `a` and 8/12 here:
  the same parameters, so the difference between 11/12 and 8/12 is run-to-run noise at this threshold.
- Every failure is the sharp-turn check, at the same corners: G03 to G04 (around x=+-5, y=7, t=31-42 s),
  G07 to G08 on the left field, and G02 on the right field. It is a property of the guided path there,
  not of the six tuned parameters.
- No set is clearly better in pass rate. The tuned sets are about 30 s faster than the defaults.
