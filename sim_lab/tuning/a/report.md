# Tuning a

Baseline (current defaults): mean cost 196.5 over 4 runs.

## Best candidates in the search

| label | mean cost | parameters |
|---|---|---|
| g05c3 | 158.4 | `cruise_speed=0.7137,max_angular_speed=1.0935,pair_steering_gain=1.608,pair_pass_range=2.9303,pair_exit_clearance=-0.2842,route_approach_distance=4.1767` |
| g04c4 | 166.4 | `cruise_speed=0.6941,max_angular_speed=1.1844,pair_steering_gain=1.9132,pair_pass_range=2.7869,pair_exit_clearance=-0.1645,route_approach_distance=4.1896` |
| g04c1 | 176.5 | `cruise_speed=0.6488,max_angular_speed=0.8,pair_steering_gain=1.272,pair_pass_range=2.8875,pair_exit_clearance=-0.1508,route_approach_distance=3.7494` |
| g04c2 | 179.0 | `cruise_speed=0.638,max_angular_speed=0.8,pair_steering_gain=0.9533,pair_pass_range=2.7813,pair_exit_clearance=-0.1276,route_approach_distance=4.084` |
| g05c4 | 179.2 | `cruise_speed=0.6259,max_angular_speed=0.9786,pair_steering_gain=1.2592,pair_pass_range=3.1703,pair_exit_clearance=-0.1755,route_approach_distance=3.6212` |

`best_params.yaml` is the best candidate of the search. It is not applied anywhere and
has not been validated yet (run `sim_lab/tune.py validate`).

## Validation (scenarios not used in the search)

| set | runs | passed | mean cost | worst cost |
|---|---|---|---|---|
| defaults | 12 | 8/12 | 246.3 | 346.8 |
| top1_g05c3 | 12 | 9/12 | 198.9 | 308.7 |
| top2_g04c4 | 12 | 11/12 | 177.4 | 313.1 |

## Reading the validation

- Every failure in the validation is the same check: `no_sharp_turns` (a turn of 1.0 rad within 1.0 m,
  e.g. 1.0 rad in 0.99 m near the G03-G04 corner). There were no ball contacts, stalls or unfinished runs.
- The defaults themselves fail that check in 4 of 12 runs, so it sits right at the threshold for them too.
- `top2_g04c4` is the candidate to use (`recommended_params.yaml`): 11/12 clean, about 33 s faster than the
  defaults over the clean runs, maximum gate offset 0.156 m (defaults 0.065 m, limit 0.3 m).
- `best_params.yaml` (g05c3) was the best of the search but 9/12 on the validation, so it is not the
  recommendation. The choice was made on data that the search did not see.
- 12 runs per set is small: 8/12 against 11/12 is not a significant difference by itself; the speed gain is.
