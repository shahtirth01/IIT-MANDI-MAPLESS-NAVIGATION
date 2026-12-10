# Paired benchmark on the ten miniature maps

Simulator revision: `5c660142989475f209a23d1b70495c80d24be860`. Each of the ten fixed layouts used paired endpoint and sensor seeds 7, 8 and 9, with all three controllers, guarded recovery, default synthetic sensor settings and a 500-tick limit. Each controller generated its own observations along its trajectory. Up to eight map batches ran concurrently, so controller timing includes host contention. These layouts also informed KL tuning.

| Controller | Goals / runs | Other outcomes | Lowest clearance bound | Runs below 5 cm |
|---|---:|---|---:|---:|
| adaptive | 27/30 | no_feasible_subgoal (1), retreat_blocked (1), tick_limit (1) | 6.71 cm | 0 |
| continuous | 27/30 | retreat_blocked (1), tick_limit (2) | 5.92 cm | 0 |
| pid | 23/30 | retreat_blocked (7) | 5.48 cm | 0 |

## Goals per map

| Map | Adaptive | Continuous NMPC | PID |
|---|---:|---:|---:|
| 1 | 2/3 | 3/3 | 3/3 |
| 2 | 3/3 | 3/3 | 2/3 |
| 3 | 3/3 | 3/3 | 2/3 |
| 4 | 2/3 | 3/3 | 2/3 |
| 5 | 3/3 | 1/3 | 2/3 |
| 6 | 3/3 | 3/3 | 3/3 |
| 7 | 3/3 | 3/3 | 1/3 |
| 8 | 3/3 | 3/3 | 2/3 |
| 9 | 2/3 | 2/3 | 3/3 |
| 10 | 3/3 | 3/3 | 3/3 |

[Per-run outcomes and timing](results.csv) · [Raw tick logs, summaries and environment manifests](raw-runs.zip)
