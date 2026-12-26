# Benchmark

| measure | value |
| --- | --- |
| poses tested | 2000 |
| solved inside joint limits | 2000 (100.0%) |
| closed-form solutions per pose | 8.0 |
| position error, median | 1.00e-14 m |
| position error, max | 1.00e-14 m |
| orientation error, max | 1.00e-09 deg |
| joint vector recovered exactly | 2000 of 2000 (100.0%) |
| joint error where not exact, p99 | 1.00e-09 deg |
| round-off floor, written as the floor | 1e-14 m, 1e-09 deg |
| numeric IK success from zeros | 56.2% |
| Levenberg-Marquardt success from zeros | 58.2% |
| numeric IK success with 4 restarts | 76.7% |
| numeric iterations, median | 23.0 |
| numeric per solve, against the closed form | over 10x |
| encoder counts per rev, tool error median | 1024: 0.891 mm, 4096: 0.218 mm, 16384: 0.052 mm |
| joint zero offset, tool error median | 0.05 deg: 0.62 mm, 0.10 deg: 1.24 mm, 0.20 deg: 2.48 mm |
| reachable slice | 37.0% of the window |
| of that, blocked by the floor or itself | 9.3% |

## Numeric solver outcomes

| reason | count |
| --- | --- |
| converged | 562 |
| at a joint limit | 405 |
| stalled before tolerance | 33 |

## Start guess

| start | success | iterations (median) |
| --- | --- | --- |
| exact | 100.0% | 0.0 |
| near 0.1 rad | 96.5% | 5.0 |
| near 0.5 rad | 90.8% | 9.0 |
| near 1.0 rad | 72.5% | 13.0 |
| zeros | 56.2% | 22.0 |
| random | 23.2% | 20.0 |
