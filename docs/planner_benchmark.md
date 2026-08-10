# OMPL Planner Benchmark

23 planners x 2 trials each, random joint-space goals within the full range of motion of the gantry, `allowed_planning_time=5.0s`.

Means are over successful trials only; `--` means no trial succeeded.

| Planner | Success Rate | Mean Planning Time (s) | Mean Path Length | Notes |
|---|---|---|---|---|
| ProjEST | 100% | 0.0091 | 1.3710 |  |
| RRT | 100% | 0.0105 | 2.5268 |  |
| KPIECE | 100% | 0.0126 | 1.8938 |  |
| TRRT | 100% | 0.0127 | 1.2233 |  |
| BiTRRT | 100% | 0.0149 | 1.0187 |  |
| PDST | 100% | 0.0153 | 0.9180 |  |
| EST | 100% | 0.0157 | 1.3887 |  |
| BiEST | 100% | 0.0163 | 1.8671 |  |
| LBKPIECE | 100% | 0.0179 | 0.9062 |  |
| BKPIECE | 100% | 0.0184 | 2.0688 |  |
| STRIDE | 100% | 0.0188 | 1.2689 |  |
| SBL | 100% | 0.0204 | 1.4385 |  |
| RRTConnect | 100% | 0.0215 | 2.1072 |  |
| FMT | 50% | 0.0279 | 0.7653 | timed out (planner crashed?) |
| PRM | 100% | 0.0804 | 1.9695 |  |
| SPARS | 100% | 3.6201 | 1.7556 |  |
| RRTstar | 100% | 5.0012 | 0.7453 |  |
| SPARStwo | 100% | 5.0032 | 2.0071 |  |
| LBTRRT | 100% | 5.0033 | 2.5471 |  |
| LazyPRMstar | 100% | 5.0037 | 1.8202 |  |
| PRMstar | 100% | 5.0132 | 2.4731 |  |
| BFMT | 0% | -- | -- | error_code 99999 |
| LazyPRM | 0% | -- | -- | error_code 99999 |
