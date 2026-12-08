slip runs 82, held runs 62, runs with <10% true slip 32
phase medians ms: first-edge->10% 25, 10%->gross 28, gross->lost 73
| detector                                            | caught   |   ms_after_10pct_slip |   ms_vs_gross_slip |   warning_before_handle_lost_median |   warning_min | alarms_on_held_grasps   | alarms_when_true_slip_stayed_under_10pct   |
|:----------------------------------------------------|:---------|----------------------:|-------------------:|------------------------------------:|--------------:|:------------------------|:-------------------------------------------|
| fingertip tactile 1 kHz (5% load lagging)           | 100%     |                     2 |                -23 |                                  94 |            60 | 68%                     | 38%                                        |
| fingertip tactile 1 kHz (10% load lagging)          | 100%     |                    15 |                -14 |                                  83 |            52 | 52%                     | 6%                                         |
| camera tactile 30 fps (GelSight-style)              | 100%     |                    37 |                  8 |                                  65 |            10 | 68%                     | 38%                                        |
| wrist force / grip force vs assumed mu 0.8          | 76%      |                    15 |                -15 |                                  71 |            42 | 52%                     | 19%                                        |
| wrist F/T drop, 0.05 N noise                        | 100%     |                    51 |                 25 |                                  48 |            26 | 100%                    | 100%                                       |
| wrist force drop, 1 N noise (joint-torque estimate) | 100%     |                    63 |                 36 |                                  34 |            15 | 100%                    | 100%                                       |

by pull speed (median ms of warning before handle lost):
|                                                     |   0.1 |   0.2 |   0.35 |
|:----------------------------------------------------|------:|------:|-------:|
| fingertip tactile 1 kHz (5% load lagging)           |   158 |    96 |     71 |
| fingertip tactile 1 kHz (10% load lagging)          |   146 |    86 |     62 |
| camera tactile 30 fps (GelSight-style)              |   137 |    67 |     34 |
| wrist force / grip force vs assumed mu 0.8          |   146 |    84 |     59 |
| wrist F/T drop, 0.05 N noise                        |    94 |    50 |     28 |
| wrist force drop, 1 N noise (joint-torque estimate) |    69 |    36 |     19 |
| 10% slip -> lost                                    |   163 |   100 |     73 |

wrist ratio by true mu (assumed 0.8): caught / alarms on held
|   mu |   caught |   held alarms |
|-----:|---------:|--------------:|
|  0.5 | 0.444444 |      0.166667 |
|  0.8 | 1        |      0.5      |
|  1.1 | 1        |      0.666667 |

reflex rescue rate over 41 slipping pulls (5 ms controller latency, boost to 70 N):
| det         | grip rise 10 ms   | grip rise 30 ms   | grip rise 100 ms   |
|:------------|:------------------|:------------------|:-------------------|
| oracle      | 100%              | 100%              | 88%                |
| tac_fast    | 100%              | 100%              | 85%                |
| tac_fast10  | 100%              | 100%              | 85%                |
| tac_cam     | 90%               | 83%               | 61%                |
| wrist_ratio | 76%               | 76%               | 56%                |
| wrist       | 93%               | 78%               | 51%                |
| wrist_est   | 68%               | 59%               | 49%                |
