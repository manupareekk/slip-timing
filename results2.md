runs 700, slipped 259, held 441, held with <10% true slip 196
runs where needed grip exceeded gripper max: 33%

all gripper x task:
| detector              | caught   |   ms_after_10pct |   warning_ms |   warning_p10 | early_enough   | alarms_held   |
|:----------------------|:---------|-----------------:|-------------:|--------------:|:---------------|:--------------|
| tactile 1 kHz         | 100%     |                6 |          143 |            81 | 100%           | 41%           |
| camera tactile 30 fps | 100%     |               32 |          103 |            52 | 99%            | 52%           |
| wrist/grip ratio      | 91%      |               13 |          125 |            75 | 91%            | 20%           |
| wrist F/T drop 0.05 N | 100%     |               54 |           76 |            43 | 98%            | 100%          |
| wrist drop 1 N        | 100%     |               69 |           57 |            24 | 96%            | 100%          |

window 10% slip -> lost (ms, median) by gripper x task:
| gripper      |   cabinet_magnet |   drawer_light |   drawer_softclose |   jug_lift |   tight_book |   unplug |   wet_handle |
|:-------------|-----------------:|---------------:|-------------------:|-----------:|-------------:|---------:|-------------:|
| digit_gel    |              130 |            104 |                175 |        148 |          148 |      125 |          173 |
| finray_tpu   |              155 |             72 |                nan |        146 |          145 |      114 |          nan |
| franka_hand  |              136 |            145 |                181 |        158 |          153 |      157 |          162 |
| robotiq_2f85 |              152 |            127 |                212 |        161 |          158 |      161 |          190 |
| so_arm_jaw   |              118 |            144 |                117 |        142 |          143 |      128 |          121 |

held rate by gripper x task:
| gripper      |   cabinet_magnet |   drawer_light |   drawer_softclose |   jug_lift |   tight_book |   unplug |   wet_handle |
|:-------------|-----------------:|---------------:|-------------------:|-----------:|-------------:|---------:|-------------:|
| digit_gel    |               70 |             90 |                 85 |         70 |           70 |       45 |           90 |
| finray_tpu   |               90 |             75 |                100 |         70 |           70 |       60 |          100 |
| franka_hand  |               70 |             90 |                 80 |         70 |           70 |       50 |           90 |
| robotiq_2f85 |               70 |             90 |                 80 |         70 |           70 |       50 |           80 |
| so_arm_jaw   |                0 |             90 |                  0 |          0 |            0 |        0 |            0 |

median warning before loss (ms) by task; alarm rate on held (<10% slip) in brackets:
|                  | tactile 1 kHz   | camera tactile 30 fps   | wrist/grip ratio   | wrist F/T drop 0.05 N   | wrist drop 1 N   | n slip/held   |   10%->lost |
|:-----------------|:----------------|:------------------------|:-------------------|:------------------------|:-----------------|:--------------|------------:|
| cabinet_magnet   | 135 (38%)       | 101 (50%)               | 110 (16%)          | 54 (100%)               | 42 (100%)        | 40/32         |         129 |
| drawer_light     | 85 (16%)        | 58 (35%)                | 80 (46%)           | 39 (100%)               | 21 (100%)        | 13/37         |          94 |
| drawer_softclose | 142 (47%)       | 102 (47%)               | 137 (19%)          | 96 (100%)               | 84 (100%)        | 31/36         |         149 |
| jug_lift         | 162 (73%)       | 118 (73%)               | 114 (8%)           | 77 (100%)               | 65 (100%)        | 44/26         |         148 |
| tight_book       | 132 (0%)        | 108 (18%)               | 116 (0%)           | 77 (100%)               | 64 (100%)        | 44/22         |         149 |
| unplug           | 144 (85%)       | 114 (100%)              | 138 (62%)          | 61 (100%)               | 49 (100%)        | 59/13         |         127 |
| wet_handle       | 145 (50%)       | 117 (63%)               | 56 (0%)            | 98 (100%)               | 88 (100%)        | 28/30         |         150 |

median warning before loss (ms) by gripper; alarm rate on held (<10% slip) in brackets:
|              | tactile 1 kHz   | camera tactile 30 fps   | wrist/grip ratio   | wrist F/T drop 0.05 N   | wrist drop 1 N   | n slip/held   |   10%->lost |
|:-------------|:----------------|:------------------------|:-------------------|:------------------------|:-----------------|:--------------|------------:|
| digit_gel    | 161 (77%)       | 143 (77%)               | 115 (7%)           | 80 (100%)               | 62 (100%)        | 36/43         |         166 |
| finray_tpu   | 137 (60%)       | 92 (83%)                | 89 (38%)           | 39 (100%)               | 24 (100%)        | 27/42         |         107 |
| franka_hand  | 163 (26%)       | 143 (28%)               | 139 (17%)          | 96 (100%)               | 85 (100%)        | 36/47         |         162 |
| robotiq_2f85 | 185 (12%)       | 152 (32%)               | 162 (8%)           | 121 (100%)              | 109 (100%)       | 38/50         |         190 |
| so_arm_jaw   | 132 (29%)       | 99 (29%)                | 125 (57%)          | 85 (100%)               | 63 (100%)        | 122/14        |         134 |

reflex rescue rate by gripper (5 ms latency, own rise time, boost to own max):
| gripper      | oracle   | tac_fast   | tac_fast10   | tac_cam   | wrist_ratio   | wrist   | wrist_est   |   n |
|:-------------|:---------|:-----------|:-------------|:----------|:--------------|:--------|:------------|----:|
| digit_gel    | 100%     | 100%       | 100%         | 97%       | 94%           | 94%     | 69%         |  36 |
| finray_tpu   | 93%      | 93%        | 93%          | 78%       | 93%           | 56%     | 30%         |  27 |
| franka_hand  | 100%     | 100%       | 100%         | 94%       | 92%           | 86%     | 78%         |  36 |
| robotiq_2f85 | 100%     | 100%       | 100%         | 100%      | 89%           | 97%     | 95%         |  38 |
| so_arm_jaw   | 100%     | 100%       | 100%         | 100%      | 100%          | 100%    | 100%        |   2 |

reflex rescue rate by task (5 ms latency, own rise time, boost to own max):
| task             | oracle   | tac_fast   | tac_fast10   | tac_cam   | wrist_ratio   | wrist   | wrist_est   |   n |
|:-----------------|:---------|:-----------|:-------------|:----------|:--------------|:--------|:------------|----:|
| cabinet_magnet   | 100%     | 100%       | 100%         | 100%      | 100%          | 90%     | 65%         |  20 |
| drawer_light     | 100%     | 100%       | 100%         | 77%       | 100%          | 69%     | 54%         |  13 |
| drawer_softclose | 100%     | 100%       | 100%         | 91%       | 100%          | 91%     | 82%         |  11 |
| jug_lift         | 100%     | 100%       | 100%         | 96%       | 100%          | 96%     | 79%         |  24 |
| tight_book       | 100%     | 100%       | 100%         | 96%       | 100%          | 96%     | 88%         |  24 |
| unplug           | 95%      | 95%        | 95%          | 92%       | 92%           | 74%     | 59%         |  39 |
| wet_handle       | 100%     | 100%       | 100%         | 100%      | 0%            | 88%     | 88%         |   8 |

overall rescue: {'oracle': '99%', 'tac_fast': '99%', 'tac_fast10': '99%', 'tac_cam': '94%', 'wrist_ratio': '92%', 'wrist': '86%', 'wrist_est': '71%'}
