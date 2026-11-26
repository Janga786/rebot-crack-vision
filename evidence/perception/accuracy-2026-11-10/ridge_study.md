# Ridge filter, gap bridging and clDice

`tools/ridge_study.py`; ridge parameters {'sigmas_px': [1.0, 1.5, 2.0, 3.0, 4.0], 'gradient_k': 1.5, 'blob_beta': 0.5, 'min_response': 4.0, 'max_gap_px': 25.0, 'max_gap_mm': 6.0, 'path_percentile': 10.0, 'path_min_response': 1.0, 'max_turn_deg': 60.0, 'max_detour': 1.6, 'tangent_px': 10, 'guard_px': 3, 'prob_weight': 0.5, 'max_extend_px': 40.0, 'max_extend_mm': 10.0, 'extend_min_prob': 0.05, 'extend_min_px': 3, 'extend_fan_deg': 40.0}; refine scales [1.0, 2.0].

## Synthetic (140 frames of `data/synthetic_d405/crack_01`)

| Accepted mask | main recall | branch recall | clDice | pieces on the crack (mean) | frames with the crack in one piece |
|---|---|---|---|---|---|
| default | 0.829 | 0.8329 | 0.9503 | 0.986 | 138 / 140 |
| default+bridge | 0.829 | 0.8329 | 0.9503 | 0.986 | 138 / 140 |
| default+bridge+extend | 0.8308 | 0.8547 | 0.952 | 0.986 | 138 / 140 |
| refined | 0.9495 | 0.9552 | 0.9645 | 0.986 | 138 / 140 |
| refined+bridge | 0.9495 | 0.9552 | 0.9645 | 0.986 | 138 / 140 |
| refined+bridge+extend | 0.9507 | 0.958 | 0.9643 | 0.986 | 138 / 140 |

| Variant | bridges / extensions | refused, or why extensions stopped | pixels added on the crack | pixels added off the crack (what they show) |
|---|---|---|---|---|
| default+bridge | 0 | {'too_long': 1} | 0 | 0 |
| default+bridge+extend | 51 | {'stopped:network_says_no': 33, 'stopped:ridge_ends': 18} | 694 | {'table': 89, 'tape_seam': 56, 'cable': 90, 'plain_surface': 76, 'plate_shadow': 45} |
| refined+bridge | 0 | {'too_long': 1} | 0 | 0 |
| refined+bridge+extend | 24 | {'stopped:network_says_no': 19, 'stopped:ridge_ends': 5} | 226 | {'table': 96, 'tape_seam': 56, 'cable': 90, 'plain_surface': 6, 'plate_shadow': 4} |

| Detector (pixels, 1 px tolerance) | precision | recall |
|---|---|---|
| ridge>=min | 0.1605 | 0.681 |
| ridge>=2min | 0.3167 | 0.6358 |
| ridge>=4min | 0.4911 | 0.5703 |
| gate accepted | 0.8233 | 0.9851 |
| network p>0.5 | 0.7941 | 0.9923 |

| Gate component shows | components | ridge support median (p10-p90) | accepted by the gate |
|---|---|---|---|
| cable | 3 | 0.982 (0.903-0.982) | 2 |
| crack | 140 | 0.984 (0.957-1.0) | 138 |
| plate_shadow | 7 | 0.278 (0.0-0.867) | 4 |
| plate_side | 2 | 0.441 (0.088-0.794) | 0 |
| table | 19 | 0.0 (0.0-0.99) | 4 |
| text | 8 | 1.0 (0.954-1.0) | 0 |

## Saved real frames

| Frame | accepted | base | bridges (gap px) | refused | pieces before -> after | bridge px | on text rows | within 3 px of rejected | extensions (px, why stopped) | extension px | on text rows | within 3 px of rejected |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| oct30/stop_00 | [1] | default | [] | {} | 1 -> 1 | 0 | 0 | 0 | [(15, 'network_says_no')] | 66 | 0 | 0 |
| oct30/stop_00 | [1] | refined | [] | {} | 1 -> 1 | 0 | 0 | 0 | [(10, 'ridge_ends')] | 34 | 0 | 0 |
| oct30/stop_01 | [] | default | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| oct30/stop_01 | [] | refined | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| oct30/stop_02 | [1] | default | [] | {} | 1 -> 1 | 0 | 0 | 0 | [(11, 'network_says_no')] | 47 | 0 | 0 |
| oct30/stop_02 | [1] | refined | [] | {} | 1 -> 1 | 0 | 0 | 0 | [(17, 'ridge_ends')] | 69 | 0 | 0 |
| oct30/stop_03 | [2] | default | [] | {} | 1 -> 1 | 0 | 0 | 0 | [(17, 'length')] | 62 | 0 | 0 |
| oct30/stop_03 | [2] | refined | [] | {} | 1 -> 1 | 0 | 0 | 0 | [(4, 'ridge_ends')] | 18 | 0 | 0 |
| recordings/cam01_20261022T174624Z | [] | default | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/cam01_20261022T174624Z | [] | refined | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/cam01_20261029T012940Z | [2] | default | [] | {} | 1 -> 1 | 0 | 0 | 0 | [(13, 'length')] | 44 | 0 | 0 |
| recordings/cam01_20261029T012940Z | [2] | refined | [] | {} | 1 -> 1 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261029T012703Z | [2] | default | [] | {} | 1 -> 1 | 0 | 0 | 0 | [(13, 'length'), (3, 'image_border')] | 57 | 0 | 0 |
| recordings/preflight_20261029T012703Z | [2] | refined | [] | {} | 1 -> 1 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261029T013546Z | [] | default | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261029T013546Z | [] | refined | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261029T042442Z | [] | default | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261029T042442Z | [] | refined | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261029T043443Z | [] | default | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261029T043443Z | [] | refined | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261029T205938Z | [] | default | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261029T205938Z | [] | refined | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261029T210200Z | [] | default | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261029T210200Z | [] | refined | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261030T184653Z | [] | default | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/preflight_20261030T184653Z | [] | refined | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/video_test_hd | [] | default | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/video_test_hd | [] | refined | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/video_test_hd2 | [] | default | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
| recordings/video_test_hd2 | [] | refined | [] | {} | 0 -> 0 | 0 | 0 | 0 | [] | 0 | 0 | 0 |
