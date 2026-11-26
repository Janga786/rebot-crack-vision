D405 depth noise on flat regions, from saved real frames (label: **saved real frames**).

**Temporal: per-pixel std over a still 30-frame recording**

| distance m | n | sigma median mm | sigma rms mm | sigma p90 mm |
|---|---|---|---|---|
| 0.07-0.10 (mean 0.096) | 6191 | 0.083 | 0.088 | 0.116 |
| 0.10-0.15 (mean 0.111) | 10728 | 0.102 | 0.126 | 0.160 |
| 0.25-0.30 (mean 0.299) | 1704 | 1.479 | 1.740 | 2.463 |
| 0.30-0.35 (mean 0.327) | 71246 | 0.666 | 1.425 | 2.362 |
| 0.35-0.40 (mean 0.372) | 70989 | 0.713 | 1.431 | 1.627 |
| 0.40-0.50 (mean 0.420) | 31200 | 0.818 | 1.669 | 2.063 |
| 0.50-0.70 (mean 0.545) | 16110 | 5.892 | 6.376 | 8.669 |
| 0.70-1.00 (mean 0.802) | 742 | 5.807 | 6.008 | 7.851 |

**Spatial: plane residual on 16 px tiles of one frame (upper bound)**

| distance m | n | sigma median mm | sigma rms mm | sigma p90 mm |
|---|---|---|---|---|
| 0.20-0.25 (mean 0.237) | 833 | 0.178 | 0.388 | 0.694 |
| 0.25-0.30 (mean 0.271) | 1140 | 0.519 | 0.641 | 1.012 |
| 0.30-0.35 (mean 0.323) | 254 | 0.443 | 0.611 | 0.953 |
| 0.35-0.40 (mean 0.365) | 72 | 0.382 | 0.438 | 0.559 |

Fit sigma_z = k z^2: temporal k = 5.4643 mm/m^2, spatial k = 4.5877 mm/m^2.

Disparity quantisation (preflight_20261030T184653Z): {"step_mm_at": {"0.15 m": 0.0881, "0.20 m": 0.1566, "0.25 m": 0.2446, "0.30 m": 0.3523, "0.35 m": 0.4795}, "fb_px_m_assuming_32_subpixel_levels": 7.984, "bins_used": 15, "depth_unit_mm": 0.1, "note": "below about 0.17 m the 0.1 mm depth unit is coarser than one disparity level"}

Equivalent disparity noise: 0.0436 px.

Correlation of the frame-to-frame residual against pixel shift: {"along_columns_px": {"1": 0.986, "2": 0.961, "4": 0.87, "6": 0.738, "8": 0.594, "12": 0.342, "16": 0.179}, "along_rows_px": {"1": 0.975, "2": 0.924, "4": 0.752, "6": 0.538, "8": 0.349, "12": 0.123, "16": 0.041}, "frame_to_frame": -0.082}
