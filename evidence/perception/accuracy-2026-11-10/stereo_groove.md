# Stereo on the groove: image matchers against the simulated chip

Synthetic, specimen `crack_01`, rectified pairs at exposures [1.0, 4.0, 8.0]; crack pixels truly deeper than 1.5 mm. `depth ratio` = measured / true depth under the surface (median over the pixels that got a value); `reads groove` = share of all deep pixels that read at least 1 mm deep.

| View | Frames | Method | Deep px measured | Depth ratio | Within 1 mm (of all) | Reads groove (of all) | p90 measured / true mm | Surface rms mm | Surface false groove | Flat dark line: measured / reads groove |
|---|---|---|---|---|---|---|---|---|---|---|
| d08_along | 1 | chip (simulated) | 0.29 | 0.971 | 0.273 | 0.282 | 8.5 / 9.121 | 0.082 | 0.00044 | 0.998 / 0.0 |
| d08_along | 1 | sgbm x1 | 0.86 | 0.083 | 0.023 | 0.137 | 1.159 / 9.121 | 0.158 | 0.00034 | 1.0 / 0.0 |
| d08_along | 1 | plane x1 | 0.12 | 0.367 | 0.036 | 0.049 | 7.264 / 9.121 | 1.121 | 5e-05 | 0.379 / 0.0221 |
| d08_along | 1 | plane x4 | 0.28 | 0.56 | 0.11 | 0.179 | 7.903 / 9.121 | - | - | 0.499 / 0.0031 |
| d08_along | 1 | plane x8 | 0.30 | 0.756 | 0.133 | 0.223 | 8.375 / 9.121 | - | - | 0.0 / 0.0 |
| d08_along | 1 | plane merged | 0.42 | 0.588 | 0.158 | 0.272 | 8.123 / 9.121 | 1.121 | 5e-05 | 0.64 / 0.0204 |
| d10_along | 1 | chip (simulated) | 0.37 | 0.937 | 0.291 | 0.348 | 8.6 / 9.304 | 0.129 | 0.002 | 1.0 / 0.0 |
| d10_along | 1 | sgbm x1 | 0.99 | 0.123 | 0.021 | 0.122 | 1.074 / 9.304 | 0.367 | 0.00026 | 1.0 / 0.0 |
| d10_along | 1 | plane x1 | 0.20 | 0.262 | 0.045 | 0.078 | 6.262 / 9.304 | 0.438 | 2e-05 | 0.467 / 0.0251 |
| d10_along | 1 | plane x4 | 0.45 | 0.585 | 0.158 | 0.325 | 8.221 / 9.304 | - | - | 0.609 / 0.0029 |
| d10_along | 1 | plane x8 | 0.44 | 0.775 | 0.193 | 0.364 | 8.49 / 9.304 | - | - | 0.0 / 0.0 |
| d10_along | 1 | plane merged | 0.63 | 0.572 | 0.219 | 0.445 | 8.116 / 9.304 | 0.438 | 2e-05 | 0.744 / 0.0173 |
| d10_across | 1 | chip (simulated) | 0.37 | 0.948 | 0.291 | 0.348 | 8.6 / 9.214 | 0.099 | 0.0008 | 0.999 / 0.0 |
| d10_across | 1 | sgbm x1 | 0.98 | 0.234 | 0.093 | 0.446 | 4.608 / 9.214 | 0.364 | 0.00029 | 1.0 / 0.0 |
| d10_across | 1 | plane x1 | 0.20 | 0.25 | 0.028 | 0.068 | 3.454 / 9.214 | 0.147 | 0.0 | 0.82 / 0.0046 |
| d10_across | 1 | plane x4 | 0.48 | 0.454 | 0.097 | 0.388 | 7.225 / 9.214 | - | - | 0.545 / 0.0114 |
| d10_across | 1 | plane x8 | 0.45 | 0.715 | 0.131 | 0.425 | 7.499 / 9.214 | - | - | 0.0 / 0.0 |
| d10_across | 1 | plane merged | 0.71 | 0.467 | 0.148 | 0.54 | 7.209 / 9.214 | 0.147 | 0.0 | 0.938 / 0.0117 |
| d15_along | 1 | chip (simulated) | 0.56 | 0.846 | 0.246 | 0.458 | 8.622 / 9.601 | 0.195 | 0.00321 | 0.998 / 0.0 |
| d15_along | 1 | sgbm x1 | 1.00 | 0.191 | 0.048 | 0.697 | 1.567 / 9.601 | 0.685 | 0.08525 | 1.0 / 0.1024 |
| d15_along | 1 | plane x1 | 0.37 | 0.192 | 0.039 | 0.12 | 3.945 / 9.601 | 0.506 | 0.00037 | 0.6 / 0.0668 |
| d15_along | 1 | plane x4 | 0.60 | 0.453 | 0.127 | 0.383 | 8.555 / 9.601 | - | - | 0.591 / 0.0164 |
| d15_along | 1 | plane x8 | 0.53 | 0.705 | 0.159 | 0.425 | 8.823 / 9.601 | - | - | 0.0 / 0.0 |
| d15_along | 1 | plane merged | 0.82 | 0.401 | 0.169 | 0.48 | 8.251 / 9.601 | 0.506 | 0.00037 | 0.888 / 0.0421 |
| d10_along | 8 | chip (simulated) | 0.37 | 0.937 | 0.291 | 0.348 | 8.6 / 9.304 | 0.129 | 0.002 | 1.0 / 0.0 |
| d10_along | 8 | sgbm x1 | 0.99 | 0.137 | 0.027 | 0.144 | 1.318 / 9.304 | 0.366 | 0.0003 | 1.0 / 0.0 |
| d10_along | 8 | plane x1 | 0.20 | 0.261 | 0.051 | 0.078 | 6.577 / 9.304 | 0.236 | 2e-05 | 0.524 / 0.0002 |
| d10_along | 8 | plane x4 | 0.45 | 0.608 | 0.168 | 0.324 | 8.297 / 9.304 | - | - | 0.642 / 0.0002 |
| d10_along | 8 | plane x8 | 0.44 | 0.789 | 0.196 | 0.361 | 8.494 / 9.304 | - | - | 0.0 / 0.0 |
| d10_along | 8 | plane merged | 0.61 | 0.579 | 0.222 | 0.43 | 8.171 / 9.304 | 0.236 | 2e-05 | 0.774 / 0.0002 |

Why a deep pixel got no value from the plane matcher (share of deep pixels):

- d08_along n1 plane x1: {'ok': 0.117, 'not_exposed': 0.422, 'no_texture': 0.197, 'low_score': 0.014, 'ambiguous': 0.183, 'left_right': 0.066}
- d08_along n1 plane x4: {'ok': 0.282, 'not_exposed': 0.126, 'no_texture': 0.11, 'low_score': 0.026, 'ambiguous': 0.336, 'left_right': 0.12}
- d08_along n1 plane x8: {'ok': 0.3, 'not_exposed': 0.187, 'no_texture': 0.053, 'low_score': 0.039, 'ambiguous': 0.307, 'left_right': 0.115}
- d10_along n1 plane x1: {'ok': 0.201, 'not_exposed': 0.343, 'no_texture': 0.18, 'low_score': 0.013, 'ambiguous': 0.2, 'left_right': 0.064}
- d10_along n1 plane x4: {'ok': 0.451, 'not_exposed': 0.031, 'no_texture': 0.069, 'low_score': 0.031, 'ambiguous': 0.322, 'left_right': 0.095}
- d10_along n1 plane x8: {'ok': 0.444, 'not_exposed': 0.116, 'no_texture': 0.032, 'low_score': 0.043, 'ambiguous': 0.277, 'left_right': 0.088}
- d10_across n1 plane x1: {'ok': 0.196, 'not_exposed': 0.31, 'no_texture': 0.094, 'low_score': 0.033, 'ambiguous': 0.245, 'left_right': 0.122}
- d10_across n1 plane x4: {'ok': 0.478, 'not_exposed': 0.048, 'no_texture': 0.006, 'low_score': 0.053, 'ambiguous': 0.261, 'left_right': 0.154}
- d10_across n1 plane x8: {'ok': 0.452, 'not_exposed': 0.137, 'no_texture': 0.008, 'low_score': 0.084, 'ambiguous': 0.186, 'left_right': 0.133}
- d15_along n1 plane x1: {'ok': 0.372, 'not_exposed': 0.323, 'no_texture': 0.075, 'low_score': 0.02, 'ambiguous': 0.161, 'left_right': 0.049}
- d15_along n1 plane x4: {'ok': 0.597, 'not_exposed': 0.073, 'no_texture': 0.027, 'low_score': 0.048, 'ambiguous': 0.203, 'left_right': 0.052}
- d15_along n1 plane x8: {'ok': 0.531, 'not_exposed': 0.206, 'no_texture': 0.011, 'low_score': 0.044, 'ambiguous': 0.164, 'left_right': 0.043}
- d10_along n8 plane x1: {'ok': 0.201, 'not_exposed': 0.328, 'no_texture': 0.205, 'low_score': 0.006, 'ambiguous': 0.213, 'left_right': 0.046}
- d10_along n8 plane x4: {'ok': 0.446, 'not_exposed': 0.031, 'no_texture': 0.089, 'low_score': 0.025, 'ambiguous': 0.33, 'left_right': 0.079}
- d10_along n8 plane x8: {'ok': 0.437, 'not_exposed': 0.116, 'no_texture': 0.041, 'low_score': 0.039, 'ambiguous': 0.289, 'left_right': 0.078}
