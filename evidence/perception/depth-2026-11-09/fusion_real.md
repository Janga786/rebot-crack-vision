# Depth-frame averaging on the real D405 (saved real frames)

`tools/depth_fusion_study.py`. Error of an n-frame fused depth against the fused other half of the same recording, with the reference's own noise removed; `rel` = relative to one frame, ideal = 1/sqrt(n).

## cam01_20261029T012940Z (848x480, 30 frames, fb 7.984 px m)

**0.103 m** (2904 px): single frame 0.0868 mm = 0.064 px of disparity; the 0.1 mm depth unit is 0.0748 px, one disparity level is 0.0418 mm. Plane residual on 16 px tiles: one frame 0.0888 mm, all frames fused 0.0626 mm (0.0445 px).

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 0.1033 | 1.0 | 1.0 | 0.1062 | 0.1062 | 0.1062 |
| 2 | 0.0667 | 0.646 | 0.707 | 0.0711 | 0.0711 | 0.0711 |
| 4 | 0.0459 | 0.444 | 0.5 | 0.0515 | 0.0562 | 0.0521 |
| 8 | 0.0333 | 0.322 | 0.354 | 0.0411 | 0.0492 | 0.0414 |
| 15 | 0.0246 | 0.238 | 0.258 | 0.0347 | 0.0484 | 0.0348 |

**0.35 m** (26703 px): single frame 0.6592 mm = 0.0425 px of disparity; the 0.1 mm depth unit is 0.0065 px, one disparity level is 0.4798 mm. Plane residual on 16 px tiles: one frame 0.3241 mm, all frames fused 0.2758 mm (0.0183 px).

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 1.3938 | 1.0 | 1.0 | 1.4672 | 1.4672 | 1.4672 |
| 2 | 1.1732 | 0.842 | 0.707 | 1.2647 | 1.2647 | 1.2595 |
| 4 | 0.7833 | 0.562 | 0.5 | 0.8797 | 0.9393 | 0.9074 |
| 8 | 0.6125 | 0.439 | 0.354 | 0.7223 | 0.8232 | 0.7649 |
| 15 | 0.4581 | 0.329 | 0.258 | 0.6283 | 0.7281 | 0.6479 |

**0.412 m** (4128 px): single frame 0.7376 mm = 0.0345 px of disparity; the 0.1 mm depth unit is 0.0047 px, one disparity level is 0.6636 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 0.8495 | 1.0 | 1.0 | 0.8836 | 0.8836 | 0.8836 |
| 2 | 0.6637 | 0.781 | 0.707 | 0.706 | 0.706 | 0.7069 |
| 4 | 0.5418 | 0.638 | 0.5 | 0.5817 | 0.6303 | 0.5939 |
| 8 | 0.3728 | 0.439 | 0.354 | 0.4387 | 0.5202 | 0.4451 |
| 15 | 0.2432 | 0.286 | 0.258 | 0.3315 | 0.4659 | 0.344 |

## preflight_20261029T012703Z (848x480, 30 frames, fb 7.984 px m)

**0.104 m** (2794 px): single frame 0.091 mm = 0.0661 px of disparity; the 0.1 mm depth unit is 0.0733 px, one disparity level is 0.0426 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 0.1113 | 1.0 | 1.0 | 0.1135 | 0.1135 | 0.1135 |
| 2 | 0.0751 | 0.675 | 0.707 | 0.0784 | 0.0784 | 0.0784 |
| 4 | 0.0539 | 0.484 | 0.5 | 0.0572 | 0.0629 | 0.0584 |
| 8 | 0.0343 | 0.308 | 0.354 | 0.0406 | 0.0493 | 0.041 |
| 15 | 0.0225 | 0.202 | 0.258 | 0.0321 | 0.0471 | 0.0318 |

**0.35 m** (26526 px): single frame 0.6685 mm = 0.0431 px of disparity; the 0.1 mm depth unit is 0.0065 px, one disparity level is 0.4785 mm. Plane residual on 16 px tiles: one frame 0.3343 mm, all frames fused 0.2653 mm (0.0177 px).

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 1.5941 | 1.0 | 1.0 | 1.6442 | 1.6442 | 1.6442 |
| 2 | 0.9354 | 0.587 | 0.707 | 1.0214 | 1.0214 | 1.0184 |
| 4 | 0.7909 | 0.496 | 0.5 | 0.8749 | 0.8921 | 0.8875 |
| 8 | 0.6137 | 0.385 | 0.354 | 0.7213 | 0.7715 | 0.734 |
| 15 | 0.4026 | 0.253 | 0.258 | 0.5715 | 0.6535 | 0.5694 |

**0.412 m** (4400 px): single frame 0.7093 mm = 0.0327 px of disparity; the 0.1 mm depth unit is 0.0047 px, one disparity level is 0.6649 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 1.1891 | 1.0 | 1.0 | 1.2093 | 1.2093 | 1.2093 |
| 2 | 0.7632 | 0.642 | 0.707 | 0.7942 | 0.7942 | 0.7944 |
| 4 | 0.6479 | 0.545 | 0.5 | 0.5718 | 0.7293 | 0.6843 |
| 8 | 0.4012 | 0.337 | 0.354 | 0.4117 | 0.4765 | 0.4577 |
| 15 | 0.2203 | 0.185 | 0.258 | 0.3117 | 0.4561 | 0.3116 |

## preflight_20261029T013546Z (848x480, 30 frames, fb 7.984 px m)

**0.103 m** (2831 px): single frame 0.0877 mm = 0.0658 px of disparity; the 0.1 mm depth unit is 0.0752 px, one disparity level is 0.0416 mm. Plane residual on 16 px tiles: one frame 0.0619 mm, all frames fused 0.0624 mm (0.0426 px).

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 0.094 | 1.0 | 1.0 | 0.0971 | 0.0971 | 0.0971 |
| 2 | 0.0669 | 0.712 | 0.707 | 0.0711 | 0.0711 | 0.0711 |
| 4 | 0.0444 | 0.472 | 0.5 | 0.0499 | 0.0514 | 0.0506 |
| 8 | 0.0377 | 0.401 | 0.354 | 0.0446 | 0.0473 | 0.0448 |
| 15 | 0.0242 | 0.257 | 0.258 | 0.0342 | 0.0466 | 0.0342 |

**0.35 m** (27094 px): single frame 0.6697 mm = 0.0431 px of disparity; the 0.1 mm depth unit is 0.0065 px, one disparity level is 0.4793 mm. Plane residual on 16 px tiles: one frame 0.3401 mm, all frames fused 0.2709 mm (0.0183 px).

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 1.7472 | 1.0 | 1.0 | 1.8349 | 1.8349 | 1.8349 |
| 2 | 1.2401 | 0.71 | 0.707 | 1.3607 | 1.3607 | 1.3609 |
| 4 | 0.9903 | 0.567 | 0.5 | 1.1121 | 1.1347 | 1.1379 |
| 8 | 0.7219 | 0.413 | 0.354 | 0.9122 | 0.928 | 0.914 |
| 15 | 0.5605 | 0.321 | 0.258 | 0.7677 | 0.8301 | 0.7927 |

**0.411 m** (4178 px): single frame 0.7265 mm = 0.0332 px of disparity; the 0.1 mm depth unit is 0.0047 px, one disparity level is 0.6627 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 1.4138 | 1.0 | 1.0 | 1.4401 | 1.4401 | 1.4401 |
| 2 | 0.7433 | 0.526 | 0.707 | 0.7975 | 0.7975 | 0.7922 |
| 4 | 0.558 | 0.395 | 0.5 | 0.627 | 0.6333 | 0.6216 |
| 8 | 0.4579 | 0.324 | 0.354 | 0.5393 | 0.5677 | 0.5336 |
| 15 | 0.2739 | 0.194 | 0.258 | 0.3918 | 0.4635 | 0.3874 |

## preflight_20261029T205938Z (848x480, 30 frames, fb 7.984 px m)

**0.107 m** (2246 px): single frame 0.0968 mm = 0.0673 px of disparity; the 0.1 mm depth unit is 0.0697 px, one disparity level is 0.0448 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 0.0822 | 1.0 | 1.0 | 0.085 | 0.085 | 0.085 |
| 2 | 0.0686 | 0.835 | 0.707 | 0.0719 | 0.0719 | 0.0719 |
| 4 | 0.0431 | 0.524 | 0.5 | 0.0481 | 0.0526 | 0.0482 |
| 8 | 0.0301 | 0.366 | 0.354 | 0.0369 | 0.0473 | 0.0371 |
| 15 | 0.0216 | 0.263 | 0.258 | 0.0305 | 0.0451 | 0.0306 |

**0.355 m** (20662 px): single frame 0.7469 mm = 0.0466 px of disparity; the 0.1 mm depth unit is 0.0063 px, one disparity level is 0.4942 mm. Plane residual on 16 px tiles: one frame 0.3677 mm, all frames fused 0.2778 mm (0.0181 px).

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 1.061 | 1.0 | 1.0 | 1.1012 | 1.1012 | 1.1012 |
| 2 | 0.8004 | 0.754 | 0.707 | 0.8525 | 0.8525 | 0.853 |
| 4 | 0.56 | 0.528 | 0.5 | 0.6153 | 0.6568 | 0.6329 |
| 8 | 0.3857 | 0.364 | 0.354 | 0.4633 | 0.5354 | 0.4855 |
| 15 | 0.2949 | 0.278 | 0.258 | 0.4065 | 0.4829 | 0.417 |

**0.414 m** (7095 px): single frame 0.906 mm = 0.0417 px of disparity; the 0.1 mm depth unit is 0.0047 px, one disparity level is 0.6717 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 1.8907 | 1.0 | 1.0 | 1.9783 | 1.9783 | 1.9783 |
| 2 | 1.2745 | 0.674 | 0.707 | 1.4008 | 1.4008 | 1.4012 |
| 4 | 1.1149 | 0.59 | 0.5 | 1.2595 | 1.304 | 1.2578 |
| 8 | 1.1078 | 0.586 | 0.354 | 1.2746 | 1.2493 | 1.2515 |
| 15 | 0.5822 | 0.308 | 0.258 | 0.8003 | 0.8798 | 0.8234 |

**0.526 m** (11715 px): single frame 6.0569 mm = 0.1774 px of disparity; the 0.1 mm depth unit is 0.0029 px, one disparity level is 1.0832 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 5.7989 | 1.0 | 1.0 | 6.0137 | 6.0137 | 6.0137 |
| 2 | 4.0435 | 0.697 | 0.707 | 4.3462 | 4.3462 | 4.3459 |
| 4 | 3.5558 | 0.613 | 0.5 | 3.7141 | 3.9612 | 3.8963 |
| 8 | 3.0471 | 0.525 | 0.354 | 3.3625 | 3.5561 | 3.4383 |
| 15 | 1.5929 | 0.275 | 0.258 | 2.2114 | 2.5397 | 2.2527 |

## preflight_20261029T210200Z (848x480, 30 frames, fb 7.984 px m)

**0.103 m** (1753 px): single frame 0.1147 mm = 0.0856 px of disparity; the 0.1 mm depth unit is 0.0755 px, one disparity level is 0.0414 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 0.1183 | 1.0 | 1.0 | 0.1218 | 0.1218 | 0.1218 |
| 2 | 0.085 | 0.719 | 0.707 | 0.0898 | 0.0898 | 0.0898 |
| 4 | 0.0823 | 0.696 | 0.5 | 0.1063 | 0.0868 | 0.0873 |
| 8 | 0.0547 | 0.462 | 0.354 | 0.0682 | 0.065 | 0.0619 |
| 15 | 0.029 | 0.245 | 0.258 | 0.0472 | 0.0522 | 0.041 |

**0.355 m** (21070 px): single frame 0.778 mm = 0.0489 px of disparity; the 0.1 mm depth unit is 0.0064 px, one disparity level is 0.4921 mm. Plane residual on 16 px tiles: one frame 0.4058 mm, all frames fused 0.322 mm (0.0194 px).

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 1.2648 | 1.0 | 1.0 | 1.2993 | 1.2993 | 1.2993 |
| 2 | 0.9414 | 0.744 | 0.707 | 0.9863 | 0.9863 | 0.9872 |
| 4 | 0.6323 | 0.5 | 0.5 | 0.6809 | 0.7089 | 0.6987 |
| 8 | 0.4467 | 0.353 | 0.354 | 0.5207 | 0.5921 | 0.5366 |
| 15 | 0.2973 | 0.235 | 0.258 | 0.4132 | 0.4838 | 0.4205 |

**0.411 m** (5596 px): single frame 0.8585 mm = 0.0393 px of disparity; the 0.1 mm depth unit is 0.0047 px, one disparity level is 0.6608 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 1.0232 | 1.0 | 1.0 | 1.0625 | 1.0625 | 1.0625 |
| 2 | 0.8528 | 0.833 | 0.707 | 0.9 | 0.9 | 0.8996 |
| 4 | 0.7293 | 0.713 | 0.5 | 0.7684 | 0.8173 | 0.7835 |
| 8 | 0.3912 | 0.382 | 0.354 | 0.483 | 0.5446 | 0.4849 |
| 15 | 0.2864 | 0.28 | 0.258 | 0.3949 | 0.5006 | 0.4051 |

## preflight_20261030T184653Z (848x480, 30 frames, fb 7.984 px m)

**0.105 m** (2774 px): single frame 0.1015 mm = 0.0746 px of disparity; the 0.1 mm depth unit is 0.0729 px, one disparity level is 0.0429 mm. Plane residual on 16 px tiles: one frame 0.0767 mm, all frames fused 0.0594 mm (0.0385 px).

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 0.1122 | 1.0 | 1.0 | 0.1167 | 0.1167 | 0.1167 |
| 2 | 0.0845 | 0.753 | 0.707 | 0.0903 | 0.0903 | 0.0903 |
| 4 | 0.0441 | 0.393 | 0.5 | 0.0551 | 0.0568 | 0.0545 |
| 8 | 0.0365 | 0.325 | 0.354 | 0.0487 | 0.0546 | 0.0485 |
| 15 | 0.032 | 0.285 | 0.258 | 0.0448 | 0.0577 | 0.0452 |

**0.342 m** (20180 px): single frame 0.6347 mm = 0.0433 px of disparity; the 0.1 mm depth unit is 0.0068 px, one disparity level is 0.4584 mm. Plane residual on 16 px tiles: one frame 0.388 mm, all frames fused 0.2621 mm (0.0175 px).

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 1.0286 | 1.0 | 1.0 | 1.0547 | 1.0547 | 1.0547 |
| 2 | 0.635 | 0.617 | 0.707 | 0.678 | 0.678 | 0.6764 |
| 4 | 0.4681 | 0.455 | 0.5 | 0.5051 | 0.5546 | 0.5229 |
| 8 | 0.3258 | 0.317 | 0.354 | 0.3834 | 0.4498 | 0.4006 |
| 15 | 0.2331 | 0.227 | 0.258 | 0.3306 | 0.3999 | 0.3296 |

**0.417 m** (5803 px): single frame 0.9822 mm = 0.045 px of disparity; the 0.1 mm depth unit is 0.0046 px, one disparity level is 0.6818 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 2.1183 | 1.0 | 1.0 | 2.1927 | 2.1927 | 2.1927 |
| 2 | 1.6808 | 0.793 | 0.707 | 1.7678 | 1.7678 | 1.7736 |
| 4 | 1.3506 | 0.638 | 0.5 | 1.4388 | 1.5001 | 1.4645 |
| 8 | 0.7993 | 0.377 | 0.354 | 0.9378 | 0.9747 | 0.9796 |
| 15 | 0.5663 | 0.267 | 0.258 | 0.7873 | 0.8749 | 0.8009 |

**0.564 m** (2452 px): single frame 5.6914 mm = 0.1403 px of disparity; the 0.1 mm depth unit is 0.0025 px, one disparity level is 1.2438 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 4.4213 | 1.0 | 1.0 | 4.6837 | 4.6837 | 4.6837 |
| 2 | 4.1344 | 0.935 | 0.707 | 4.4202 | 4.4202 | 4.4139 |
| 4 | 3.2492 | 0.735 | 0.5 | 3.464 | 3.7192 | 3.5981 |
| 8 | 2.0927 | 0.473 | 0.354 | 2.53 | 2.8763 | 2.6016 |
| 15 | 1.5456 | 0.35 | 0.258 | 2.1449 | 2.536 | 2.1858 |

## video_test_hd (1280x720, 300 frames, fb 11.976 px m)

**0.099 m** (1813 px): single frame 0.0655 mm = 0.0799 px of disparity; the 0.1 mm depth unit is 0.1227 px, one disparity level is 0.0255 mm. Plane residual on 16 px tiles: one frame 0.093 mm, all frames fused 0.093 mm (0.1194 px).

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 0.073 | 1.0 | 1.0 | 0.0733 | 0.0733 | 0.0733 |
| 2 | 0.0632 | 0.866 | 0.707 | 0.0636 | 0.0636 | 0.0636 |
| 4 | 0.0412 | 0.564 | 0.5 | 0.0417 | 0.048 | 0.0417 |
| 8 | 0.0288 | 0.395 | 0.354 | 0.0295 | 0.0391 | 0.0296 |
| 15 | 0.0207 | 0.284 | 0.258 | 0.0217 | 0.0381 | 0.0218 |
| 30 | 0.0147 | 0.201 | 0.183 | 0.0162 | 0.0323 | 0.0162 |
| 60 | 0.0099 | 0.136 | 0.129 | 0.0119 | 0.0314 | 0.012 |
| 120 | 0.0075 | 0.103 | 0.091 | 0.01 | 0.0306 | 0.0101 |

**0.54 m** (1610 px): single frame 5.3512 mm = 0.2141 px of disparity; the 0.1 mm depth unit is 0.0041 px, one disparity level is 0.7618 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 5.0114 | 1.0 | 1.0 | 5.0183 | 5.0183 | 5.0183 |
| 2 | 3.4435 | 0.687 | 0.707 | 3.4504 | 3.4504 | 3.4535 |
| 4 | 3.1479 | 0.628 | 0.5 | 2.9192 | 3.3293 | 3.1588 |
| 8 | 2.1869 | 0.436 | 0.354 | 2.0553 | 2.5216 | 2.2026 |
| 15 | 1.6944 | 0.338 | 0.258 | 1.539 | 2.0546 | 1.7146 |
| 30 | 0.6507 | 0.13 | 0.183 | 0.6907 | 0.9663 | 0.7017 |
| 60 | 0.6203 | 0.124 | 0.129 | 0.6651 | 0.803 | 0.6736 |
| 120 | 0.2936 | 0.059 | 0.091 | 0.3936 | 0.5865 | 0.3939 |

## video_test_hd2 (1280x720, 300 frames, fb 11.976 px m)

**0.099 m** (2087 px): single frame 0.0645 mm = 0.0773 px of disparity; the 0.1 mm depth unit is 0.1219 px, one disparity level is 0.0256 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 0.0778 | 1.0 | 1.0 | 0.0781 | 0.0781 | 0.0781 |
| 2 | 0.0518 | 0.666 | 0.707 | 0.0523 | 0.0523 | 0.0523 |
| 4 | 0.0419 | 0.539 | 0.5 | 0.0425 | 0.0477 | 0.0425 |
| 8 | 0.0256 | 0.329 | 0.354 | 0.0263 | 0.0364 | 0.0266 |
| 15 | 0.0198 | 0.254 | 0.258 | 0.0211 | 0.0383 | 0.0211 |
| 30 | 0.0161 | 0.207 | 0.183 | 0.0177 | 0.0327 | 0.0177 |
| 60 | 0.0134 | 0.172 | 0.129 | 0.0152 | 0.0317 | 0.0152 |
| 120 | 0.0081 | 0.104 | 0.091 | 0.0109 | 0.0303 | 0.0109 |

**0.54 m** (1637 px): single frame 5.3923 mm = 0.2123 px of disparity; the 0.1 mm depth unit is 0.0041 px, one disparity level is 0.7618 mm.

| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |
|---|---|---|---|---|---|---|
| 1 | 4.565 | 1.0 | 1.0 | 4.582 | 4.582 | 4.582 |
| 2 | 3.9597 | 0.867 | 0.707 | 3.9761 | 3.9761 | 3.9793 |
| 4 | 2.2673 | 0.497 | 0.5 | 2.2168 | 2.425 | 2.3013 |
| 8 | 1.886 | 0.413 | 0.354 | 1.7779 | 2.2076 | 1.9268 |
| 15 | 1.2725 | 0.279 | 0.258 | 1.309 | 1.4847 | 1.3322 |
| 30 | 0.7115 | 0.156 | 0.183 | 0.8059 | 0.944 | 0.8135 |
| 60 | 0.6105 | 0.134 | 0.129 | 0.7275 | 0.8741 | 0.7268 |
| 120 | 0.441 | 0.097 | 0.091 | 0.6006 | 0.7007 | 0.5916 |

