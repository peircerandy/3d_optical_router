# Optical Router Benchmark Comparison

Comparing **GDSFactory Naive 2D** (`route_single`, unbuffered crossings & no obstacle avoidance), **LiDAR 2D Baseline** (`comp_LiDAR.yml` with `--il_cross=0.18`), and **Our 3D Router** (`router3d_default.yml`: Si Layer 0 + SiN Layer 1 + adiabatic taper vias).

> [!NOTE]
> **Evaluation Methodology:** Both `lidar2d` and `router3d` are evaluated at `il_cross = 0.18 dB`. `lidar2d` prices Si bends at `0.01 dB/90°`, whereas `router3d` prices Si bends at `0.03 dB/90°` and SiN bends at `0.01 dB/90°` (with `0.15 dB/cm` SiN propagation vs `1.5 dB/cm` Si propagation and `0.08 dB` per adiabatic via). `gdsfactory` inserts no MMI crossing cells and does not avoid other components, so its `Crossings` and `Overlaps` reflect raw physical waveguide/device collisions. Legacy `mrr_weight_bank_*` YAMLs in `external/LiDAR` target GDSFactory 7 (`grating_coupler_elliptical_lumerical(layer=...)`) and are incompatible with `gdsfactory 8.26.1` across all 3 methods, so they are moved to optional benchmarks.

## Results Table

| Benchmark | Method | Status | Nets | Crossings | Vias | Total WL (um) | GDS WL (um) | Max IL (dB) | Sim Max IL (dB) | Router DRV | Post-Layout DRC | Route Time (s) |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
<<<<<<< HEAD
| `clements_8x8` | GDSFactory 2D | OK | 79/79 | 0 | 0 | 22277.3 | 22969.8 | 16.960 | 15.700 | 12 (12/0) | 140 | 0.35 |
| `clements_8x8` | LiDAR 2D | OK | 79/79 | 0 | 0 | 21365.7 | 21367.2 | 16.286 | 15.935 | 0 | 0 | 6.13 |
| `clements_8x8` | 3D Router (Ours) | OK | 79/79 | 0 | 16 | 21323.2 | 21324.8 | 16.613 | 16.202 | 0 | 0 | 6.12 |
| `multiportmmi_8x8` | GDSFactory 2D | OK | 111/111 | 3 | 0 | 26635.6 | 23411.4 | 10.141 | 8.050 | 101 (78/20) | 354 | 0.46 |
| `multiportmmi_8x8` | LiDAR 2D | OK | 111/111 | 33 | 0 | 24021.3 | 24875.8 | 12.181 | 8.431 | 0 | 132 | 95.93 |
| `multiportmmi_8x8` | 3D Router (Ours) | OK | 111/111 | 4 | 28 | 25689.5 | 25761.2 | 10.527 | 10.449 | 0 | 22 | 472.92 |
| `multiportmmi_16x16` | GDSFactory 2D | OK | 223/223 | 17 | 0 | 101364.6 | 75939.1 | 12.111 | 8.350 | 445 (374/54) | 885 | 0.94 |
| `multiportmmi_16x16` | LiDAR 2D | OK | 223/223 | 63 | 0 | 87600.4 | 89223.2 | 15.233 | 8.984 | 0 | 176 | 385.98 |
| `multiportmmi_16x16` | 3D Router (Ours) | OK | 223/223 | 0 | 52 | 89893.5 | 89894.5 | 10.924 | 10.913 | 0 | 11 | 4787.48 |
| `clements_16x16` | GDSFactory 2D | OK | 287/287 | 0 | 0 | 64361.2 | - | 27.663 | - | 72 (72/0) | - | 2.30 |
| `clements_16x16` | LiDAR 2D | OK | 287/287 | 0 | 0 | 60347.4 | - | 26.523 | - | 0 | - | 107.62 |
| `clements_16x16` | 3D Router (Ours) | OK | 287/287 | 0 | 36 | 60732.8 | - | 27.284 | - | 0 | - | 236.56 |
| `multiportmmi_32x32` | GDSFactory 2D | OK | 447/447 | 34 | 0 | 387705.6 | - | 17.087 | - | 1545 (1393/118) | - | 3.27 |
| `multiportmmi_32x32` | LiDAR 2D | OK | 447/447 | 121 | 0 | 330798.2 | - | 20.240 | - | 0 | - | 2917.73 |

## Key Deltas (3D Router vs. Baselines)

- **`clements_8x8`**: vs. GDSFactory 2D: 0 raw crossings, 12 collinear waveguide overlaps, 0 component collisions; Crossings vs. LiDAR 2D: 0 -> 0; Max IL: 16.286 -> 16.613 dB (+0.327 dB); Total WL: 21365.7 -> 21323.2 um (-0.2%); Route Time: 6.13s -> 6.12s (1.00x); 3D Vias placed: 16.
- **`multiportmmi_8x8`**: vs. GDSFactory 2D: 3 raw crossings, 78 collinear waveguide overlaps, 20 component collisions; Crossings vs. LiDAR 2D: 33 -> 4 (+87.9%); Max IL: 12.181 -> 10.527 dB (-1.654 dB); Total WL: 24021.3 -> 25689.5 um (+6.9%); Route Time: 95.93s -> 472.92s (4.93x); 3D Vias placed: 28.
- **`multiportmmi_16x16`**: vs. GDSFactory 2D: 17 raw crossings, 374 collinear waveguide overlaps, 54 component collisions; Crossings vs. LiDAR 2D: 63 -> 0 (+100.0%); Max IL: 15.233 -> 10.924 dB (-4.309 dB); Total WL: 87600.4 -> 89893.5 um (+2.6%); Route Time: 385.98s -> 4787.48s (12.40x); 3D Vias placed: 52.
- **`clements_16x16`**: vs. GDSFactory 2D: 0 raw crossings, 72 collinear waveguide overlaps, 0 component collisions; Crossings vs. LiDAR 2D: 0 -> 0; Max IL: 26.523 -> 27.284 dB (+0.761 dB); Total WL: 60347.4 -> 60732.8 um (+0.6%); Route Time: 107.62s -> 236.56s (2.20x); 3D Vias placed: 36.
- **`multiportmmi_32x32`**: vs. GDSFactory 2D: 34 raw crossings, 1393 collinear waveguide overlaps, 118 component collisions.
=======
| `clements_8x8` | GDSFactory 2D | OK | 79/79 | 0 | 0 | 22277.3 | 22969.8 | 16.960 | 15.700 | 12 (12/0) | 140 | 1.09 |
| `clements_8x8` | LiDAR 2D | OK | 79/79 | 0 | 0 | 21365.7 | 21367.2 | 16.286 | 16.654 | 0 | 0 | 10.71 |
| `clements_8x8` | 3D Router (Ours) | OK | 79/79 | 0 | 16 | 21323.2 | 21324.8 | 16.613 | 16.700 | 0 | 0 | 8.23 |
| `multiportmmi_8x8` | GDSFactory 2D | OK | 111/111 | 3 | 0 | 26635.6 | 23411.4 | 10.141 | 8.050 | 101 (78/20) | 354 | 0.63 |
| `multiportmmi_8x8` | LiDAR 2D | OK | 111/111 | 33 | 0 | 24021.3 | 24017.4 | 12.181 | 13.840 | 0 | 137 | 137.02 |
| `multiportmmi_8x8` | 3D Router (Ours) | OK | 111/111 | 4 | 28 | 25689.5 | 25657.2 | 10.527 | 11.278 | 0 | 24 | 423.66 |
| `multiportmmi_16x16` | GDSFactory 2D | OK | 223/223 | 17 | 0 | 101364.6 | 75939.1 | 12.111 | 8.350 | 445 (374/54) | 885 | 1.12 |
| `multiportmmi_16x16` | LiDAR 2D | OK | 223/223 | 63 | 0 | 87600.4 | 87592.4 | 15.233 | 16.708 | 0 | 186 | 468.38 |
| `multiportmmi_16x16` | 3D Router (Ours) | OK | 223/223 | 0 | 52 | 89893.5 | 89894.5 | 10.924 | 11.532 | 0 | 11 | 3914.70 |
| `clements_16x16` | GDSFactory 2D | OK | 287/287 | 0 | 0 | 64361.2 | 63952.9 | 27.663 | 25.600 | 72 (72/0) | 436 | 1.58 |
| `clements_16x16` | LiDAR 2D | OK | 287/287 | 0 | 0 | 60347.4 | 60352.0 | 26.523 | 27.652 | 0 | 0 | 71.31 |
| `clements_16x16` | 3D Router (Ours) | OK | 287/287 | 0 | 36 | 60732.8 | 60739.0 | 27.284 | 27.601 | 0 | 0 | 171.74 |
| `multiportmmi_32x32` | GDSFactory 2D | OK | 447/447 | 34 | 0 | 387705.6 | 273335.4 | 17.087 | 8.650 | 1545 (1393/118) | 1904 | 2.26 |
| `multiportmmi_32x32` | LiDAR 2D | OK | 447/447 | 121 | 0 | 330798.2 | 330816.4 | 20.240 | 22.643 | 0 | 311 | 4168.40 |
| `multiportmmi_32x32` | 3D Router (Ours) | OK | 447/447 | 0 | 72 | 333571.2 | 333590.0 | 11.993 | 12.344 | 0 | 22 | 13425.88 |

## Key Deltas (3D Router vs. Baselines)

- **`clements_8x8`**: vs. GDSFactory 2D: 0 raw crossings, 12 collinear waveguide overlaps, 0 component collisions; Crossings vs. LiDAR 2D: 0 -> 0; Max IL: 16.286 -> 16.613 dB (+0.327 dB); Total WL: 21365.7 -> 21323.2 um (-0.2%); Route Time: 10.71s -> 8.23s (0.77x); 3D Vias placed: 16.
- **`multiportmmi_8x8`**: vs. GDSFactory 2D: 3 raw crossings, 78 collinear waveguide overlaps, 20 component collisions; Crossings vs. LiDAR 2D: 33 -> 4 (+87.9%); Max IL: 12.181 -> 10.527 dB (-1.654 dB); Total WL: 24021.3 -> 25689.5 um (+6.9%); Route Time: 137.02s -> 423.66s (3.09x); 3D Vias placed: 28.
- **`multiportmmi_16x16`**: vs. GDSFactory 2D: 17 raw crossings, 374 collinear waveguide overlaps, 54 component collisions; Crossings vs. LiDAR 2D: 63 -> 0 (+100.0%); Max IL: 15.233 -> 10.924 dB (-4.309 dB); Total WL: 87600.4 -> 89893.5 um (+2.6%); Route Time: 468.38s -> 3914.70s (8.36x); 3D Vias placed: 52.
- **`clements_16x16`**: vs. GDSFactory 2D: 0 raw crossings, 72 collinear waveguide overlaps, 0 component collisions; Crossings vs. LiDAR 2D: 0 -> 0; Max IL: 26.523 -> 27.284 dB (+0.761 dB); Total WL: 60347.4 -> 60732.8 um (+0.6%); Route Time: 71.31s -> 171.74s (2.41x); 3D Vias placed: 36.
- **`multiportmmi_32x32`**: vs. GDSFactory 2D: 34 raw crossings, 1393 collinear waveguide overlaps, 118 component collisions; Crossings vs. LiDAR 2D: 121 -> 0 (+100.0%); Max IL: 20.240 -> 11.993 dB (-8.247 dB); Total WL: 330798.2 -> 333571.2 um (+0.8%); Route Time: 4168.40s -> 13425.88s (3.22x); 3D Vias placed: 72.
>>>>>>> eb6b05eb7fbba3b187d7bffadb03be74a0e36b71
