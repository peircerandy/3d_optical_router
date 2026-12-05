# Optical Router Benchmark Comparison

Comparing **GDSFactory Naive 2D** (`route_single`, unbuffered crossings & no obstacle avoidance), **LiDAR 2D Baseline** (`comp_LiDAR.yml` with `--il_cross=0.18`), and **Our 3D Router** (`router3d_default.yml`: Si Layer 0 + SiN Layer 1 + adiabatic taper vias).

> [!NOTE]
> **Evaluation Methodology:** Both `lidar2d` and `router3d` are evaluated at `il_cross = 0.18 dB`. `lidar2d` prices Si bends at `0.01 dB/90°`, whereas `router3d` prices Si bends at `0.03 dB/90°` and SiN bends at `0.01 dB/90°` (with `0.15 dB/cm` SiN propagation vs `1.5 dB/cm` Si propagation and `0.08 dB` per adiabatic via). `gdsfactory` inserts no MMI crossing cells and does not avoid other components, so its `Crossings` and `Overlaps` reflect raw physical waveguide/device collisions. Legacy `mrr_weight_bank_*` YAMLs in `external/LiDAR` target GDSFactory 7 (`grating_coupler_elliptical_lumerical(layer=...)`) and are incompatible with `gdsfactory 8.26.1` across all 3 methods, so they are moved to optional benchmarks.

## Results Table

| Benchmark | Method | Status | Nets | Crossings | Vias | Total WL (um) | Max IL (dB) | DRV (WG/Dev Ov) | Route Time (s) |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `clements_8x8` | GDSFactory 2D | OK | 79/79 | 0 | 0 | 22277.3 | 16.960 | 12 (12/0) | 0.34 |
| `clements_8x8` | LiDAR 2D | OK | 79/79 | 0 | 0 | 21365.7 | 16.286 | 0 | 6.43 |
| `clements_8x8` | 3D Router (Ours) | OK | 79/79 | 0 | 16 | 21323.2 | 16.613 | 0 | 5.83 |
| `multiportmmi_8x8` | GDSFactory 2D | OK | 111/111 | 3 | 0 | 26635.6 | 10.141 | 101 (78/20) | 0.41 |
| `multiportmmi_8x8` | LiDAR 2D | OK | 111/111 | 33 | 0 | 24021.3 | 12.181 | 0 | 107.68 |
| `multiportmmi_8x8` | 3D Router (Ours) | TIMEOUT | - | - | - | - | - | - | - |
| `multiportmmi_16x16` | GDSFactory 2D | OK | 223/223 | 17 | 0 | 101364.6 | 12.111 | 445 (374/54) | 4.39 |
| `multiportmmi_16x16` | LiDAR 2D | OK | 223/223 | 63 | 0 | 87600.4 | 15.233 | 0 | 468.63 |
| `multiportmmi_16x16` | 3D Router (Ours) | TIMEOUT | - | - | - | - | - | - | - |
| `clements_16x16` | GDSFactory 2D | OK | 287/287 | 0 | 0 | 64361.2 | 27.663 | 72 (72/0) | 6.20 |
| `clements_16x16` | LiDAR 2D | OK | 287/287 | 0 | 0 | 60347.4 | 26.523 | 0 | 257.35 |
| `clements_16x16` | 3D Router (Ours) | TIMEOUT | - | - | - | - | - | - | - |
| `multiportmmi_32x32` | GDSFactory 2D | OK | 447/447 | 34 | 0 | 387705.6 | 17.087 | 1545 (1393/118) | 8.92 |
| `multiportmmi_32x32` | LiDAR 2D | TIMEOUT | - | - | - | - | - | - | - |
| `multiportmmi_32x32` | 3D Router (Ours) | TIMEOUT | - | - | - | - | - | - | - |

## Key Deltas (3D Router vs. Baselines)

- **`clements_8x8`**: vs. GDSFactory 2D: 0 raw crossings, 12 collinear waveguide overlaps, 0 component collisions; Crossings vs. LiDAR 2D: 0 -> 0; Max IL: 16.286 -> 16.613 dB (+0.327 dB); Total WL: 21365.7 -> 21323.2 um (-0.2%); Route Time: 6.43s -> 5.83s (0.91x); 3D Vias placed: 16.
- **`multiportmmi_8x8`**: vs. GDSFactory 2D: 3 raw crossings, 78 collinear waveguide overlaps, 20 component collisions.
- **`multiportmmi_16x16`**: vs. GDSFactory 2D: 17 raw crossings, 374 collinear waveguide overlaps, 54 component collisions.
- **`clements_16x16`**: vs. GDSFactory 2D: 0 raw crossings, 72 collinear waveguide overlaps, 0 component collisions.
- **`multiportmmi_32x32`**: vs. GDSFactory 2D: 34 raw crossings, 1393 collinear waveguide overlaps, 118 component collisions.
