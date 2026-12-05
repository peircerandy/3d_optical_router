# 3D Optical Router: Multi-Tier Silicon Photonic Detailed Routing

An Electronic-Photonic Design Automation (EPDA) framework for **3D multi-tier silicon photonics detailed routing** (Silicon + Silicon Nitride with vertical adiabatic taper transitions), developed for **ECE 544: Silicon Photonics for Computing Systems** and extended from the 2D planar [LiDAR](https://github.com/ScopeX-ASU/LiDAR) (ISPD 2025) router.

## Key Capabilities

- **4D Asymmetric Curvy-Aware A\* Search `(x, y, θ, z)`:** Routes simultaneously across heterogeneous photonic tiers with distinct minimum bend radii ($R_{\text{Si}} = 5\,\mu\text{m}$, $R_{\text{SiN}} = 25\,\mu\text{m}$), per-layer propagation/bend/crossing loss models, and hairpin U-turn pruning.
- **3D Adiabatic Interlayer Transitions:** Procedural Si $\leftrightarrow$ SiN adiabatic taper generation ($55\,\mu\text{m} \times 2.0\,\mu\text{m}$, $0.08\,\text{dB}$/via) with dual-layer spatial occupancy keep-outs (`DrcManager.checkTaperClearance`).
- **Layer- & Material-Aware Crossing Insertion:** Supports in-plane MMI crossing insertion (`gf.components.crossing`) across 2D–2D, 2D–3D, and 3D–3D intersections on any layer where `allow_crossings: True`.
- **3-Way Benchmarking & Independent Post-Layout Verification:** Automated comparison of **GDSFactory Naive 2D**, **LiDAR 2D**, and **3D Router (`router3d`)**, paired with independent KLayout `klayout.db` DRC, GDS-extracted physical loss simulation, **SAX** C-band S-parameter simulation, and **Ansys Lumerical INTERCONNECT** `.spi` netlist export.

---

## 1. Environment Setup

### Step 1: Clone External Reference Repositories

```bash
bash scripts/setup_externals.sh
```

This clones **LiDAR** (2D baseline + benchmark YAML netlists) and **PICBench** into `external/`.

### Step 2: Routing & Benchmarking Environment (Recommended — LiDAR Requirements)

`router3d` and the `external/LiDAR` baseline currently require **Python 3.11** and **`gdsfactory == 8.26.1`** (matching `external/LiDAR/requirements.txt`):

```bash
conda create -n lidar_baseline python=3.11 -y
conda activate lidar_baseline
pip install --upgrade pip
pip install -r external/LiDAR/requirements.txt
```

> **Note:** Use this `lidar_baseline` environment for running `run_3d_router.py`, `run_2d_baseline.py`, `scripts/run_benchmarks.py`, `scripts/post_layout_verify.py`, and the unit tests (`tests/`).

### Step 3: Optional SAX S-Parameter Verification Environment (`lidar3d`)

The repository's root `environment.yml` / `requirements.txt` installs newer `gdsfactory`/`klayout` alongside **`sax` and `jax`**. Because `router3d` currently targets `gdsfactory == 8.26.1`, this environment is **only needed if you want to run SAX C-band S-parameter verification** (`scripts/sax_interconnect_sim.py`):

```bash
conda env create -f environment.yml
conda activate lidar3d
```

*(Alternatively, `pip install -r requirements.txt` inside a separate Python 3.11 `venv`.)*

---

## 2. Running the 3D Router (`router3d`)

Run the 3D router from the repository root with a benchmark netlist YAML and router configuration YAML:

```bash
python run_3d_router.py \
  --config src/router3d/config/router3d_default.yml \
  --benchmark external/LiDAR/src/picroute/benchmarks/clements_8x8/clements_8x8.yml \
  --run.output_layout_gds_path output/router3d_result.gds
```

- Any YAML parameter can be overridden on the command line using dotted flags (e.g., `--run.output_layout_gds_path`, `--dr.maxIteration`, `--il_cross`).
- To run the naive 2D GDSFactory baseline standalone:
  ```bash
  python run_2d_baseline.py
  ```

### Configuration Reference (`src/router3d/config/router3d_default.yml`)

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `run.random_state` | `42` | Random seed for deterministic net ordering/tie-breaking |
| `run.output_layout_gds_path` | `output/router3d_result.gds` | Output path for exported multi-tier GDSII layout |
| `dr.maxIteration` | `10` | Maximum Negotiated Rip-up and Reroute (NRR) iterations |
| `dr.net_order` | `topo` | Net routing order (`topo` = topological) |
| `dr.group` | `True` | Group parallel/bundle nets during ordering |
| `dr.enable_45_neighbor` | `True` | Enable $45^\circ$ diagonal routing moves |
| `dr.ripup_times` | `10` | Maximum rip-up attempts before terminating NRR |
| `dr.grid_resolution` | `2` | Spatial grid pitch in $\mu\text{m}$ ($\ge 2$) |
| `dr.bend_radius` | `5.0` | Global fallback bend radius ($\mu\text{m}$) |
| `dr.net_bound_scale_factor` | `1.5` | Bounding-box expansion factor per net |
| `dr.net_default_bound` | `100` | Minimum routing bounding margin (grid units) |
| `dr.loss_congestion` | `1.0` | Congestion penalty weight (dB-equivalent) |
| `dr.historyCost` | `2.0` | History cost added per rip-up collision (dB-equivalent) |
| `il_cross` | `0.18` | Global crossing loss alias (dB) for evaluation reporting |
| `show_temp` | `False` | Stream intermediate layouts to KLayout via `klive` |
| `eval` | `comp` | Evaluation mode (`comp` for computing meshes / `noc` for NoC) |

#### Per-Layer Stack Parameters (`dr.layers.<id>`)

Each integer key (`0`, `1`, ...) defines a physical routing tier:

| Key | Si (`0`) | SiN (`1`) | Description |
| :--- | :---: | :---: | :--- |
| `name` / `material` | `Si` / `Silicon` | `SiN` / `Silicon Nitride` | Layer name & material (non-Si materials omit `SLAB150` in crossings unless `crossing_slab_layer` is set) |
| `gds_layer` | `[1, 0]` | `[4, 0]` | GDSII `(layer, datatype)` tuple |
| `loss_propagation` | `1.5` | `0.15` | Propagation loss ($\text{dB/cm}$) |
| `loss_bending` | `0.03` | `0.01` | Bend loss ($\text{dB}/90^\circ$) |
| `bend_radius` | `5.0` | `25.0` | Minimum Euler bend radius ($\mu\text{m}$) |
| `waveguide_width` | `0.5` | `0.8` | Single-mode waveguide width ($\mu\text{m}$) |
| `loss_crossing` | `0.18` | `0.35` | In-plane crossing insertion loss ($\text{dB}$) |
| `allow_crossings` | `True` | `False` | Whether in-plane crossings are permitted on this tier |
| `crossing_slab_layer` | *(optional)* | *(optional)* | Optional custom GDS `[layer, datatype]` for crossing slab body |

#### Inter-Tier Transition Parameters (`dr.transitions.<from>-<to>`)

| Key | Default (`0-1`) | Description |
| :--- | :---: | :--- |
| `name` | `Si_to_SiN_adiabatic` | Transition identifier |
| `type` | `procedural` | Procedural adiabatic taper generator (`procedural`) |
| `loss_taper` | `0.08` | Insertion loss per vertical transition ($\text{dB}$) |
| `taper_length` | `55.0` | Adiabatic coupling runway length ($\mu\text{m}$) |
| `taper_width` | `2.0` | Keep-out corridor width on both layers ($\mu\text{m}$) |
| `tip_width_from` / `tip_width_to` | `0.15` / `0.15` | Minimum taper tip widths ($\mu\text{m}$) |
| `via_layer` | `[3, 0]` | GDSII marker layer for adiabatic coupler footprint |
| `bidirectional` | `True` | Allow both upward (`0 -> 1`) and downward (`1 -> 0`) transitions |

---

## 3. Running Benchmarks & Verification Tools

### A. 3-Way Benchmark Suite (`scripts/run_benchmarks.py`)

Runs **GDSFactory 2D**, **LiDAR 2D**, and **3D Router** across the benchmark suite, automatically invokes independent KLayout post-layout DRC & physical loss verification on every completed GDS, and exports CSV, Markdown, combined 2×3 plots, and individual PNGs per metric under `output/benchmarks/`.

```bash
# Run core benchmarks (clements_8x8, multiportmmi_8x8)
python scripts/run_benchmarks.py --suite core

# Run full suite (core + 16x16 + 32x32) with no timeout, resuming completed runs
python scripts/run_benchmarks.py --suite all --no-timeout --resume

# Run specific benchmarks or methods
python scripts/run_benchmarks.py --benchmarks multiportmmi_8x8 --methods lidar2d router3d --no-timeout

# Re-run independent post-layout DRC & loss verification on all OK rows and refresh plots
python scripts/run_benchmarks.py --reverify

# Regenerate Markdown summary and combined/individual plots directly from CSV
python scripts/run_benchmarks.py --plots-only
```

**All `scripts/run_benchmarks.py` CLI Flags:**

| Flag | Default | Description |
| :--- | :--- | :--- |
| `--suite {core,all}` | `all` | `core` (`clements_8x8`, `multiportmmi_8x8`) or `all` (adds `multiportmmi_16x16`, `clements_16x16`, `multiportmmi_32x32`) |
| `--benchmarks NAME [NAME ...]` | *(none)* | Explicit benchmark names to run (overrides `--suite`) |
| `--methods {gdsfactory,lidar2d,router3d} [...]` | all 3 | Subset of routing methods to evaluate |
| `--timeout SECONDS` | `300` | Per-run timeout in seconds (`<= 0` disables timeout) |
| `--no-timeout` | `False` | Disable per-run timeout completely (equivalent to `--timeout 0`) |
| `--out-dir PATH` | `output/benchmarks` | Output directory for CSV, Markdown, plots, GDS, and logs |
| `--resume` | `False` | Skip `(benchmark, method)` pairs already marked `OK` in CSV |
| `--verify-gds GDS [GDS ...]` | *(none)* | Run standalone KLayout DRC & loss verification on one or more `.gds` files |
| `--reverify` | `False` | Re-run post-layout verification on all `OK` rows in CSV and regenerate outputs |
| `--plots-only` | `False` | Regenerate Markdown summary and combined + individual PNG plots from existing CSV |

### B. Independent Post-Layout GDS DRC & Physical Loss Verifier (`scripts/post_layout_verify.py`)

Operates directly on exported `.gds` polygons via KLayout's `klayout.db.Region` engine (independent of router internals): checks Si (`0.18 um`) and SiN (`0.25 um`) minimum spacing, cross-net SiN overlaps, waveguide-to-device body collisions, disconnected 3D vias, GDS polygon-extracted wirelength per layer, and critical-path physical insertion loss.

```bash
python scripts/post_layout_verify.py \
  output/benchmarks/gds/multiportmmi_8x8_router3d.gds \
  --benchmark external/LiDAR/src/picroute/benchmarks/multiportmmi_8x8/multiportmmi_8x8.yml
```

| Flag | Description |
| :--- | :--- |
| `gds_files` *(positional)* | One or more `.gds` files to verify |
| `--benchmark PATH` | Optional benchmark YAML for critical-path physical loss simulation |
| `--json` | Emit machine-readable JSON output |

### C. SAX S-Parameter Simulation & Lumerical INTERCONNECT Export (`scripts/sax_interconnect_sim.py`)

Extracts per-net physical Si/SiN wirelengths, bend angles, adiabatic tapers, and MMI crossings from a `.gds` layout, exports an **Ansys Lumerical INTERCONNECT** optical SPICE netlist (`.spi`), and runs a C-band (`1530–1570 nm`) **SAX** S-parameter transmission simulation (run in the `lidar3d` environment for `sax`/`jax`):

```bash
/path/to/lidar3d/bin/python scripts/sax_interconnect_sim.py \
  output/benchmarks/gds/multiportmmi_8x8_router3d.gds \
  --benchmark external/LiDAR/src/picroute/benchmarks/multiportmmi_8x8/multiportmmi_8x8.yml \
  --export-interconnect output/benchmarks/interconnect/multiportmmi_8x8_router3d.spi \
  --sax-plot output/benchmarks/plots/multiportmmi_8x8_sax_spectrum.png
```

| Flag | Description |
| :--- | :--- |
| `gds` *(positional)* | Input routed `.gds` file |
| `--benchmark PATH` *(required)* | Benchmark YAML netlist file |
| `--export-interconnect PATH` | Output path for Lumerical INTERCONNECT `.spi` netlist |
| `--sax-plot PATH` | Output PNG path for the C-band $|S_{21}|^2$ spectrum plot |

---

## 4. Running Unit Tests

```bash
python -m unittest discover -s tests -v
```

Covers 3D `Bitmap` indexing/occupancy (`tests/test_Bitmap.py`), layer-aware `DrcManager` spacing/taper/component DRC (`tests/test_drc.py`), and `AstarSearch` multi-tier pathfinding and layer mapping (`tests/test_astarsearch.py`).

---

## 5. Project Structure

```text
3d_optical_router/
├── README.md                              # Setup, usage, configuration, and CLI reference
├── environment.yml / requirements.txt     # SAX/JAX verification environment (lidar3d)
├── run_3d_router.py                       # Main CLI entrypoint for router3d
├── run_2d_baseline.py                     # Standalone naive GDSFactory 2D baseline
├── src/router3d/
│   ├── config/                            # router3d_default.yml and CLI/YAML parser
│   ├── database/                          # Schematic netlist, Nets, dBPort, macros
│   ├── drc/                               # 3D Bitmap and layer-aware DrcManager
│   ├── routing/                           # 4D AstarSearch and NRR DrGridRoute
│   └── utils/                             # Euler smoothing and S-bend port connectors
├── scripts/
│   ├── setup_externals.sh                 # Clones external/LiDAR and external/PICBench
│   ├── run_benchmarks.py                  # 3-way benchmark runner & plot generator
│   ├── post_layout_verify.py              # Independent KLayout GDS DRC & loss verifier
│   └── sax_interconnect_sim.py            # SAX S-parameter simulator & INTERCONNECT .spi export
├── docs/
│   ├── PHYSICAL_LOSS_SPEC.md              # Literature-calibrated Si/SiN physical loss spec
│   └── PARTNER_GUIDE.md                   # Engineering architecture & roadmap notes
├── output/benchmarks/
│   ├── comparison_results.csv             # Latest 3-way benchmark results table
│   ├── comparison_summary.md              # Formatted Markdown summary & deltas
│   ├── comparison_plots.png               # Combined 2x3 comparison figure
│   ├── plots/                             # Individual PNG charts + SAX spectra
│   └── interconnect/                      # Exported Lumerical INTERCONNECT .spi netlists
├── tests/                                 # Unit test suite (46 tests)
├── weekly_reports/                        # ECE 544 weekly progress reports (.tex/.pdf)
└── external/                              # Untouched upstream LiDAR & PICBench baselines
```

---

## 6. Future Work

- **Modernize `gdsfactory` / `klayout` compatibility:** Migrate `router3d` from `gdsfactory == 8.26.1` to the latest `gdsfactory` / `klayout` releases so routing and SAX verification share a single unified environment.
- **Large-scale runtime acceleration (`32x32+`):** Port the inner A\* expansion loop to C++/Cython or introduce hierarchical global routing to scale efficiently to 450+ net fabrics.
- **Additional 3D SiN-on-Si benchmarks & full LVS:** Benchmark against custom 3D SiN-on-Si interposer and microring switch netlists and add automated GDS-level Layout-vs-Schematic (LVS) port-to-port connectivity verification.

## Acknowledgments

Built upon the 2D curvy-aware PIC router **LiDAR**:
> Hongjian Zhou, Keren Zhu, and Jiaqi Gu, *"LiDAR: Automated Curvy Waveguide Detailed Routing for Large-Scale Photonic Integrated Circuits,"* International Symposium on Physical Design (ISPD), 2025.
