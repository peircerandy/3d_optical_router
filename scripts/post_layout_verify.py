"""Independent post-layout GDS DRC and physical loss verification.

Operates directly on exported ``.gds`` files using KLayout's ``klayout.db``
polygon/region engine (completely decoupled from the router's internal grid
bitmap and loss accounting).

Checks performed:
  1. Post-layout GDS DRC:
     - Minimum spacing violations on routed Si (1, 0) and SiN (4, 0) waveguides.
     - Same-layer SiN (4, 0) polygon overlaps / crossings (enforcing
       ``allow_crossings: false`` physically).
     - Routed waveguide collisions into component bodies (e.g. loops into GCs
       or waveguides cutting through MMIs/MZIs).
     - Disconnected 3D via/taper markers on (3, 0) that fail to overlap both
       Si (1, 0) and SiN (4, 0).
  2. Post-layout physical loss simulation:
     - Extracts routed Si and SiN wirelengths directly from GDS polygon areas
       (excluding device bodies and taper overlap zones).
     - Counts physical adiabatic tapers (3, 0) and MMI crossing instances.
     - Computes per-net and critical-path insertion loss across the benchmark
       netlist graph using physical Si/SiN propagation, bend, crossing, taper,
       and device loss models.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path
from typing import Any

import klayout.db as kdb
import yaml


# Physical photonic loss model constants (independent of router internal logs)
SI_LAYER = (1, 0)
SIN_LAYER = (4, 0)
VIA_LAYER = (3, 0)

SI_WIDTH_UM = 0.50
SIN_WIDTH_UM = 0.80
SI_MIN_SPACE_UM = 0.18
SIN_MIN_SPACE_UM = 0.25

ALPHA_SI_DB_PER_UM = 1.5e-4       # 1.5 dB/cm
ALPHA_SIN_DB_PER_UM = 0.15e-4     # 0.15 dB/cm
LOSS_BEND_SI_DB_PER_90 = 0.03     # dB per 90 deg bend (R=5 um)
LOSS_BEND_SIN_DB_PER_90 = 0.01    # dB per 90 deg bend (R=25 um)
LOSS_CROSSING_DB = 0.18           # dB per MMI crossing
LOSS_TAPER_DB = 0.08              # dB per Si <-> SiN adiabatic taper

NET_CELL_RE = re.compile(r"^(n_\d+)(?:_3d|\d+)?(?:\$\d+)?$")


DEVICE_NAME_TOKENS = (
    "grating_coupler",
    "mzi",
    "mmi",
    "ring",
    "coupler_ring",
    "splitter",
)


def _cell_contains_device(layout: kdb.Layout, cell: kdb.Cell) -> bool:
    """Return True if cell or any immediate child cell is a photonic device."""
    if any(tok in cell.name.lower() for tok in DEVICE_NAME_TOKENS):
        return True
    for child_idx in cell.each_child_cell():
        cname = layout.cell_name(child_idx).lower()
        if any(tok in cname for tok in DEVICE_NAME_TOKENS):
            return True
    return False


def _cell_contains_crossing(layout: kdb.Layout, cell: kdb.Cell) -> bool:
    """Return True if cell or any immediate child cell is a crossing device."""
    if "crossing" in cell.name.lower():
        return True
    for child_idx in cell.each_child_cell():
        if "crossing" in layout.cell_name(child_idx).lower():
            return True
    return False


def _classify_top_instances(
    layout: kdb.Layout, top_cell: kdb.Cell
) -> tuple[list[tuple[str, kdb.Instance]], list[kdb.Instance], list[kdb.Instance]]:
    """Partition top-level GDS instances into routed nets, crossings, and devices."""
    net_insts: list[tuple[str, kdb.Instance]] = []
    crossing_insts: list[kdb.Instance] = []
    device_insts: list[kdb.Instance] = []

    for inst in top_cell.each_inst():
        cname = layout.cell_name(inst.cell_index)
        m = NET_CELL_RE.match(cname)
        if m:
            net_insts.append((m.group(1), inst))
        elif _cell_contains_crossing(layout, inst.cell):
            crossing_insts.append(inst)
        elif _cell_contains_device(layout, inst.cell):
            device_insts.append(inst)
        else:
            net_insts.append((cname, inst))

    return net_insts, crossing_insts, device_insts


def _region_for_instance(
    layout: kdb.Layout, inst: kdb.Instance, layer_idx: int
) -> kdb.Region:
    """Collect all shapes on ``layer_idx`` under ``inst`` transformed to top cell."""
    if layer_idx is None or layer_idx < 0:
        return kdb.Region()
    si = kdb.RecursiveShapeIterator(layout, inst.cell, layer_idx)
    reg = kdb.Region(si)
    reg.transform(inst.trans)
    return reg


def _estimate_polygon_bend_deg(poly: kdb.Polygon, dbu: float) -> float:
    """Estimate accumulated waveguide turning angle (degrees) from a routed polygon."""
    # Sample hull edges longer than 1.0 um (skipping tiny Euler discretization chords
    # by accumulating heading deltas along consecutive boundary segments on one side).
    pts = [(p.x * dbu, p.y * dbu) for p in poly.each_point_hull()]
    if len(pts) < 4:
        return 0.0
    # Compute total turning angle around closed boundary, then subtract 360 deg
    # (exact 2*pi for a simple closed curve) and divide by 2 (two parallel edges).
    # For a straight rectangle: sum(|dtheta|) = 360 -> (360 - 360) / 2 = 0 deg.
    # For a single 90-deg bent strip: outer turns +90, inner turns -90, caps +90*4 ->
    # sum(|dtheta|) = 360 + 2*90 = 540 -> (540 - 360) / 2 = 90 deg!
    n = len(pts)
    headings = []
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        if dx * dx + dy * dy < 1e-8:
            continue
        headings.append(math.atan2(dy, dx))
    if len(headings) < 3:
        return 0.0
    total_abs_turn = 0.0
    m = len(headings)
    for i in range(m):
        d = headings[(i + 1) % m] - headings[i]
        while d > math.pi:
            d -= 2.0 * math.pi
        while d < -math.pi:
            d += 2.0 * math.pi
        total_abs_turn += abs(d)
    bend_rad = max(0.0, (total_abs_turn - 2.0 * math.pi) / 2.0)
    return math.degrees(bend_rad)


def _device_loss_from_component(comp_name: str) -> float:
    """Return physical insertion loss (dB) for a benchmark device instance."""
    c = comp_name.lower()
    if "grating_coupler" in c or c.startswith("gc"):
        return 2.0
    if "mzi" in c:
        return 1.2
    if "mmi" in c:
        return 0.3
    if "crossing" in c:
        return LOSS_CROSSING_DB
    return 0.0


def _compute_critical_path_il(
    benchmark_yml: Path,
    per_net_il: dict[str, float],
    per_net_wl: dict[str, float],
) -> tuple[float | None, float | None]:
    """Propagate post-layout per-net losses through the benchmark netlist DAG."""
    if not benchmark_yml or not benchmark_yml.exists() or not per_net_il:
        return None, None

    import networkx as nx

    with open(benchmark_yml) as f:
        data = yaml.load(f, Loader=yaml.UnsafeLoader) or {}

    instances = data.get("instances", {}) or {}
    library = data.get("library", {}) or {}
    nets = data.get("nets", {}) or {}
    if not nets:
        return None, None

    g = nx.DiGraph()
    for inst_name, inst_cfg in instances.items():
        dev_loss = 0.0
        if isinstance(inst_cfg, dict):
            macro = (inst_cfg.get("settings") or {}).get("macro_type")
            if macro and macro in library and library[macro].get("iloss") is not None:
                dev_loss = float(library[macro]["iloss"])
            else:
                dev_loss = _device_loss_from_component(str(inst_cfg.get("component", "")))
        g.add_node(inst_name, dev_loss=dev_loss)

    net_items = (
        list(nets.items())
        if isinstance(nets, dict)
        else [(f"n_{idx}", net) for idx, net in enumerate(nets)]
    )
    for net_name, net in net_items:
        if isinstance(net, (list, tuple)) and len(net) >= 2:
            p1, p2 = str(net[0]), str(net[1])
        elif isinstance(net, dict):
            p1, p2 = str(net.get("p1", "")), str(net.get("p2", ""))
        else:
            continue
        if "," not in p1 or "," not in p2:
            continue
        u = p1.split(",")[0].strip()
        v = p2.split(",")[0].strip()
        if u == v:
            continue
        nl = per_net_il.get(net_name, 0.0)
        wl = per_net_wl.get(net_name, 0.0)
        g.add_edge(u, v, net=net_name, net_loss=nl, wl=wl)

    if not nx.is_directed_acyclic_graph(g):
        # Fallback: break any rare cycles by ordering by x-coordinate if available
        return None, None

    # Longest-loss path from any source (in_degree == 0) to any sink (out_degree == 0)
    dp_loss: dict[str, float] = {}
    dp_wl: dict[str, float] = {}
    for node in nx.topological_sort(g):
        dev_l = float(g.nodes[node].get("dev_loss", 0.0))
        preds = list(g.predecessors(node))
        if not preds:
            dp_loss[node] = dev_l
            dp_wl[node] = 0.0
        else:
            best_l = -1.0
            best_w = 0.0
            for p in preds:
                edge = g[p][node]
                cand_l = dp_loss[p] + float(edge["net_loss"]) + dev_l
                if cand_l > best_l:
                    best_l = cand_l
                    best_w = dp_wl[p] + float(edge["wl"])
            dp_loss[node] = best_l
            dp_wl[node] = best_w

    sinks = [n for n in g.nodes if g.out_degree(n) == 0 and n in dp_loss]
    if not sinks:
        return None, None
    crit_sink = max(sinks, key=lambda n: dp_loss[n])
    return round(dp_loss[crit_sink], 3), round(dp_wl[crit_sink], 2)


def verify_gds(
    gds_path: Path,
    benchmark_yml: Path | None = None,
) -> dict[str, Any]:
    """Run independent KLayout DRC and physical loss extraction on a GDS file."""
    gds_path = Path(gds_path)
    if not gds_path.exists():
        return {"error": f"File not found: {gds_path}"}

    layout = kdb.Layout()
    layout.read(str(gds_path))
    dbu = layout.dbu  # microns per database unit (typically 0.001)
    top_cell = layout.top_cell()
    if top_cell is None:
        return {"error": f"No top cell in {gds_path}"}

    si_idx = layout.find_layer(*SI_LAYER)
    sin_idx = layout.find_layer(*SIN_LAYER)
    via_idx = layout.find_layer(*VIA_LAYER)

    net_insts, crossing_insts, device_insts = _classify_top_instances(layout, top_cell)

    # Also check top-level shapes directly placed on top_cell (e.g., gdsfactory route_single)
    top_si_direct = (
        kdb.Region(top_cell.shapes(si_idx))
        if si_idx is not None and si_idx >= 0
        else kdb.Region()
    )
    top_sin_direct = (
        kdb.Region(top_cell.shapes(sin_idx))
        if sin_idx is not None and sin_idx >= 0
        else kdb.Region()
    )
    top_via_direct = (
        kdb.Region(top_cell.shapes(via_idx))
        if via_idx is not None and via_idx >= 0
        else kdb.Region()
    )

    # Build device body region (shrunk by 0.6 um so normal port entries do not false-trigger)
    dev_si_raw = kdb.Region()
    for dinst in device_insts:
        dev_si_raw += _region_for_instance(layout, dinst, si_idx)
    dev_si_merged = dev_si_raw.merged()
    inset_dbu = int(round(0.6 / dbu))
    dev_si_core = dev_si_merged.sized(-inset_dbu)

    # Build routed waveguide regions and per-net physical loss extraction
    all_routed_si = top_si_direct.dup()
    all_routed_sin = top_sin_direct.dup()
    all_vias = top_via_direct.dup()

    # Keep unmerged SiN polygons to detect pairwise overlaps / crossings
    sin_poly_list: list[kdb.Polygon] = list(top_sin_direct.each())

    per_net_si_reg: dict[str, kdb.Region] = {}
    per_net_sin_reg: dict[str, kdb.Region] = {}
    per_net_via_reg: dict[str, kdb.Region] = {}

    # Map GDS cell names (e.g. "n_35_3d", "n_350", "n_351" where LiDAR appends
    # subpath index i to netName without an underscore) back to canonical net names.
    known_nets: set[str] = set()
    if benchmark_yml and benchmark_yml.exists():
        with open(benchmark_yml) as f:
            _ydata = yaml.load(f, Loader=yaml.UnsafeLoader) or {}
        _ynets = _ydata.get("nets", {}) or {}
        if isinstance(_ynets, dict):
            known_nets = set(_ynets.keys())
        else:
            known_nets = {f"n_{i}" for i in range(len(_ynets))}

    def _canonical_net_name(raw_name: str) -> str:
        base = raw_name.split("$", 1)[0]
        if base.endswith("_3d"):
            return base[:-3]
        if known_nets:
            if base in known_nets:
                return base
            # LiDAR names 2D subpath i of net "n_k" as "n_k{i}" (e.g., "n_35" + "0" -> "n_350")
            for cut in (1, 2):
                if len(base) > cut + 2 and base[:-cut] in known_nets:
                    return base[:-cut]
        return base

    for raw_name, inst in net_insts:
        net_name = _canonical_net_name(raw_name)
        r_si = _region_for_instance(layout, inst, si_idx)
        r_sin = _region_for_instance(layout, inst, sin_idx)
        r_via = _region_for_instance(layout, inst, via_idx)

        all_routed_si += r_si
        all_routed_sin += r_sin
        all_vias += r_via

        for p in r_sin.each():
            sin_poly_list.append(p)

        per_net_si_reg.setdefault(net_name, kdb.Region()).insert(r_si)
        per_net_sin_reg.setdefault(net_name, kdb.Region()).insert(r_sin)
        per_net_via_reg.setdefault(net_name, kdb.Region()).insert(r_via)

    # Count physical MMI crossing cells
    gds_crossings = len(crossing_insts)

    # Count physical via/taper markers & check dual-layer connectivity
    via_merged = all_vias.merged()
    gds_vias = via_merged.count()
    si_merged_all = all_routed_si.merged()
    sin_merged_all = all_routed_sin.merged()

    drc_via_disconnected = 0
    for vp in via_merged.each():
        vreg = kdb.Region(vp)
        touches_si = not (vreg & si_merged_all).is_empty()
        touches_sin = not (vreg & sin_merged_all).is_empty()
        if not (touches_si and touches_sin):
            drc_via_disconnected += 1

    # Independent KLayout DRC: minimum spacing checks on routed Si and SiN
    si_space_dbu = int(round(SI_MIN_SPACE_UM / dbu))
    sin_space_dbu = int(round(SIN_MIN_SPACE_UM / dbu))
    # Subtract via taper overlap regions before spacing check (tapers intentionally narrow to 0.15 um)
    si_for_drc = si_merged_all - via_merged.sized(int(round(0.5 / dbu)))
    sin_for_drc = sin_merged_all - via_merged.sized(int(round(0.5 / dbu)))
    drc_si_min_space = si_for_drc.space_check(si_space_dbu).count()
    drc_sin_min_space = sin_for_drc.space_check(sin_space_dbu).count()

    # Independent cross-net SiN overlap check (merge each net's own SiN first so
    # same-net coupler-to-waveguide butt joints are not flagged as overlaps)
    drc_sin_overlaps = 0
    area_thresh_dbu2 = int(round(0.01 / (dbu * dbu)))
    net_sin_regions: list[kdb.Region] = [
        r.merged() for r in per_net_sin_reg.values() if not r.is_empty()
    ]
    net_sin_bboxes = [r.bbox() for r in net_sin_regions]
    for i in range(len(net_sin_regions)):
        bi = net_sin_bboxes[i]
        for j in range(i + 1, len(net_sin_regions)):
            if not bi.overlaps(net_sin_bboxes[j]):
                continue
            inter = net_sin_regions[i] & net_sin_regions[j]
            if inter.area() > area_thresh_dbu2:
                drc_sin_overlaps += 1

    # Independent waveguide-to-device interior collision check
    wg_dev_inter = (si_merged_all & dev_si_core).merged()
    drc_wg_dev_collisions = sum(
        1 for p in wg_dev_inter.each() if p.area() > int(round(0.25 / (dbu * dbu)))
    )

    # Physical waveguide lengths extracted from GDS areas
    via_area_mask = via_merged
    si_wg_only = si_merged_all - via_area_mask
    sin_wg_only = sin_merged_all - via_area_mask
    gds_si_wl_um = (si_wg_only.area() * dbu * dbu) / SI_WIDTH_UM
    gds_sin_wl_um = (sin_wg_only.area() * dbu * dbu) / SIN_WIDTH_UM

    # Taper length from via markers (each via marker is a rectangle of width ~taper_width)
    gds_via_wl_um = 0.0
    for vp in via_merged.each():
        bb = vp.bbox()
        gds_via_wl_um += max(bb.width(), bb.height()) * dbu
    gds_total_wl_um = gds_si_wl_um + gds_sin_wl_um + gds_via_wl_um

    # Per-net independent physical loss simulation
    per_net_il: dict[str, float] = {}
    per_net_wl: dict[str, float] = {}
    # Assign crossing instances to nearest routed net(s) for critical-path accounting
    crossing_centers = [
        (c.bbox().center().x * dbu, c.bbox().center().y * dbu) for c in crossing_insts
    ]

    for net_name in sorted(set(per_net_si_reg) | set(per_net_sin_reg)):
        r_si_m = per_net_si_reg.get(net_name, kdb.Region()).merged()
        r_sin_m = per_net_sin_reg.get(net_name, kdb.Region()).merged()
        r_via_m = per_net_via_reg.get(net_name, kdb.Region()).merged()

        si_len = ((r_si_m - r_via_m).area() * dbu * dbu) / SI_WIDTH_UM
        sin_len = ((r_sin_m - r_via_m).area() * dbu * dbu) / SIN_WIDTH_UM
        via_len = sum(
            max(vp.bbox().width(), vp.bbox().height()) * dbu for vp in r_via_m.each()
        )
        n_vias = r_via_m.count()

        # Estimate bends on Si and SiN polygons of this net
        si_bend_deg = sum(
            _estimate_polygon_bend_deg(p, dbu) for p in (r_si_m - r_via_m).each()
        )
        sin_bend_deg = sum(
            _estimate_polygon_bend_deg(p, dbu) for p in (r_sin_m - r_via_m).each()
        )

        # Count MMI crossings touching this net's Si bounding boxes
        n_cross = 0
        if crossing_centers and not r_si_m.is_empty():
            net_bb = r_si_m.bbox()
            pad = int(round(6.0 / dbu))
            expanded_bb = kdb.Box(
                net_bb.left - pad,
                net_bb.bottom - pad,
                net_bb.right + pad,
                net_bb.top + pad,
            )
            for cx, cy in crossing_centers:
                pt = kdb.Point(int(round(cx / dbu)), int(round(cy / dbu)))
                if expanded_bb.contains(pt):
                    # Check proximity to actual net polygon
                    probe = kdb.Region(
                        kdb.Box(pt.x - pad, pt.y - pad, pt.x + pad, pt.y + pad)
                    )
                    if not (probe & r_si_m).is_empty():
                        n_cross += 1

        net_il = (
            si_len * ALPHA_SI_DB_PER_UM
            + sin_len * ALPHA_SIN_DB_PER_UM
            + (si_bend_deg / 90.0) * LOSS_BEND_SI_DB_PER_90
            + (sin_bend_deg / 90.0) * LOSS_BEND_SIN_DB_PER_90
            + n_vias * LOSS_TAPER_DB
            + n_cross * LOSS_CROSSING_DB
        )
        per_net_il[net_name] = net_il
        per_net_wl[net_name] = si_len + sin_len + via_len

    sim_max_il_db, sim_crit_wl_um = _compute_critical_path_il(
        benchmark_yml, per_net_il, per_net_wl
    )

    drc_total = (
        drc_si_min_space
        + drc_sin_min_space
        + drc_sin_overlaps
        + drc_wg_dev_collisions
        + drc_via_disconnected
    )

    return {
        "gds_file": gds_path.name,
        "drc_total": drc_total,
        "drc_si_min_space": drc_si_min_space,
        "drc_sin_min_space": drc_sin_min_space,
        "drc_sin_overlaps": drc_sin_overlaps,
        "drc_wg_dev_collisions": drc_wg_dev_collisions,
        "drc_via_disconnected": drc_via_disconnected,
        "gds_vias": gds_vias,
        "gds_crossings": gds_crossings,
        "gds_si_wl_um": round(gds_si_wl_um, 1),
        "gds_sin_wl_um": round(gds_sin_wl_um, 1),
        "gds_total_wl_um": round(gds_total_wl_um, 1),
        "sim_max_il_db": sim_max_il_db,
        "sim_crit_wl_um": sim_crit_wl_um,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Independent post-layout GDS DRC and physical loss verification."
    )
    parser.add_argument("gds_files", nargs="+", type=Path, help="GDS files to verify.")
    parser.add_argument(
        "--benchmark",
        type=Path,
        default=None,
        help="Optional benchmark YAML for critical-path physical loss simulation.",
    )
    parser.add_argument("--json", action="store_true", help="Print JSON output.")
    args = parser.parse_args()

    exit_code = 0
    results = []
    for gds_path in args.gds_files:
        res = verify_gds(gds_path.resolve(), args.benchmark)
        results.append(res)
        if res.get("error"):
            print(f"[POST-DRC ERROR] {res['error']}", flush=True)
            exit_code = 1
            continue
        if not args.json:
            sim_il_str = (
                f"{res['sim_max_il_db']:.3f} dB"
                if res["sim_max_il_db"] is not None
                else "n/a"
            )
            print(
                f"[POST-VERIFY] {res['gds_file']}: "
                f"DRC_total={res['drc_total']} "
                f"(Si_sp={res['drc_si_min_space']}, SiN_sp={res['drc_sin_min_space']}, "
                f"SiN_ov={res['drc_sin_overlaps']}, dev_col={res['drc_wg_dev_collisions']}, "
                f"via_disc={res['drc_via_disconnected']}) | "
                f"GDS_WL={res['gds_total_wl_um']:.1f} um "
                f"(Si={res['gds_si_wl_um']:.1f}, SiN={res['gds_sin_wl_um']:.1f}), "
                f"vias={res['gds_vias']}, cross={res['gds_crossings']}, "
                f"Sim_MaxIL={sim_il_str}",
                flush=True,
            )
        if res["drc_sin_overlaps"] > 0 or res["drc_via_disconnected"] > 0:
            exit_code = 1

    if args.json:
        print(json.dumps(results, indent=2))
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
