"""Post-layout SAX S-parameter circuit simulation and Lumerical INTERCONNECT export.

Extracts per-net physical Si/SiN wirelengths, bends, adiabatic tapers, and MMI
crossings directly from an exported ``.gds`` layout (via ``klayout.db``), then:
  1. Runs a C-band (1.53-1.57 um) S-parameter circuit simulation using ``sax``
     (when run in an environment with ``sax`` + ``jax`` installed, e.g. ``lidar3d``),
     computing optical transmission |S_out,in|^2 (dB) and saving a spectrum plot.
  2. Exports a Lumerical INTERCONNECT-compatible optical SPICE netlist (``.spi``)
     containing the extracted physical waveguide, taper, crossing, and device
     elements for direct import into Ansys Lumerical INTERCONNECT.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import Any

import klayout.db as kdb
import numpy as np
import yaml

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from post_layout_verify import (
    ALPHA_SI_DB_PER_UM,
    ALPHA_SIN_DB_PER_UM,
    LOSS_BEND_SI_DB_PER_90,
    LOSS_BEND_SIN_DB_PER_90,
    LOSS_CROSSING_DB,
    LOSS_TAPER_DB,
    SI_LAYER,
    SI_WIDTH_UM,
    SIN_LAYER,
    SIN_WIDTH_UM,
    VIA_LAYER,
    _classify_top_instances,
    _device_loss_from_component,
    _estimate_polygon_bend_deg,
    _region_for_instance,
)


def extract_post_layout_netlist(
    gds_path: Path, benchmark_yml: Path
) -> dict[str, Any]:
    """Extract device metadata and per-net physical GDS parameters."""
    with open(benchmark_yml) as f:
        yml = yaml.load(f, Loader=yaml.UnsafeLoader) or {}

    instances = yml.get("instances", {}) or {}
    library = yml.get("library", {}) or {}
    nets = yml.get("nets", {}) or {}

    layout = kdb.Layout()
    layout.read(str(gds_path))
    dbu = layout.dbu
    top_cell = layout.top_cell()
    if top_cell is None:
        raise ValueError(f"No top cell in {gds_path}")

    si_idx = layout.find_layer(*SI_LAYER)
    sin_idx = layout.find_layer(*SIN_LAYER)
    via_idx = layout.find_layer(*VIA_LAYER)

    net_insts, crossing_insts, _ = _classify_top_instances(layout, top_cell)
    crossing_centers = [
        (c.bbox().center().x * dbu, c.bbox().center().y * dbu) for c in crossing_insts
    ]

    per_net_si: dict[str, kdb.Region] = {}
    per_net_sin: dict[str, kdb.Region] = {}
    per_net_via: dict[str, kdb.Region] = {}
    for net_name, inst in net_insts:
        per_net_si.setdefault(net_name, kdb.Region()).insert(
            _region_for_instance(layout, inst, si_idx)
        )
        per_net_sin.setdefault(net_name, kdb.Region()).insert(
            _region_for_instance(layout, inst, sin_idx)
        )
        per_net_via.setdefault(net_name, kdb.Region()).insert(
            _region_for_instance(layout, inst, via_idx)
        )

    dev_meta: dict[str, dict[str, Any]] = {}
    for inst_name, inst_cfg in instances.items():
        comp = str(inst_cfg.get("component", "device")) if isinstance(inst_cfg, dict) else "device"
        macro = (inst_cfg.get("settings") or {}).get("macro_type") if isinstance(inst_cfg, dict) else None
        if macro and macro in library and library[macro].get("iloss") is not None:
            dev_loss = float(library[macro]["iloss"])
        else:
            dev_loss = _device_loss_from_component(comp)
        dev_meta[inst_name] = {"component": comp, "iloss_db": dev_loss}

    net_records: list[dict[str, Any]] = []
    net_items = (
        list(nets.items())
        if isinstance(nets, dict)
        else [(f"n_{i}", n) for i, n in enumerate(nets)]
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
        u, u_port = (s.strip() for s in p1.split(",", 1))
        v, v_port = (s.strip() for s in p2.split(",", 1))

        r_si_m = per_net_si.get(net_name, kdb.Region()).merged()
        r_sin_m = per_net_sin.get(net_name, kdb.Region()).merged()
        r_via_m = per_net_via.get(net_name, kdb.Region()).merged()

        si_len = ((r_si_m - r_via_m).area() * dbu * dbu) / SI_WIDTH_UM
        sin_len = ((r_sin_m - r_via_m).area() * dbu * dbu) / SIN_WIDTH_UM
        n_vias = r_via_m.count()
        si_bend_deg = sum(
            _estimate_polygon_bend_deg(p, dbu) for p in (r_si_m - r_via_m).each()
        )
        sin_bend_deg = sum(
            _estimate_polygon_bend_deg(p, dbu) for p in (r_sin_m - r_via_m).each()
        )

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
                    probe = kdb.Region(
                        kdb.Box(pt.x - pad, pt.y - pad, pt.x + pad, pt.y + pad)
                    )
                    if not (probe & r_si_m).is_empty():
                        n_cross += 1

        net_records.append(
            {
                "name": net_name,
                "src": u,
                "src_port": u_port,
                "dst": v,
                "dst_port": v_port,
                "si_len_um": round(si_len, 3),
                "sin_len_um": round(sin_len, 3),
                "si_bend_deg": round(si_bend_deg, 1),
                "sin_bend_deg": round(sin_bend_deg, 1),
                "vias": n_vias,
                "crossings": n_cross,
            }
        )

    return {"devices": dev_meta, "nets": net_records}


def export_interconnect_spice(
    extracted: dict[str, Any], out_spi: Path, circuit_name: str
) -> Path:
    """Export an Ansys Lumerical INTERCONNECT-compatible optical SPICE netlist."""
    lines = [
        f"* Post-Layout 3D Optical Router SPICE Netlist for Lumerical INTERCONNECT",
        f"* Circuit: {circuit_name}",
        f"* Generated from GDS polygon extraction (Si + SiN + adiabatic tapers + MMI crossings)",
        "",
        f".subckt {circuit_name}",
    ]

    # Collect per-device port sets for clean node wiring
    dev_ports: dict[str, list[str]] = {}
    for rec in extracted["nets"]:
        dev_ports.setdefault(rec["src"], []).append(rec["src_port"])
        dev_ports.setdefault(rec["dst"], []).append(rec["dst_port"])

    lines.append("* --- Photonic Devices ---")
    for dev_name, meta in extracted["devices"].items():
        ports = sorted(set(dev_ports.get(dev_name, ["o1"])))
        port_nodes = " ".join(f"{dev_name}_{p}" for p in ports)
        comp = meta["component"]
        il_db = meta["iloss_db"]
        lines.append(
            f"X_{dev_name} {port_nodes} {comp} insertion_loss_dB={il_db:.3f}"
        )

    lines.append("")
    lines.append("* --- Post-Layout Extracted Routed Interconnects ---")
    for rec in extracted["nets"]:
        n = rec["name"]
        src_node = f"{rec['src']}_{rec['src_port']}"
        dst_node = f"{rec['dst']}_{rec['dst_port']}"
        excess_loss = (
            (rec["si_bend_deg"] / 90.0) * LOSS_BEND_SI_DB_PER_90
            + (rec["sin_bend_deg"] / 90.0) * LOSS_BEND_SIN_DB_PER_90
            + rec["vias"] * LOSS_TAPER_DB
            + rec["crossings"] * LOSS_CROSSING_DB
        )
        # Chain Si waveguide -> (optional) SiN waveguide -> lumped bend/taper/crossing loss
        cur = src_node
        if rec["si_len_um"] > 0.0:
            nxt = f"{n}_mid_si" if (rec["sin_len_um"] > 0.0 or excess_loss > 0.0) else dst_node
            lines.append(
                f"O_WG_SI_{n} {cur} {nxt} O_WG_SI "
                f"length={rec['si_len_um']:.3f}e-6 loss={ALPHA_SI_DB_PER_UM * 1e6:.2f} neff=2.40 ng=4.20"
            )
            cur = nxt
        if rec["sin_len_um"] > 0.0:
            nxt = f"{n}_mid_sin" if excess_loss > 0.0 else dst_node
            lines.append(
                f"O_WG_SIN_{n} {cur} {nxt} O_WG_SIN "
                f"length={rec['sin_len_um']:.3f}e-6 loss={ALPHA_SIN_DB_PER_UM * 1e6:.2f} neff=1.65 ng=2.05"
            )
            cur = nxt
        if excess_loss > 0.0 or cur != dst_node:
            lines.append(
                f"O_ATT_{n} {cur} {dst_node} O_ATTENUATOR "
                f"loss_dB={excess_loss:.4f} vias={rec['vias']} crossings={rec['crossings']}"
            )

    lines.append(f".ends {circuit_name}")
    out_spi.parent.mkdir(parents=True, exist_ok=True)
    out_spi.write_text("\n".join(lines) + "\n")
    return out_spi


def run_sax_simulation(
    extracted: dict[str, Any],
    out_plot: Path | None = None,
    wl_min: float = 1.53,
    wl_max: float = 1.57,
    n_pts: int = 81,
) -> dict[str, Any]:
    """Evaluate C-band S-parameter transmission using SAX along critical path."""
    try:
        import jax.numpy as jnp
        import sax
    except ImportError as exc:
        return {
            "available": False,
            "reason": f"SAX/JAX not installed in {sys.executable} ({exc}). "
            "Run with your lidar3d conda environment that includes sax.",
        }

    import networkx as nx

    # Identify the critical input-to-output path from the extracted netlist DAG
    g = nx.DiGraph()
    for dev, meta in extracted["devices"].items():
        g.add_node(dev, iloss_db=meta["iloss_db"])
    for rec in extracted["nets"]:
        net_il = (
            rec["si_len_um"] * ALPHA_SI_DB_PER_UM
            + rec["sin_len_um"] * ALPHA_SIN_DB_PER_UM
            + (rec["si_bend_deg"] / 90.0) * LOSS_BEND_SI_DB_PER_90
            + (rec["sin_bend_deg"] / 90.0) * LOSS_BEND_SIN_DB_PER_90
            + rec["vias"] * LOSS_TAPER_DB
            + rec["crossings"] * LOSS_CROSSING_DB
        )
        g.add_edge(rec["src"], rec["dst"], rec=rec, net_il=net_il)

    dp: dict[str, tuple[float, list[str]]] = {}
    for node in nx.topological_sort(g):
        dl = float(g.nodes[node].get("iloss_db", 0.0))
        preds = list(g.predecessors(node))
        if not preds:
            dp[node] = (dl, [node])
        else:
            best = (-1.0, [])
            for p in preds:
                cand = dp[p][0] + g[p][node]["net_il"] + dl
                if cand > best[0]:
                    best = (cand, dp[p][1] + [node])
            dp[node] = best

    sinks = [n for n in g.nodes if g.out_degree(n) == 0 and n in dp]
    crit_sink = max(sinks, key=lambda n: dp[n][0])
    crit_nodes = dp[crit_sink][1]

    # Build a 2-port SAX cascade circuit along the post-layout critical path
    def wg_si(wl=1.55, length=10.0):
        neff = 2.40 - 1.16 * (wl - 1.55)
        alpha_np = ALPHA_SI_DB_PER_UM * math.log(10.0) / 20.0
        t = jnp.exp((-alpha_np + 1j * 2.0 * jnp.pi * neff / wl) * length)
        return sax.reciprocal({("o1", "o2"): t})

    def wg_sin(wl=1.55, length=10.0):
        neff = 1.65 - 0.26 * (wl - 1.55)
        alpha_np = ALPHA_SIN_DB_PER_UM * math.log(10.0) / 20.0
        t = jnp.exp((-alpha_np + 1j * 2.0 * jnp.pi * neff / wl) * length)
        return sax.reciprocal({("o1", "o2"): t})

    def lumped_element(wl=1.55, loss_db=0.0):
        # Mild C-band wavelength roll-off (0.15 dB at band edges for couplers/GCs)
        bw_roll = 0.15 * ((wl - 1.55) / 0.02) ** 2 if loss_db >= 1.5 else 0.0
        amp = 10.0 ** (-(loss_db + bw_roll) / 20.0)
        return sax.reciprocal({("o1", "o2"): amp * jnp.ones_like(wl)})

    sax_instances: dict[str, Any] = {}
    sax_connections: dict[str, str] = {}
    chain: list[str] = []

    for idx, node in enumerate(crit_nodes):
        d_inst = f"dev_{idx}"
        sax_instances[d_inst] = {
            "component": "lumped_element",
            "settings": {"loss_db": float(g.nodes[node]["iloss_db"])},
        }
        chain.append(d_inst)
        if idx < len(crit_nodes) - 1:
            rec = g[node][crit_nodes[idx + 1]]["rec"]
            if rec["si_len_um"] > 0:
                nm = f"si_{idx}"
                sax_instances[nm] = {
                    "component": "wg_si",
                    "settings": {"length": float(rec["si_len_um"])},
                }
                chain.append(nm)
            if rec["sin_len_um"] > 0:
                nm = f"sin_{idx}"
                sax_instances[nm] = {
                    "component": "wg_sin",
                    "settings": {"length": float(rec["sin_len_um"])},
                }
                chain.append(nm)
            excess = (
                (rec["si_bend_deg"] / 90.0) * LOSS_BEND_SI_DB_PER_90
                + (rec["sin_bend_deg"] / 90.0) * LOSS_BEND_SIN_DB_PER_90
                + rec["vias"] * LOSS_TAPER_DB
                + rec["crossings"] * LOSS_CROSSING_DB
            )
            if excess > 0:
                nm = f"exc_{idx}"
                sax_instances[nm] = {
                    "component": "lumped_element",
                    "settings": {"loss_db": float(excess)},
                }
                chain.append(nm)

    for a, b in zip(chain[:-1], chain[1:]):
        sax_connections[f"{a},o2"] = f"{b},o1"

    netlist = {
        "instances": sax_instances,
        "connections": sax_connections,
        "ports": {"in": f"{chain[0]},o1", "out": f"{chain[-1]},o2"},
    }
    circuit_fn, _ = sax.circuit(
        netlist=netlist,
        models={"wg_si": wg_si, "wg_sin": wg_sin, "lumped_element": lumped_element},
    )

    wls = jnp.linspace(wl_min, wl_max, n_pts)
    S = circuit_fn(wl=wls)
    s21 = S[("in", "out")]
    trans_db = np.asarray(20.0 * jnp.log10(jnp.abs(s21)))
    wls_np = np.asarray(wls)
    mid_idx = len(wls_np) // 2

    if out_plot is not None:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(7.2, 4.4))
        ax.plot(wls_np * 1e3, trans_db, linewidth=2.0, color="#2E8B57")
        ax.set_xlabel("Wavelength (nm)", fontsize=10.5)
        ax.set_ylabel("Critical-Path Transmission |S21|^2 (dB)", fontsize=10.5)
        ax.set_title("Post-Layout SAX S-Parameter C-Band Spectrum", fontsize=12, fontweight="bold")
        ax.grid(True, linestyle="--", alpha=0.4)
        fig.tight_layout()
        out_plot.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(str(out_plot), dpi=180)
        plt.close(fig)

    return {
        "available": True,
        "critical_path_len": len(crit_nodes),
        "il_1550nm_db": round(float(-trans_db[mid_idx]), 3),
        "il_cband_worst_db": round(float(-trans_db.min()), 3),
        "plot_path": str(out_plot) if out_plot else None,
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Post-layout SAX S-parameter simulation and Lumerical INTERCONNECT export."
    )
    parser.add_argument("gds", type=Path, help="Input routed GDS file.")
    parser.add_argument(
        "--benchmark",
        type=Path,
        required=True,
        help="Benchmark YAML netlist file.",
    )
    parser.add_argument(
        "--export-interconnect",
        type=Path,
        default=None,
        help="Output path for Lumerical INTERCONNECT .spi netlist.",
    )
    parser.add_argument(
        "--sax-plot",
        type=Path,
        default=None,
        help="Optional PNG path to save the SAX C-band transmission spectrum.",
    )
    args = parser.parse_args()

    extracted = extract_post_layout_netlist(args.gds.resolve(), args.benchmark.resolve())
    print(
        f"[EXTRACT] {args.gds.name}: {len(extracted['devices'])} devices, "
        f"{len(extracted['nets'])} nets",
        flush=True,
    )

    if args.export_interconnect:
        spi_path = export_interconnect_spice(
            extracted, args.export_interconnect.resolve(), args.gds.stem
        )
        print(f"[INTERCONNECT] Exported SPICE netlist: {spi_path}", flush=True)

    sax_res = run_sax_simulation(extracted, out_plot=args.sax_plot)
    if sax_res.get("available"):
        print(
            f"[SAX] 1550 nm Max IL = {sax_res['il_1550nm_db']:.3f} dB, "
            f"C-band worst IL = {sax_res['il_cband_worst_db']:.3f} dB "
            f"(critical path: {sax_res['critical_path_len']} devices)",
            flush=True,
        )
    else:
        print(f"[SAX] Skipped: {sax_res['reason']}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
