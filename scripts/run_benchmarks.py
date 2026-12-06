"""Benchmark comparison runner for GDSFactory 2D, LiDAR 2D, and 3D Router.

Runs the PICRoute/LiDAR benchmark suite across three routing approaches,
records per-net and critical-path metrics, and exports CSV, Markdown, and
2x2 summary plots under ``output/benchmarks/``.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
BENCH_ROOT = REPO_ROOT / "external" / "LiDAR" / "src" / "picroute" / "benchmarks"
LIDAR_SCRIPT = REPO_ROOT / "external" / "LiDAR" / "src" / "picroute" / "main" / "picroute.py"
LIDAR_CONFIG = REPO_ROOT / "external" / "LiDAR" / "src" / "picroute" / "config" / "comp_LiDAR.yml"
LIDAR_CWD = REPO_ROOT / "external" / "LiDAR" / "src" / "picroute"
ROUTER3D_SCRIPT = REPO_ROOT / "run_3d_router.py"
ROUTER3D_CONFIG = REPO_ROOT / "src" / "router3d" / "config" / "router3d_default.yml"

CORE_BENCHMARKS: dict[str, Path] = {
    "clements_8x8": BENCH_ROOT / "clements_8x8" / "clements_8x8.yml",
    "multiportmmi_8x8": BENCH_ROOT / "multiportmmi_8x8" / "multiportmmi_8x8.yml",
}

LARGE_BENCHMARKS: dict[str, Path] = {
    "multiportmmi_16x16": BENCH_ROOT / "multiportmmi_16x16" / "multiportmmi_16x16.yml",
    "clements_16x16": BENCH_ROOT / "clements_16x16" / "clements_16x16.yml",
    "multiportmmi_32x32": BENCH_ROOT / "multiportmmi_32x32" / "multiportmmi_32x32.yml",
}

OPTIONAL_BENCHMARKS: dict[str, Path] = {
    "mrr_weight_bank_4x4": BENCH_ROOT / "mrr_weight_bank_4x4" / "mrr_weight_bank_4x4.yml",
    "mrr_weight_bank_8x8": BENCH_ROOT / "mrr_weight_bank_8x8" / "mrr_weight_bank_8x8.yml",
    "mrr_weight_bank_16x16": BENCH_ROOT / "mrr_weight_bank_16x16" / "mrr_weight_bank_16x16.yml",
    "toy_example": BENCH_ROOT / "toy_example" / "toy_example.gp.yml",
}

ALL_BENCHMARKS: dict[str, Path] = {
    **CORE_BENCHMARKS,
    **LARGE_BENCHMARKS,
    **OPTIONAL_BENCHMARKS,
}

DEFAULT_METHODS = ["gdsfactory", "lidar2d", "router3d"]
METHOD_LABELS = {
    "gdsfactory": "GDSFactory 2D",
    "lidar2d": "LiDAR 2D",
    "router3d": "3D Router (Ours)",
}
METHOD_COLORS = {
    "gdsfactory": "#D97757",
    "lidar2d": "#4A7C9B",
    "router3d": "#2E8B57",
}

CSV_COLUMNS = [
    "benchmark",
    "method",
    "status",
    "num_nets",
    "routed_nets",
    "total_wl_um",
    "total_crossings",
    "total_vias",
    "total_bend_deg",
    "crit_wl_um",
    "crit_crossings",
    "crit_vias",
    "max_il_db",
    "drv",
    "wg_overlaps",
    "device_overlaps",
    "post_drc_total",
    "post_sin_overlaps",
    "post_via_disc",
    "post_gds_wl_um",
    "post_sin_wl_um",
    "post_sim_max_il_db",
    "route_time_s",
    "total_time_s",
    "gds_path",
    "log_path",
]

PER_NET_RE = re.compile(
    r"Net:\s*(\S+?),\s*WL:\s*([-\d.]+)\s*um,\s*Accumulated bend:\s*([-\d.]+),\s*"
    r"Crossing:\s*(\d+)(?:,\s*Vias:\s*(\d+))?,\s*insertion loss:\s*([-\d.]+),\s*DRV:\s*(\d+)"
)
CRIT_PATH_RE = re.compile(
    r"criticalPath:\s*\[.*?\],\s*WL:\s*([-\d.]+),\s*crossing:\s*(\d+)"
    r"(?:,\s*vias:\s*(\d+))?,\s*Max Insertion loss:\s*([-\d.]+),\s*DRV:\s*(\d+),\s*DRV_path:\s*(\d+)"
)
CRIT_NOC_RE = re.compile(
    r"criticalPath:\s*ilmax\s*=\s*([-\d.]+),\s*CR\s*=\s*(\d+),\s*WL\s*=\s*([-\d.]+),\s*DRV\s*=\s*(\d+)"
)
BENCH_STATS_RE = re.compile(r"num_instances=(\d+)\s+num_nets=(\d+)")
ROUTE_TIME_RE = re.compile(r"detailed routing takes\s+([-\d.]+)\s+seconds")


def _extract_backbone_um(
    backbone: Any,
    p1_center_um: tuple[float, float],
    dbu: float,
) -> list[tuple[float, float]]:
    """Convert KFactory/GDSFactory route backbone points to micron coordinates."""
    raw_pts: list[tuple[float, float]] = []
    for pt in backbone:
        if hasattr(pt, "x") and hasattr(pt, "y"):
            raw_pts.append((float(pt.x), float(pt.y)))
        else:
            raw_pts.append((float(pt[0]), float(pt[1])))
    if len(raw_pts) < 2:
        return raw_pts

    x0, y0 = raw_pts[0]
    px, py = p1_center_um
    dist_raw = math.hypot(x0 - px, y0 - py)
    dist_scaled = math.hypot(x0 * dbu - px, y0 * dbu - py)
    scale = dbu if dist_scaled < dist_raw else 1.0
    if scale == 1.0:
        return raw_pts
    return [(x * scale, y * scale) for x, y in raw_pts]


def _polyline_bend_deg(pts: list[tuple[float, float]]) -> float:
    """Compute accumulated turning angle (degrees) along a 2D polyline."""
    vectors: list[tuple[float, float]] = []
    for i in range(len(pts) - 1):
        dx = pts[i + 1][0] - pts[i][0]
        dy = pts[i + 1][1] - pts[i][1]
        if math.hypot(dx, dy) > 1e-6:
            vectors.append((dx, dy))

    total_deg = 0.0
    for i in range(len(vectors) - 1):
        vx1, vy1 = vectors[i]
        vx2, vy2 = vectors[i + 1]
        cross = vx1 * vy2 - vy1 * vx2
        dot = vx1 * vx2 + vy1 * vy2
        total_deg += abs(math.degrees(math.atan2(cross, dot)))
    return total_deg


def _trim_endpoints(line: Any, trim_um: float = 0.25) -> Any:
    """Trim line ends slightly so shared component ports are not miscounted."""
    from shapely.geometry import LineString, Point

    if line.length <= 2.0 * trim_um + 0.5:
        return line
    coords = list(line.coords)
    start_pt = line.interpolate(trim_um)
    end_pt = line.interpolate(line.length - trim_um)
    trimmed: list[tuple[float, float]] = [(start_pt.x, start_pt.y)]
    for pt in coords[1:-1]:
        d = line.project(Point(pt))
        if trim_um < d < line.length - trim_um:
            trimmed.append((pt[0], pt[1]))
    trimmed.append((end_pt.x, end_pt.y))
    return LineString(trimmed) if len(trimmed) >= 2 else line


def _classify_intersection(inter: Any) -> tuple[int, int]:
    """Return (point_crossings, linear_overlaps) for a Shapely intersection."""
    from shapely.geometry import GeometryCollection, LineString, MultiLineString, MultiPoint, Point

    if inter.is_empty:
        return 0, 0
    if isinstance(inter, Point):
        return 1, 0
    if isinstance(inter, MultiPoint):
        return len(inter.geoms), 0
    if isinstance(inter, (LineString, MultiLineString)):
        return 0, (1 if inter.length > 0.1 else 0)
    if isinstance(inter, GeometryCollection):
        pts = 0
        lines = 0
        for g in inter.geoms:
            p, l = _classify_intersection(g)
            pts += p
            lines += l
        return pts, lines
    return 0, 0


def _run_gdsfactory_worker(bench_yml: Path, out_gds: Path, out_json: Path) -> int:
    """Isolated worker for naive 2D routing using gdsfactory.routing.route_single."""
    src_dir = REPO_ROOT / "src"
    if str(src_dir) not in sys.path:
        sys.path.insert(0, str(src_dir))

    import gdsfactory as gf
    import networkx as nx
    from shapely.geometry import LineString, box

    from router3d.database.schematic import CustomSchematic

    t_wall0 = time.perf_counter()
    cirdb = CustomSchematic(str(bench_yml), pdk=None)
    cirdb.load_gp()

    cs = gf.cross_section.strip(width=0.5, layer=(1, 0), radius=5.0)
    kcl = getattr(cirdb.layout, "kcl", None)
    dbu = float(getattr(kcl, "dbu", 0.001)) if kcl is not None else 0.001

    net_lines: dict[str, LineString] = {}
    net_wl: dict[str, float] = {}
    net_bend: dict[str, float] = {}
    failed_nets = 0

    t_route0 = time.perf_counter()
    for net_name, net in cirdb.dbNets.items():
        p1 = net.NetPort1.gf_port
        p2 = net.NetPort2.gf_port
        c1 = tuple(float(v) for v in p1.dcenter)
        c2 = tuple(float(v) for v in p2.dcenter)
        euclid = math.hypot(c2[0] - c1[0], c2[1] - c1[1])

        try:
            route = gf.routing.route_single(
                cirdb.layout,
                port1=p1,
                port2=p2,
                cross_section=cs,
            )
            pts = _extract_backbone_um(route.backbone, c1, dbu)
            line = LineString(pts) if len(pts) >= 2 else LineString([c1, c2])
            raw_len = float(getattr(route, "length", 0.0))
            if raw_len > 0.0:
                scaled_len = raw_len * dbu
                wl_um = scaled_len if scaled_len >= 0.5 * euclid else raw_len
            else:
                wl_um = float(line.length)
            bend_deg = _polyline_bend_deg(pts)
            net_lines[net_name] = line
            net_wl[net_name] = wl_um
            net_bend[net_name] = bend_deg
        except Exception as exc:
            failed_nets += 1
            print(f"[GDSFactory WARNING] Failed to route {net_name}: {exc}", flush=True)
            net_wl[net_name] = 0.0
            net_bend[net_name] = 0.0

    route_time_s = time.perf_counter() - t_route0

    # Trimmed lines prevent adjacent port abutments from counting as crossings.
    trimmed_lines = {name: _trim_endpoints(line) for name, line in net_lines.items()}
    routed_names = list(net_lines.keys())
    crossings_per_net = {name: 0 for name in cirdb.dbNets}
    unique_crossings = 0
    wg_overlaps = 0

    for i in range(len(routed_names)):
        n1 = routed_names[i]
        l1 = trimmed_lines[n1]
        for j in range(i + 1, len(routed_names)):
            n2 = routed_names[j]
            l2 = trimmed_lines[n2]
            if not l1.bounds or not l2.bounds:
                continue
            pts, lines = _classify_intersection(l1.intersection(l2))
            if pts > 0:
                unique_crossings += pts
                crossings_per_net[n1] += pts
                crossings_per_net[n2] += pts
            wg_overlaps += lines

    # Check waveguide overlaps against non-endpoint component blockages.
    blk_boxes: dict[str, Any] = {}
    for inst_name, blk in cirdb.initBlk.items():
        lx, ly, hx, hy = blk.bbox
        if hx - lx > 1.0 and hy - ly > 1.0:
            blk_boxes[inst_name] = box(lx + 0.5, ly + 0.5, hx - 0.5, hy - 0.5)

    device_overlaps = 0
    for net_name, line in trimmed_lines.items():
        net = cirdb.dbNets[net_name]
        src_inst = net.NetPort1.instanceName
        dst_inst = net.NetPort2.instanceName
        for inst_name, blk_box in blk_boxes.items():
            if inst_name == src_inst or inst_name == dst_inst:
                continue
            if line.intersects(blk_box):
                device_overlaps += 1
                break

    # Compute insertion loss and critical path on the circuit DAG.
    prop_loss = 1.5e-4
    bend_loss = 0.03 / 90.0
    cross_loss = 0.18
    for net_name, net in cirdb.dbNets.items():
        inst = net.NetPort1.instanceName
        device_loss = float(cirdb.device_loss.get(inst, 0.0))
        output_node = net.NetPort2.idBlk
        if cirdb._netlist_graph.out_degree(output_node) == 0:
            output_inst = net.NetPort2.instanceName
            device_loss += float(cirdb.device_loss.get(output_inst, 0.0))

        il = (
            net_wl[net_name] * prop_loss
            + net_bend[net_name] * bend_loss
            + crossings_per_net[net_name] * cross_loss
            + device_loss
        )
        cirdb._netlist_graph.add_edge(
            net.NetPort1.idBlk,
            net.NetPort2.idBlk,
            weight=il,
            label=net_name,
        )

    crit_wl = 0.0
    crit_crossings = 0
    max_il = 0.0
    try:
        crit_nodes = nx.dag_longest_path(cirdb._netlist_graph)
        max_il = float(nx.dag_longest_path_length(cirdb._netlist_graph))
        for k in range(len(crit_nodes) - 1):
            edge = cirdb._netlist_graph[crit_nodes[k]][crit_nodes[k + 1]]
            ename = edge["label"]
            crit_wl += net_wl.get(ename, 0.0)
            crit_crossings += crossings_per_net.get(ename, 0)
    except Exception as exc:
        print(f"[GDSFactory WARNING] Critical path failed: {exc}", flush=True)

    out_gds.parent.mkdir(parents=True, exist_ok=True)
    cirdb.layout.write_gds(str(out_gds))
    total_time_s = time.perf_counter() - t_wall0

    drv = unique_crossings + wg_overlaps + device_overlaps
    status = "OK" if failed_nets == 0 else "PARTIAL"
    num_nets = len(cirdb.dbNets)
    routed_count = num_nets - failed_nets

    result = {
        "benchmark": bench_yml.parent.name,
        "method": "gdsfactory",
        "status": status,
        "num_nets": num_nets,
        "routed_nets": routed_count,
        "total_wl_um": round(sum(net_wl.values()), 3),
        "total_crossings": unique_crossings,
        "total_vias": 0,
        "total_bend_deg": round(sum(net_bend.values()), 1),
        "crit_wl_um": round(crit_wl, 3),
        "crit_crossings": crit_crossings,
        "crit_vias": 0,
        "max_il_db": round(max_il, 3),
        "drv": drv,
        "wg_overlaps": wg_overlaps,
        "device_overlaps": device_overlaps,
        "route_time_s": round(route_time_s, 3),
        "total_time_s": round(total_time_s, 3),
        "gds_path": str(out_gds),
        "log_path": "",
    }
    out_json.write_text(json.dumps(result, indent=2))
    print(
        f"GDSFactory 2D [{result['benchmark']}]: nets={routed_count}/{num_nets}, "
        f"WL={result['total_wl_um']:.2f} um, crossings={unique_crossings}, "
        f"wg_overlaps={wg_overlaps}, dev_overlaps={device_overlaps}, "
        f"Max IL={max_il:.3f} dB, time={route_time_s:.3f} s",
        flush=True,
    )
    return 0 if failed_nets == 0 else 1


def parse_router_log(log_text: str, returncode: int) -> dict[str, Any]:
    """Extract per-net totals, critical path metrics, and timing from router stdout."""
    num_nets = None
    stats_match = BENCH_STATS_RE.search(log_text)
    if stats_match:
        num_nets = int(stats_match.group(2))

    net_matches = PER_NET_RE.findall(log_text)
    routed_nets = len(net_matches)
    total_wl = sum(float(m[1]) for m in net_matches)
    total_bend = sum(float(m[2]) for m in net_matches)
    # Crossing counters increment both intersecting nets, so unique crossings = sum // 2.
    total_crossings = sum(int(m[3]) for m in net_matches) // 2
    total_vias = sum(int(m[4]) if m[4] else 0 for m in net_matches)
    total_net_drv = sum(int(m[6]) for m in net_matches)

    crit_wl = None
    crit_crossings = None
    crit_vias = 0
    max_il = None
    drv = total_net_drv if net_matches else None

    crit_match = CRIT_PATH_RE.search(log_text)
    if crit_match:
        crit_wl = float(crit_match.group(1))
        crit_crossings = int(crit_match.group(2))
        crit_vias = int(crit_match.group(3)) if crit_match.group(3) else 0
        max_il = float(crit_match.group(4))
        drv = int(crit_match.group(5))
    else:
        noc_match = CRIT_NOC_RE.search(log_text)
        if noc_match:
            max_il = float(noc_match.group(1))
            crit_crossings = int(noc_match.group(2))
            crit_wl = float(noc_match.group(3))
            drv = int(noc_match.group(4))

    route_time = None
    time_match = ROUTE_TIME_RE.search(log_text)
    if time_match:
        route_time = float(time_match.group(1))

    has_crit = crit_match is not None or CRIT_NOC_RE.search(log_text) is not None
    if returncode == 0 and routed_nets > 0 and has_crit:
        status = "OK"
    elif routed_nets > 0:
        status = "PARTIAL"
    else:
        status = "FAILED"

    return {
        "status": status,
        "num_nets": num_nets,
        "routed_nets": routed_nets if net_matches else None,
        "total_wl_um": round(total_wl, 3) if net_matches else None,
        "total_crossings": total_crossings if net_matches else None,
        "total_vias": total_vias if net_matches else None,
        "total_bend_deg": round(total_bend, 1) if net_matches else None,
        "crit_wl_um": round(crit_wl, 3) if crit_wl is not None else None,
        "crit_crossings": crit_crossings,
        "crit_vias": crit_vias if has_crit else None,
        "max_il_db": round(max_il, 3) if max_il is not None else None,
        "drv": drv,
        "wg_overlaps": 0 if status == "OK" else None,
        "device_overlaps": 0 if status == "OK" else None,
        "route_time_s": round(route_time, 3) if route_time is not None else None,
    }


def _run_subprocess(
    cmd: list[str],
    cwd: Path,
    log_path: Path,
    timeout: int | None,
) -> tuple[int, float, bool, str]:
    """Execute a subprocess with combined log capture and optional timeout."""
    log_path.parent.mkdir(parents=True, exist_ok=True)
    effective_timeout = None if timeout is None or timeout <= 0 else timeout
    t0 = time.perf_counter()
    timed_out = False
    output = ""
    returncode = -1
    try:
        proc = subprocess.run(
            cmd,
            cwd=str(cwd),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=effective_timeout,
            check=False,
        )
        returncode = proc.returncode
        output = proc.stdout or ""
    except subprocess.TimeoutExpired as exc:
        timed_out = True
        partial = exc.stdout or ""
        if isinstance(partial, bytes):
            partial = partial.decode("utf-8", errors="replace")
        output = partial + f"\n[TIMEOUT] Process exceeded {timeout}s limit.\n"

    elapsed = round(time.perf_counter() - t0, 3)
    log_path.write_text(output)
    return returncode, elapsed, timed_out, output


def _prepare_benchmark_yml(bench_name: str, bench_yml: Path, out_dir: Path) -> Path:
    """Sanitize null schematic_placements fields (dx/dy/mirror) without touching external/."""
    text = bench_yml.read_text()
    marker = "\nschematic_placements:"
    idx = text.find(marker)
    if idx == -1 and text.startswith("schematic_placements:"):
        idx = 0
        marker = "schematic_placements:"
    if idx == -1:
        return bench_yml

    block_start = idx + len(marker)
    next_top = re.search(r"\n[A-Za-z_][A-Za-z0-9_]*:", text[block_start:])
    block_end = block_start + next_top.start() if next_top else len(text)
    block = text[block_start:block_end]

    if "dx: null" not in block and "dy: null" not in block and "mirror: null" not in block:
        return bench_yml

    sanitized_block = (
        block.replace("dx: null", "dx: 0")
        .replace("dy: null", "dy: 0")
        .replace("mirror: null", "mirror: false")
    )
    sanitized_path = (out_dir / "sanitized" / f"{bench_name}.yml").resolve()
    sanitized_path.parent.mkdir(parents=True, exist_ok=True)
    sanitized_path.write_text(text[:block_start] + sanitized_block + text[block_end:])
    return sanitized_path


def _attach_post_layout_metrics(
    row: dict[str, Any], gds_path: Path, benchmark_yml: Path | None
) -> None:
    """Run independent KLayout DRC + physical loss extraction on an exported GDS."""
    if row.get("status") != "OK" or not gds_path.exists():
        return
    try:
        scripts_dir = str(Path(__file__).resolve().parent)
        if scripts_dir not in sys.path:
            sys.path.insert(0, scripts_dir)
        from post_layout_verify import verify_gds

        v = verify_gds(gds_path, benchmark_yml)
        if not v.get("error"):
            row["post_drc_total"] = v["drc_total"]
            row["post_sin_overlaps"] = v["drc_sin_overlaps"]
            row["post_via_disc"] = v["drc_via_disconnected"]
            row["post_gds_wl_um"] = v["gds_total_wl_um"]
            row["post_sin_wl_um"] = v["gds_sin_wl_um"]
            row["post_sim_max_il_db"] = v["sim_max_il_db"]
    except Exception as exc:
        print(f"[POST-VERIFY WARN] {gds_path.name}: {exc}", flush=True)


def run_single(
    bench_name: str,
    bench_yml: Path,
    method: str,
    out_dir: Path,
    timeout: int | None,
) -> dict[str, Any]:
    """Run one (benchmark, method) pair and return a normalized result dict."""
    effective_yml = _prepare_benchmark_yml(bench_name, bench_yml, out_dir)
    gds_path = (out_dir / "gds" / f"{bench_name}_{method}.gds").resolve()
    log_path = (out_dir / "logs" / f"{bench_name}_{method}.log").resolve()
    gds_path.parent.mkdir(parents=True, exist_ok=True)
    log_path.parent.mkdir(parents=True, exist_ok=True)

    if method == "gdsfactory":
        json_path = out_dir / "logs" / f"{bench_name}_{method}.json"
        cmd = [
            sys.executable,
            "-u",
            str(Path(__file__).resolve()),
            "--worker-gdsfactory",
            str(effective_yml.resolve()),
            str(gds_path),
            str(json_path.resolve()),
        ]
        rc, elapsed, timed_out, _ = _run_subprocess(cmd, REPO_ROOT, log_path, timeout)
        if timed_out:
            return _empty_row(bench_name, method, "TIMEOUT", elapsed, gds_path, log_path)
        if json_path.exists():
            row = json.loads(json_path.read_text())
            row["benchmark"] = bench_name
            row["log_path"] = str(log_path)
            _attach_post_layout_metrics(row, gds_path, bench_yml)
            return row
        return _empty_row(
            bench_name,
            method,
            "FAILED" if rc != 0 else "ERROR",
            elapsed,
            gds_path,
            log_path,
        )

    if method == "lidar2d":
        cmd = [
            sys.executable,
            "-u",
            str(LIDAR_SCRIPT),
            f"--benchmark={effective_yml.resolve()}",
            f"--config={LIDAR_CONFIG.resolve()}",
            f"--run.output_layout_gds_path={gds_path}",
            "--il_cross=0.18",
        ]
        cwd = LIDAR_CWD
    elif method == "router3d":
        cmd = [
            sys.executable,
            "-u",
            str(ROUTER3D_SCRIPT),
            f"--benchmark={effective_yml.resolve()}",
            f"--config={ROUTER3D_CONFIG.resolve()}",
            f"--run.output_layout_gds_path={gds_path}",
        ]
        cwd = REPO_ROOT
    else:
        raise ValueError(f"Unknown method: {method}")

    rc, elapsed, timed_out, output = _run_subprocess(cmd, cwd, log_path, timeout)
    parsed = parse_router_log(output, rc)
    if timed_out:
        parsed["status"] = "TIMEOUT"

    row = _empty_row(bench_name, method, parsed["status"], elapsed, gds_path, log_path)
    row.update(parsed)
    _attach_post_layout_metrics(row, gds_path, bench_yml)
    return row


def _empty_row(
    benchmark: str,
    method: str,
    status: str,
    total_time_s: float,
    gds_path: Path,
    log_path: Path,
) -> dict[str, Any]:
    return {
        "benchmark": benchmark,
        "method": method,
        "status": status,
        "num_nets": None,
        "routed_nets": None,
        "total_wl_um": None,
        "total_crossings": None,
        "total_vias": None,
        "total_bend_deg": None,
        "crit_wl_um": None,
        "crit_crossings": None,
        "crit_vias": None,
        "max_il_db": None,
        "drv": None,
        "wg_overlaps": None,
        "device_overlaps": None,
        "post_drc_total": None,
        "post_sin_overlaps": None,
        "post_via_disc": None,
        "post_gds_wl_um": None,
        "post_sin_wl_um": None,
        "post_sim_max_il_db": None,
        "route_time_s": None,
        "total_time_s": total_time_s,
        "gds_path": str(gds_path),
        "log_path": str(log_path),
    }


def save_csv(rows: list[dict[str, Any]], csv_path: Path) -> None:
    """Persist benchmark comparison rows to CSV."""
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with open(csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row.get(k, "") for k in CSV_COLUMNS})


def load_existing_csv(csv_path: Path) -> dict[tuple[str, str], dict[str, Any]]:
    """Load existing CSV rows keyed by (benchmark, method) for --resume."""
    if not csv_path.exists():
        return {}
    existing: dict[tuple[str, str], dict[str, Any]] = {}
    int_cols = {
        "num_nets",
        "routed_nets",
        "total_crossings",
        "total_vias",
        "crit_crossings",
        "crit_vias",
        "drv",
        "wg_overlaps",
        "device_overlaps",
        "post_drc_total",
        "post_sin_overlaps",
        "post_via_disc",
    }
    float_cols = {
        "total_wl_um",
        "total_bend_deg",
        "crit_wl_um",
        "max_il_db",
        "post_gds_wl_um",
        "post_sin_wl_um",
        "post_sim_max_il_db",
        "route_time_s",
        "total_time_s",
    }
    with open(csv_path, "r", newline="") as f:
        reader = csv.DictReader(f)
        for raw in reader:
            row: dict[str, Any] = dict(raw)
            for c in int_cols:
                val = row.get(c, "")
                row[c] = int(float(val)) if val not in ("", None, "None") else None
            for c in float_cols:
                val = row.get(c, "")
                row[c] = float(val) if val not in ("", None, "None") else None
            existing[(row["benchmark"], row["method"])] = row
    return existing


def _fmt(val: Any, decimals: int = 2) -> str:
    if val is None or val == "":
        return "-"
    if isinstance(val, int):
        return f"{val}"
    if isinstance(val, float):
        return f"{val:.{decimals}f}"
    return str(val)


def write_markdown_summary(rows: list[dict[str, Any]], md_path: Path) -> str:
    """Generate a Markdown comparison table and delta summary."""
    by_pair = {(r["benchmark"], r["method"]): r for r in rows}
    benchmarks: list[str] = []
    for r in rows:
        if r["benchmark"] not in benchmarks:
            benchmarks.append(r["benchmark"])

    lines: list[str] = [
        "# Optical Router Benchmark Comparison",
        "",
        "Comparing **GDSFactory Naive 2D** (`route_single`, unbuffered crossings & no obstacle avoidance), "
        "**LiDAR 2D Baseline** (`comp_LiDAR.yml` with `--il_cross=0.18`), and "
        "**Our 3D Router** (`router3d_default.yml`: Si Layer 0 + SiN Layer 1 + adiabatic taper vias).",
        "",
        "> [!NOTE]",
        "> **Evaluation Methodology:** Both `lidar2d` and `router3d` are evaluated at `il_cross = 0.18 dB`. "
        "`lidar2d` prices Si bends at `0.01 dB/90°`, whereas `router3d` prices Si bends at `0.03 dB/90°` "
        "and SiN bends at `0.01 dB/90°` (with `0.15 dB/cm` SiN propagation vs `1.5 dB/cm` Si propagation "
        "and `0.08 dB` per adiabatic via). `gdsfactory` inserts no MMI crossing cells and does not avoid "
        "other components, so its `Crossings` and `Overlaps` reflect raw physical waveguide/device collisions. "
        "Legacy `mrr_weight_bank_*` YAMLs in `external/LiDAR` target GDSFactory 7 (`grating_coupler_elliptical_lumerical(layer=...)`) "
        "and are incompatible with `gdsfactory 8.26.1` across all 3 methods, so they are moved to optional benchmarks.",
        "",
        "## Results Table",
        "",
        "| Benchmark | Method | Status | Nets | Crossings | Vias | Total WL (um) | GDS WL (um) | Max IL (dB) | Sim Max IL (dB) | Router DRV | Post-Layout DRC | Route Time (s) |",
        "| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]

    for bench in benchmarks:
        for method in DEFAULT_METHODS:
            r = by_pair.get((bench, method))
            if r is None:
                continue
            nets_str = (
                f"{r['routed_nets']}/{r['num_nets']}"
                if r.get("routed_nets") is not None and r.get("num_nets") is not None
                else "-"
            )
            ov_str = f"{_fmt(r.get('drv'), 0)}"
            if method == "gdsfactory" and r.get("wg_overlaps") is not None:
                ov_str += f" ({r['wg_overlaps']}/{r['device_overlaps']})"
            lines.append(
                f"| `{bench}` | {METHOD_LABELS[method]} | {r['status']} | {nets_str} | "
                f"{_fmt(r.get('total_crossings'), 0)} | {_fmt(r.get('total_vias'), 0)} | "
                f"{_fmt(r.get('total_wl_um'), 1)} | {_fmt(r.get('post_gds_wl_um'), 1)} | "
                f"{_fmt(r.get('max_il_db'), 3)} | {_fmt(r.get('post_sim_max_il_db'), 3)} | "
                f"{ov_str} | {_fmt(r.get('post_drc_total'), 0)} | {_fmt(r.get('route_time_s'), 2)} |"
            )

    lines.extend(["", "## Key Deltas (3D Router vs. Baselines)", ""])
    for bench in benchmarks:
        r2 = by_pair.get((bench, "lidar2d"))
        r3 = by_pair.get((bench, "router3d"))
        rg = by_pair.get((bench, "gdsfactory"))
        bullets: list[str] = []

        if rg and rg["status"] in ("OK", "PARTIAL"):
            bullets.append(
                f"vs. GDSFactory 2D: {rg['total_crossings']} raw crossings, "
                f"{rg['wg_overlaps']} collinear waveguide overlaps, {rg['device_overlaps']} component collisions"
            )
        if r2 and r3 and r2["status"] == "OK" and r3["status"] == "OK":
            c2, c3 = r2["total_crossings"], r3["total_crossings"]
            if c2 and c2 > 0:
                red_pct = 100.0 * (c2 - c3) / c2
                bullets.append(f"Crossings vs. LiDAR 2D: {c2} -> {c3} ({red_pct:+.1f}%)")
            else:
                bullets.append(f"Crossings vs. LiDAR 2D: {c2} -> {c3}")

            il2, il3 = r2["max_il_db"], r3["max_il_db"]
            if il2 is not None and il3 is not None:
                bullets.append(f"Max IL: {il2:.3f} -> {il3:.3f} dB ({il3 - il2:+.3f} dB)")

            wl2, wl3 = r2["total_wl_um"], r3["total_wl_um"]
            if wl2 and wl3:
                wl_pct = 100.0 * (wl3 - wl2) / wl2
                bullets.append(f"Total WL: {wl2:.1f} -> {wl3:.1f} um ({wl_pct:+.1f}%)")

            t2, t3 = r2["route_time_s"], r3["route_time_s"]
            if t2 is not None and t3 is not None and t2 > 0:
                bullets.append(f"Route Time: {t2:.2f}s -> {t3:.2f}s ({t3/t2:.2f}x)")

            if r3.get("total_vias"):
                bullets.append(f"3D Vias placed: {r3['total_vias']}")

        if bullets:
            lines.append(f"- **`{bench}`**: " + "; ".join(bullets) + ".")

    md_text = "\n".join(lines) + "\n"
    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text(md_text)
    return md_text


def _draw_grouped_panel(
    ax: Any,
    benchmarks: list[str],
    by_pair: dict[tuple[str, str], dict[str, Any]],
    key: str,
    title: str,
    scale: float,
    fmt: str,
    *,
    use_log: bool = False,
) -> None:
    import numpy as np

    x = np.arange(len(benchmarks))
    width = 0.26
    max_val = 0.0
    min_pos = float("inf")
    for idx, method in enumerate(DEFAULT_METHODS):
        vals = []
        for b in benchmarks:
            raw = by_pair.get((b, method), {}).get(key)
            v = float(raw) * scale if raw is not None else 0.0
            vals.append(v)
            max_val = max(max_val, v)
            if v > 0:
                min_pos = min(min_pos, v)

        offset = (idx - 1) * width
        bars = ax.bar(
            x + offset,
            vals,
            width=width * 0.92,
            label=METHOD_LABELS[method],
            color=METHOD_COLORS[method],
            edgecolor="#222222",
            linewidth=0.5,
        )
        for bar, b in zip(bars, benchmarks):
            raw = by_pair.get((b, method), {}).get(key)
            if raw is None:
                continue
            h = bar.get_height()
            ax.annotate(
                fmt.format(h),
                xy=(bar.get_x() + bar.get_width() / 2.0, h),
                xytext=(0, 3),
                textcoords="offset points",
                ha="center",
                va="bottom",
                fontsize=7.5,
                rotation=0,
            )

    ax.set_title(title, fontsize=11.5, fontweight="bold", pad=10)
    ax.set_xticks(x)
    ax.set_xticklabels(benchmarks, rotation=22, ha="right", fontsize=9)
    ax.grid(axis="y", linestyle="--", alpha=0.35)
    ax.set_axisbelow(True)
    if use_log and max_val > 0 and min_pos < float("inf") and max_val / min_pos > 30:
        ax.set_yscale("log")
        ax.set_ylim(max(0.1, min_pos * 0.4), max_val * 2.5)
    elif max_val > 0:
        ax.set_ylim(0, max_val * 1.20)


def _draw_il_verification_panel(
    ax: Any,
    benchmarks: list[str],
    by_pair: dict[tuple[str, str], dict[str, Any]],
) -> None:
    """Compare Router-Reported Max IL vs. Independent Post-Layout GDS Simulated Max IL."""
    import numpy as np

    valid_b = [
        b
        for b in benchmarks
        if by_pair.get((b, "router3d"), {}).get("post_sim_max_il_db") is not None
        or by_pair.get((b, "lidar2d"), {}).get("post_sim_max_il_db") is not None
    ]
    if not valid_b:
        ax.set_title("Router vs. Post-Layout Sim Max IL (dB)", fontsize=11.5, fontweight="bold")
        ax.text(0.5, 0.5, "No post-layout IL data", ha="center", va="center")
        return

    x = np.arange(len(valid_b))
    width = 0.20
    series = [
        ("lidar2d", "max_il_db", "LiDAR 2D (Router)", "#4A7C9B", ""),
        ("lidar2d", "post_sim_max_il_db", "LiDAR 2D (GDS Sim)", "#9AC1D8", "//"),
        ("router3d", "max_il_db", "3D Router (Router)", "#2E8B57", ""),
        ("router3d", "post_sim_max_il_db", "3D Router (GDS Sim)", "#8FD1AA", "//"),
    ]
    max_val = 0.0
    for idx, (method, key, label, color, hatch) in enumerate(series):
        vals = []
        for b in valid_b:
            raw = by_pair.get((b, method), {}).get(key)
            v = float(raw) if raw is not None else 0.0
            vals.append(v)
            max_val = max(max_val, v)
        offset = (idx - 1.5) * width
        bars = ax.bar(
            x + offset,
            vals,
            width=width * 0.92,
            label=label,
            color=color,
            hatch=hatch,
            edgecolor="#222222",
            linewidth=0.5,
        )
        for bar, b in zip(bars, valid_b):
            raw = by_pair.get((b, method), {}).get(key)
            if raw is None:
                continue
            h = bar.get_height()
            ax.annotate(
                f"{h:.1f}",
                xy=(bar.get_x() + bar.get_width() / 2.0, h),
                xytext=(0, 3),
                textcoords="offset points",
                ha="center",
                va="bottom",
                fontsize=7.0,
            )

    ax.set_title(
        "Physical Accuracy: Router vs. Post-Layout Sim Max IL (dB)",
        fontsize=11.0,
        fontweight="bold",
        pad=10,
    )
    ax.set_xticks(x)
    ax.set_xticklabels(valid_b, rotation=22, ha="right", fontsize=9)
    ax.grid(axis="y", linestyle="--", alpha=0.35)
    ax.set_axisbelow(True)
    ax.legend(fontsize=7.5, loc="upper left", framealpha=0.9)
    if max_val > 0:
        ax.set_ylim(0, max_val * 1.24)


def generate_plots(rows: list[dict[str, Any]], plot_path: Path) -> bool:
    """Create a 2x3 combined comparison chart plus individual PNGs per metric."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    by_pair = {(r["benchmark"], r["method"]): r for r in rows}
    benchmarks: list[str] = []
    for r in rows:
        b = r["benchmark"]
        if b in benchmarks:
            continue
        ok_count = sum(
            1
            for m in DEFAULT_METHODS
            if by_pair.get((b, m), {}).get("status") in ("OK", "PARTIAL")
        )
        if ok_count >= 2:
            benchmarks.append(b)

    if not benchmarks:
        return False

    grouped_specs = [
        ("crossings", "total_crossings", "Unique Waveguide Crossings", 1.0, "{:.0f}", False),
        ("max_il_db", "max_il_db", "Critical-Path Max Insertion Loss (dB)", 1.0, "{:.2f}", False),
        ("total_wl_mm", "total_wl_um", "Total Waveguide Length (mm)", 1e-3, "{:.1f}", False),
        ("route_time_s", "route_time_s", "Detailed Routing Runtime (s)", 1.0, "{:.1f}", True),
        ("post_drc", "post_drc_total", "Independent Post-Layout DRC Violations", 1.0, "{:.0f}", False),
    ]

    fig, axes = plt.subplots(2, 3, figsize=(19, 10.5))
    flat_axes = [axes[0, 0], axes[0, 1], axes[0, 2], axes[1, 0], axes[1, 1]]
    for ax, (_, key, title, scale, fmt, use_log) in zip(flat_axes, grouped_specs):
        _draw_grouped_panel(ax, benchmarks, by_pair, key, title, scale, fmt, use_log=use_log)
    _draw_il_verification_panel(axes[1, 2], benchmarks, by_pair)

    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(
        handles,
        labels,
        loc="upper center",
        ncol=3,
        frameon=True,
        fontsize=11.0,
        bbox_to_anchor=(0.5, 0.985),
    )
    fig.suptitle(
        "GDSFactory Naive 2D vs. LiDAR 2D vs. Our 3D Multi-Tier Optical Router",
        fontsize=14.0,
        fontweight="bold",
        y=0.945,
    )
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.92))
    plot_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(plot_path), dpi=180)
    plt.close(fig)

    # Save each chart individually for flexible presentation/report inclusion
    indiv_dir = plot_path.parent / "plots"
    indiv_dir.mkdir(parents=True, exist_ok=True)
    for slug, key, title, scale, fmt, use_log in grouped_specs:
        sfig, sax = plt.subplots(figsize=(7.5, 5.2))
        _draw_grouped_panel(sax, benchmarks, by_pair, key, title, scale, fmt, use_log=use_log)
        sax.legend(loc="upper left", fontsize=9.0, framealpha=0.9)
        sfig.tight_layout()
        sfig.savefig(str(indiv_dir / f"{slug}.png"), dpi=200)
        plt.close(sfig)

    vfig, vax = plt.subplots(figsize=(8.0, 5.2))
    _draw_il_verification_panel(vax, benchmarks, by_pair)
    vfig.tight_layout()
    vfig.savefig(str(indiv_dir / "il_verification.png"), dpi=200)
    plt.close(vfig)
    return True


def _print_console_table(rows: list[dict[str, Any]]) -> None:
    header = (
        f"{'Benchmark':<21} {'Method':<11} {'Status':<7} {'Nets':<8} "
        f"{'Cross':>5} {'Vias':>4} {'WL(um)':>10} {'GDS_WL':>10} "
        f"{'MaxIL':>7} {'SimIL':>7} {'DRV':>5} {'PostDRC':>7} {'Time(s)':>8}"
    )
    print("\n" + "=" * len(header))
    print(header)
    print("-" * len(header))
    for r in rows:
        nets_str = (
            f"{r['routed_nets']}/{r['num_nets']}"
            if r.get("routed_nets") is not None and r.get("num_nets") is not None
            else "-"
        )
        print(
            f"{r['benchmark']:<21} {r['method']:<11} {r['status']:<7} {nets_str:<8} "
            f"{_fmt(r.get('total_crossings'), 0):>5} {_fmt(r.get('total_vias'), 0):>4} "
            f"{_fmt(r.get('total_wl_um'), 1):>10} {_fmt(r.get('post_gds_wl_um'), 1):>10} "
            f"{_fmt(r.get('max_il_db'), 3):>7} {_fmt(r.get('post_sim_max_il_db'), 3):>7} "
            f"{_fmt(r.get('drv'), 0):>5} {_fmt(r.get('post_drc_total'), 0):>7} "
            f"{_fmt(r.get('route_time_s'), 2):>8}"
        )
    print("=" * len(header) + "\n", flush=True)


def _verify_gds_files(gds_paths: list[Path]) -> int:
    """Run independent KLayout DRC and physical loss verification on GDS files."""
    scripts_dir = str(Path(__file__).resolve().parent)
    if scripts_dir not in sys.path:
        sys.path.insert(0, scripts_dir)
    from post_layout_verify import verify_gds

    exit_code = 0
    for gds_path in gds_paths:
        bench_yml = None
        for bname, byml in ALL_BENCHMARKS.items():
            if gds_path.name.startswith(f"{bname}_"):
                bench_yml = byml
                break
        res = verify_gds(gds_path, bench_yml)
        if res.get("error"):
            print(f"[VERIFY ERROR] {res['error']}", flush=True)
            exit_code = 1
            continue
        sim_il = (
            f"{res['sim_max_il_db']:.3f} dB"
            if res["sim_max_il_db"] is not None
            else "n/a"
        )
        print(
            f"[VERIFY] {res['gds_file']}: "
            f"PostDRC={res['drc_total']} "
            f"(Si_sp={res['drc_si_min_space']}, SiN_sp={res['drc_sin_min_space']}, "
            f"SiN_ov={res['drc_sin_overlaps']}, dev_col={res['drc_wg_dev_collisions']}, "
            f"via_disc={res['drc_via_disconnected']}) | "
            f"GDS_WL={res['gds_total_wl_um']:.1f} um "
            f"(Si={res['gds_si_wl_um']:.1f}, SiN={res['gds_sin_wl_um']:.1f}), "
            f"vias={res['gds_vias']}, cross={res['gds_crossings']}, "
            f"Sim_MaxIL={sim_il}",
            flush=True,
        )
        if res["drc_sin_overlaps"] > 0 or res["drc_via_disconnected"] > 0:
            exit_code = 1
    return exit_code


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Compare GDSFactory 2D, LiDAR 2D, and 3D Router across benchmarks."
    )
    parser.add_argument(
        "--suite",
        choices=["core", "all"],
        default="all",
        help="Benchmark suite to run when --benchmarks is not specified.",
    )
    parser.add_argument(
        "--benchmarks",
        nargs="+",
        choices=list(ALL_BENCHMARKS.keys()),
        help="Explicit list of benchmark names to run (overrides --suite).",
    )
    parser.add_argument(
        "--methods",
        nargs="+",
        choices=DEFAULT_METHODS,
        default=DEFAULT_METHODS,
        help="Routing methods to evaluate.",
    )
    parser.add_argument(
        "--timeout",
        type=int,
        default=300,
        help="Timeout in seconds per (benchmark, method) run (<= 0 disables timeout).",
    )
    parser.add_argument(
        "--no-timeout",
        action="store_true",
        help="Disable per-run timeout completely (equivalent to --timeout 0).",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=REPO_ROOT / "output" / "benchmarks",
        help="Output directory for CSV, Markdown, plots, GDS, and logs.",
    )
    parser.add_argument(
        "--resume",
        action="store_true",
        help="Skip (benchmark, method) pairs already marked OK in comparison_results.csv.",
    )
    parser.add_argument(
        "--worker-gdsfactory",
        nargs=3,
        metavar=("BENCH_YML", "OUT_GDS", "OUT_JSON"),
        help=argparse.SUPPRESS,
    )
    parser.add_argument(
        "--verify-gds",
        nargs="+",
        type=Path,
        metavar="GDS_PATH",
        help="Inspect routed GDS files for DRC violations and physical loss.",
    )
    parser.add_argument(
        "--plots-only",
        action="store_true",
        help="Regenerate Markdown summary and combined/individual plots from existing CSV.",
    )
    parser.add_argument(
        "--reverify",
        action="store_true",
        help="Re-run independent post-layout GDS verification on all OK rows in CSV.",
    )
    args = parser.parse_args()

    if args.verify_gds:
        sys.exit(_verify_gds_files([p.resolve() for p in args.verify_gds]))

    if args.worker_gdsfactory:
        bench_yml, out_gds, out_json = (Path(p) for p in args.worker_gdsfactory)
        sys.exit(_run_gdsfactory_worker(bench_yml, out_gds, out_json))

    out_dir = args.out_dir.resolve()
    csv_path = out_dir / "comparison_results.csv"
    md_path = out_dir / "comparison_summary.md"
    plot_path = out_dir / "comparison_plots.png"

    selected_names = (
        args.benchmarks
        if args.benchmarks
        else list((CORE_BENCHMARKS if args.suite == "core" else {**CORE_BENCHMARKS, **LARGE_BENCHMARKS}).keys())
    )

    existing = load_existing_csv(csv_path) if (args.resume or args.plots_only or args.reverify) else {}
    results_map: dict[tuple[str, str], dict[str, Any]] = dict(existing)

    def _ordered_rows() -> list[dict[str, Any]]:
        ordered: list[dict[str, Any]] = []
        seen: set[tuple[str, str]] = set()
        for bname in ALL_BENCHMARKS:
            for m in DEFAULT_METHODS:
                key = (bname, m)
                if key in results_map:
                    ordered.append(results_map[key])
                    seen.add(key)
        for key, row in results_map.items():
            if key not in seen:
                ordered.append(row)
        return ordered

    if args.plots_only or args.reverify:
        if args.reverify:
            for (bname, _method), row in results_map.items():
                if row.get("status") == "OK" and row.get("gds_path"):
                    _attach_post_layout_metrics(
                        row, Path(row["gds_path"]), ALL_BENCHMARKS.get(bname)
                    )
        final_rows = _ordered_rows()
        save_csv(final_rows, csv_path)
        write_markdown_summary(final_rows, md_path)
        generate_plots(final_rows, plot_path)
        _print_console_table(final_rows)
        print(f"Saved CSV:        {csv_path}")
        print(f"Saved Summary:    {md_path}")
        print(f"Saved Plots:      {plot_path}")
        print(f"Individual Plots: {plot_path.parent / 'plots'}")
        return

    effective_timeout = None if args.no_timeout or args.timeout <= 0 else args.timeout
    timeout_label = f"{effective_timeout}s" if effective_timeout is not None else "none"

    for bench_name in selected_names:
        bench_yml = ALL_BENCHMARKS[bench_name]
        for method in args.methods:
            key = (bench_name, method)
            if args.resume and key in existing and existing[key].get("status") == "OK":
                row = results_map[key]
                if row.get("post_drc_total") is None and row.get("gds_path"):
                    _attach_post_layout_metrics(row, Path(row["gds_path"]), bench_yml)
                print(f"[SKIP] {bench_name} / {method} already OK in {csv_path}", flush=True)
                continue

            print(f"[RUN ] {bench_name} / {method} (timeout={timeout_label})...", flush=True)
            row = run_single(bench_name, bench_yml, method, out_dir, effective_timeout)
            results_map[key] = row
            print(
                f"[DONE] {bench_name} / {method} -> status={row['status']}, "
                f"crossings={row.get('total_crossings')}, vias={row.get('total_vias')}, "
                f"max_il={row.get('max_il_db')}, sim_il={row.get('post_sim_max_il_db')}, "
                f"post_drc={row.get('post_drc_total')}, time={row.get('route_time_s')}s "
                f"(wall {row.get('total_time_s')}s)",
                flush=True,
            )

            ordered = _ordered_rows()
            save_csv(ordered, csv_path)
            write_markdown_summary(ordered, md_path)

    final_rows = _ordered_rows()
    save_csv(final_rows, csv_path)
    write_markdown_summary(final_rows, md_path)
    generate_plots(final_rows, plot_path)
    _print_console_table(final_rows)
    print(f"Saved CSV:     {csv_path}")
    print(f"Saved Summary: {md_path}")
    print(f"Saved Plots:   {plot_path}")


if __name__ == "__main__":
    main()
