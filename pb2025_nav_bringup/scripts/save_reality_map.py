#!/usr/bin/env python3
"""[2027-01-02] Save a 2D reality map into map/reality/<world>/ with complete relocalization templates.

Usage:
    ros2 run pb2025_nav_bringup save_reality_map.py <world>

Creates / updates:
    map/reality/<world>/
      ├── <world>.pgm                  (from nav2_map_server map_saver_cli)
      ├── <world>.yaml                 (from nav2_map_server map_saver_cli)
      ├── <world>.semantics.yaml       (red/blue spawns + semantic_points template)
      └── <world>.starting_zones.json  (red/blue starting zone polygons clamped to map bounds)
and immediately syncs install/ symlinks so `world:=<world>` works without manual rebuild.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import yaml

try:
    from ament_index_python.packages import get_package_share_directory
except Exception:
    get_package_share_directory = None


def _validate_world_name(world: str) -> str:
    name = world.strip()
    if not name or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", name):
        raise ValueError(
            f"Invalid world name '{world}'. Use letters, digits, '_', '-', '.' (no slashes or spaces)."
        )
    if name in (".", "..") or ".." in name:
        raise ValueError(f"Invalid world name '{world}'.")
    return name


def _read_pgm_size(pgm_path: Path) -> tuple[int, int]:
    tokens: list[bytes] = []
    with pgm_path.open("rb") as fh:
        while len(tokens) < 3:
            line = fh.readline()
            if not line:
                break
            line = line.split(b"#", 1)[0].strip()
            if not line:
                continue
            tokens.extend(line.split())
    if len(tokens) < 3 or tokens[0] not in (b"P5", b"P2"):
        raise ValueError(f"Unsupported or invalid PGM header: {pgm_path}")
    return int(tokens[1]), int(tokens[2])


def _compute_map_bounds(map_yaml_path: Path) -> tuple[float, float, float, float] | None:
    """Return (min_x, max_x, min_y, max_y) in meters from <world>.yaml + image."""
    if not map_yaml_path.is_file():
        return None
    data = yaml.safe_load(map_yaml_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        return None
    resolution = float(data["resolution"])
    origin = data["origin"]
    ox, oy = float(origin[0]), float(origin[1])
    img_path = Path(str(data["image"]))
    if not img_path.is_absolute():
        img_path = map_yaml_path.parent / img_path
    if not img_path.is_file():
        return None
    width, height = _read_pgm_size(img_path)
    return ox, ox + width * resolution, oy, oy + height * resolution


def _build_zone_box(
    center_x: float,
    center_y: float,
    half_x: float,
    half_y: float,
    bounds: tuple[float, float, float, float] | None,
) -> tuple[float, float, float, float, list[list[float]]]:
    """Return (cx, cy, hx, hy, polygon_outer_m) clamped inside map bounds."""
    cx, cy = center_x, center_y
    x0, x1 = cx - half_x, cx + half_x
    y0, y1 = cy - half_y, cy + half_y

    if bounds is not None:
        b_min_x, b_max_x, b_min_y, b_max_y = bounds
        margin = 0.05
        lo_x = b_min_x + margin
        hi_x = b_max_x - margin
        lo_y = b_min_y + margin
        hi_y = b_max_y - margin
        if hi_x > lo_x and hi_y > lo_y:
            if not (lo_x <= cx <= hi_x):
                cx = 0.5 * (lo_x + hi_x)
            if not (lo_y <= cy <= hi_y):
                cy = 0.5 * (lo_y + hi_y)
            x0 = max(lo_x, cx - half_x)
            x1 = min(hi_x, cx + half_x)
            y0 = max(lo_y, cy - half_y)
            y1 = min(hi_y, cy + half_y)

    r = lambda v: round(float(v), 3)
    x0, x1, y0, y1 = r(x0), r(x1), r(y0), r(y1)
    cx_out = r(0.5 * (x0 + x1))
    cy_out = r(0.5 * (y0 + y1))
    hx_out = r(max(0.1, 0.5 * (x1 - x0)))
    hy_out = r(max(0.1, 0.5 * (y1 - y0)))
    outer_m = [
        [x0, y0],
        [x1, y0],
        [x1, y1],
        [x0, y1],
    ]
    return cx_out, cy_out, hx_out, hy_out, outer_m


def _render_semantics_yaml(
    world: str,
    default_team: str,
    cx: float,
    cy: float,
    hx: float,
    hy: float,
) -> str:
    return (
        f"# Per-map semantic spawn & relocalization configuration for {world}\n"
        f"# Automatically loaded when launching rm_navigation_reality_launch.py with world:={world}\n"
        f"map_id: {world}\n"
        f"default_team: {default_team}\n"
        f"spawns:\n"
        f"  blue:\n"
        f"    # TODO: 确认/填写蓝方初始位置 (x, y, yaw)\n"
        f"    x: {cx}\n"
        f"    y: {cy}\n"
        f"    yaw: 0.0\n"
        f"    zone_half_x: {hx}\n"
        f"    zone_half_y: {hy}\n"
        f"  red:\n"
        f"    # TODO: 确认/填写红方初始位置 (x, y, yaw)\n"
        f"    x: {cx}\n"
        f"    y: {cy}\n"
        f"    yaw: 0.0\n"
        f"    zone_half_x: {hx}\n"
        f"    zone_half_y: {hy}\n"
        f"starting_zones_file: {world}.starting_zones.json\n"
        f"semantic_points:\n"
        f"  mapping_origin: {{x: {cx}, y: {cy}, yaw: 0.0}}\n"
    )


def _render_starting_zones_json(world: str, outer_m: list[list[float]]) -> str:
    payload = {
        "map_id": world,
        "zones": [
            {
                "side": "blue",
                "outer_m": outer_m,
                "holes_m": [],
            },
            {
                "side": "red",
                "outer_m": outer_m,
                "holes_m": [],
            },
        ],
    }
    return json.dumps(payload, indent=2) + "\n"


def _sync_install_symlinks(src_world_dir: Path, world: str) -> Path | None:
    if get_package_share_directory is None:
        return None
    try:
        share_dir = Path(get_package_share_directory("pb2025_nav_bringup"))
    except Exception:
        return None
    inst_world_dir = share_dir / "map" / "reality" / world
    if inst_world_dir.resolve() == src_world_dir.resolve():
        return inst_world_dir
    inst_world_dir.mkdir(parents=True, exist_ok=True)
    for src_file in sorted(src_world_dir.iterdir()):
        if not src_file.is_file():
            continue
        dst_link = inst_world_dir / src_file.name
        if dst_link.is_symlink():
            if os.readlink(dst_link) == str(src_file):
                continue
            dst_link.unlink()
        elif dst_link.exists():
            dst_link.unlink()
        dst_link.symlink_to(src_file)
    return inst_world_dir


def main(argv: list[str] | None = None) -> int:
    default_src_root = Path(__file__).resolve().parent.parent / "map" / "reality"

    parser = argparse.ArgumentParser(
        description="Save Nav2 2D map into map/reality/<world>/ with complete semantics & starting_zones templates."
    )
    parser.add_argument(
        "world",
        help="Map folder & file prefix name (e.g. field_20270102)",
    )
    parser.add_argument(
        "--default-team",
        choices=("blue", "red"),
        default="blue",
        help="Default team written to <world>.semantics.yaml (default: blue)",
    )
    parser.add_argument(
        "--zone-half-x",
        type=float,
        default=1.5,
        help="Initial starting-zone half width X in meters around mapping origin (default: 1.5)",
    )
    parser.add_argument(
        "--zone-half-y",
        type=float,
        default=1.5,
        help="Initial starting-zone half height Y in meters around mapping origin (default: 1.5)",
    )
    parser.add_argument(
        "--map-topic",
        default="",
        help="Optional map topic passed to map_saver_cli -t (default: map_saver_cli default 'map')",
    )
    parser.add_argument(
        "--overwrite-templates",
        action="store_true",
        help="Overwrite existing <world>.semantics.yaml and <world>.starting_zones.json",
    )
    parser.add_argument(
        "--skip-map-saver",
        action="store_true",
        help="Skip calling map_saver_cli (only generate missing templates & sync install symlinks for an existing map)",
    )
    parser.add_argument(
        "--no-install-sync",
        action="store_true",
        help="Do not auto-create symlinks inside install/pb2025_nav_bringup/share/...",
    )
    parser.add_argument(
        "--src-map-root",
        default=str(default_src_root),
        help=f"Source map/reality root directory (default: {default_src_root})",
    )
    args = parser.parse_args(argv)

    world = _validate_world_name(args.world)
    if args.zone_half_x <= 0.0 or args.zone_half_y <= 0.0:
        raise ValueError("zone-half-x and zone-half-y must be positive.")

    src_world_dir = Path(args.src_map_root).expanduser().resolve() / world
    src_world_dir.mkdir(parents=True, exist_ok=True)
    map_prefix = src_world_dir / world
    map_yaml = src_world_dir / f"{world}.yaml"
    map_pgm = src_world_dir / f"{world}.pgm"
    sem_yaml = src_world_dir / f"{world}.semantics.yaml"
    zones_json = src_world_dir / f"{world}.starting_zones.json"

    if not args.skip_map_saver:
        cmd = ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(map_prefix)]
        if args.map_topic.strip():
            cmd.extend(["-t", args.map_topic.strip()])
        print(f"[save_reality_map] Running: {' '.join(cmd)}")
        proc = subprocess.run(cmd)
        if proc.returncode != 0:
            print(
                f"[save_reality_map] ERROR: map_saver_cli exited with code {proc.returncode}",
                file=sys.stderr,
            )
            return proc.returncode

    if not map_yaml.is_file() or not map_pgm.is_file():
        print(
            f"[save_reality_map] ERROR: expected map files missing in {src_world_dir} "
            f"({map_yaml.name}, {map_pgm.name})",
            file=sys.stderr,
        )
        return 1

    bounds = _compute_map_bounds(map_yaml)
    cx, cy, hx, hy, outer_m = _build_zone_box(
        0.0, 0.0, args.zone_half_x, args.zone_half_y, bounds
    )

    if args.overwrite_templates or not sem_yaml.is_file():
        sem_yaml.write_text(
            _render_semantics_yaml(world, args.default_team, cx, cy, hx, hy),
            encoding="utf-8",
        )
        print(f"[save_reality_map] Wrote template: {sem_yaml}")
    else:
        print(f"[save_reality_map] Preserved existing: {sem_yaml}")

    if args.overwrite_templates or not zones_json.is_file():
        zones_json.write_text(
            _render_starting_zones_json(world, outer_m),
            encoding="utf-8",
        )
        print(f"[save_reality_map] Wrote template: {zones_json}")
    else:
        print(f"[save_reality_map] Preserved existing: {zones_json}")

    inst_dir = None
    if not args.no_install_sync:
        inst_dir = _sync_install_symlinks(src_world_dir, world)
        if inst_dir is not None:
            print(f"[save_reality_map] Synced install symlinks: {inst_dir}")

    print("\n[save_reality_map] Done! Generated map directory:")
    for fname in (map_pgm.name, map_yaml.name, sem_yaml.name, zones_json.name):
        print(f"  - {src_world_dir / fname}")
    if bounds is not None:
        print(
            f"  Map bounds: x=[{bounds[0]:.2f}, {bounds[1]:.2f}]m, "
            f"y=[{bounds[2]:.2f}, {bounds[3]:.2f}]m"
        )
    print(
        f"\nNext: edit red/blue spawns & polygons if needed, then launch with:\n"
        f"  ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py "
        f"slam:=False world:={world} use_robot_state_pub:=True use_referee_color:=False"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
