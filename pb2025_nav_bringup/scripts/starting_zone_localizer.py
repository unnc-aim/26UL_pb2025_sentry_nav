"""Pluggable cold-start global localization constrained to a team's starting zone.

No ground-truth robot pose is ever consumed. Given only:
  1) The full arena 2D occupancy grid (map.yaml / OccupancyGrid)
  2) The map's legal starting zone polygon for the vehicle's team side (starting-zones.json)
  3) Live 2D LaserScan observations (obstacle_scan)

the default backend (``correlative_2d``) performs exhaustive coarse-to-fine
2D likelihood-field correlative scan matching across the entire legal starting
annulus and full 360-degree yaw range, followed by explicit multi-peak margin,
anti-180-degree flip verification, and multi-frame consensus before handing off
an initial pose to ``nav2_amcl`` for continuous tracking.
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import time
from typing import Iterable, Sequence

import numpy as np


def wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def angle_diff(a: float, b: float) -> float:
    return abs(wrap_angle(a - b))


def point_in_polygon(poly: Sequence[Sequence[float]], x: float, y: float) -> bool:
    inside = False
    n = len(poly)
    if n < 3:
        return False
    j = n - 1
    for i in range(n):
        ax, ay = float(poly[i][0]), float(poly[i][1])
        bx, by = float(poly[j][0]), float(poly[j][1])
        if (ay > y) != (by > y):
            cross_x = ax + (y - ay) * (bx - ax) / (by - ay)
            if x < cross_x:
                inside = not inside
        j = i
    return inside


@dataclass(frozen=True)
class StartingZoneSpec:
    map_id: str
    side: str
    outer_m: tuple[tuple[float, float], ...]
    holes_m: tuple[tuple[tuple[float, float], ...], ...] = ()
    footprint_radius_m: float = 0.36

    def contains_point(self, x: float, y: float) -> bool:
        if not point_in_polygon(self.outer_m, x, y):
            return False
        for hole in self.holes_m:
            if point_in_polygon(hole, x, y):
                return False
        return True

    def contains_footprint(self, x: float, y: float, radius_m: float | None = None) -> bool:
        r = self.footprint_radius_m if radius_m is None else float(radius_m)
        if not self.contains_point(x, y):
            return False
        if r <= 0.0:
            return True
        for k in range(8):
            ang = 2.0 * math.pi * k / 8.0
            if not self.contains_point(x + r * math.cos(ang), y + r * math.sin(ang)):
                return False
        return True

    def bounds(self) -> tuple[float, float, float, float]:
        xs = [p[0] for p in self.outer_m]
        ys = [p[1] for p in self.outer_m]
        return min(xs), max(xs), min(ys), max(ys)

    @classmethod
    def from_json_file(
        cls,
        path: str | Path,
        side: str,
        footprint_radius_m: float = 0.36,
    ) -> "StartingZoneSpec":
        raw = json.loads(Path(path).read_text(encoding="utf-8-sig"))
        side_norm = str(side).strip().lower()
        map_id = str(raw.get("map_id", ""))
        for zone in raw.get("zones", []):
            if str(zone.get("side", "")).strip().lower() == side_norm:
                outer = tuple((float(p[0]), float(p[1])) for p in zone["outer_m"])
                holes = tuple(
                    tuple((float(p[0]), float(p[1])) for p in hole)
                    for hole in zone.get("holes_m", [])
                )
                return cls(
                    map_id=map_id,
                    side=side_norm,
                    outer_m=outer,
                    holes_m=holes,
                    footprint_radius_m=float(footprint_radius_m),
                )
        raise ValueError(f"Starting zone side '{side}' not found in {path}")


def _parse_simple_map_yaml(yaml_path: Path) -> dict:
    """Parse standard ROS nav2 map.yaml without requiring PyYAML."""
    try:
        import yaml  # type: ignore
        data = yaml.safe_load(yaml_path.read_text(encoding="utf-8-sig"))
        if isinstance(data, dict):
            return data
    except Exception:
        pass
    out: dict = {}
    lines = yaml_path.read_text(encoding="utf-8-sig").splitlines()
    idx = 0
    while idx < len(lines):
        line = lines[idx].split("#", 1)[0].strip()
        idx += 1
        if not line or ":" not in line:
            continue
        key, val = line.split(":", 1)
        key = key.strip()
        val = val.strip()
        if not val:
            items = []
            while idx < len(lines) and lines[idx].lstrip().startswith("-"):
                item = lines[idx].split("-", 1)[1].split("#", 1)[0].strip()
                items.append(float(item))
                idx += 1
            out[key] = items
        elif val.startswith("[") and val.endswith("]"):
            out[key] = [float(v.strip()) for v in val[1:-1].split(",") if v.strip()]
        else:
            try:
                out[key] = float(val) if ("." in val or "e" in val.lower()) else int(val)
            except ValueError:
                out[key] = val.strip("\"'")
    return out


def _read_pgm(path: Path) -> np.ndarray:
    """Read raw P5 or ASCII P2 PGM image into uint8 2D numpy array (top-to-bottom)."""
    blob = path.read_bytes()
    pos = 0
    n = len(blob)

    def next_token() -> bytes:
        nonlocal pos
        while pos < n:
            b = blob[pos]
            if b in b" \t\r\n":
                pos += 1
            elif b == ord("#"):
                nl = blob.find(b"\n", pos)
                pos = n if nl < 0 else nl + 1
            else:
                break
        start = pos
        while pos < n and blob[pos] not in b" \t\r\n#":
            pos += 1
        return blob[start:pos]

    magic = next_token()
    width = int(next_token())
    height = int(next_token())
    maxval = int(next_token())
    if magic == b"P5":
        # Skip single whitespace byte after maxval
        if pos < n and blob[pos] in b" \t\r\n":
            pos += 1
        dtype = np.uint8 if maxval < 256 else ">u2"
        arr = np.frombuffer(blob, dtype=dtype, count=width * height, offset=pos).reshape(height, width)
        if maxval >= 256:
            arr = (arr.astype(np.float32) * (255.0 / maxval)).astype(np.uint8)
        return arr.copy()
    if magic == b"P2":
        vals = [int(next_token()) for _ in range(width * height)]
        arr = np.asarray(vals, dtype=np.float32).reshape(height, width)
        if maxval != 255:
            arr = arr * (255.0 / maxval)
        return arr.astype(np.uint8)
    raise ValueError(f"Unsupported PGM magic {magic!r} in {path}")


def _exact_capped_edt_m(occupied_mask: np.ndarray, resolution: float, max_dist_m: float) -> np.ndarray:
    """Compute exact 2D Euclidean distance to occupied cells, capped at ``max_dist_m``.

    Uses exact separable squared-distance passes along Y then X in O(H*W*R),
    running in ~5-10 ms on a 560x320 arena grid with zero SciPy/OpenCV dependency.
    """
    h, w = occupied_mask.shape
    r_cells = max(1, int(math.ceil(max_dist_m / resolution)))
    inf_val = float((r_cells + 1) ** 2 * 2)

    base = np.where(occupied_mask, 0.0, inf_val).astype(np.float32)

    # Pass 1: exact vertical squared distance
    padded_y = np.full((h + 2 * r_cells, w), inf_val, dtype=np.float32)
    padded_y[r_cells : r_cells + h, :] = base
    vert_d2 = np.full((h, w), inf_val, dtype=np.float32)
    for dy in range(-r_cells, r_cells + 1):
        cand = padded_y[r_cells + dy : r_cells + dy + h, :] + float(dy * dy)
        np.minimum(vert_d2, cand, out=vert_d2)

    # Pass 2: exact horizontal squared distance
    padded_x = np.full((h, w + 2 * r_cells), inf_val, dtype=np.float32)
    padded_x[:, r_cells : r_cells + w] = vert_d2
    dist2 = np.full((h, w), inf_val, dtype=np.float32)
    for dx in range(-r_cells, r_cells + 1):
        cand = padded_x[:, r_cells + dx : r_cells + dx + w] + float(dx * dx)
        np.minimum(dist2, cand, out=dist2)

    dist_m = np.sqrt(dist2) * float(resolution)
    np.minimum(dist_m, float(max_dist_m), out=dist_m)
    return dist_m


@dataclass
class OccupancyGridMap:
    """2D arena occupancy grid in ROS map coordinates (row 0 = origin_y, col 0 = origin_x)."""

    occupied: np.ndarray  # bool [H, W], row=iy (world y), col=ix (world x)
    free: np.ndarray      # bool [H, W]
    resolution: float
    origin_x: float
    origin_y: float
    dist_m: np.ndarray = field(init=False, repr=False)

    def __post_init__(self) -> None:
        self.dist_m = _exact_capped_edt_m(self.occupied, self.resolution, max_dist_m=0.85)

    @property
    def height(self) -> int:
        return int(self.occupied.shape[0])

    @property
    def width(self) -> int:
        return int(self.occupied.shape[1])

    def build_likelihood_field(self, sigma_m: float, z_hit: float = 0.95, z_rand: float = 0.05) -> np.ndarray:
        inv_2s2 = 1.0 / (2.0 * float(sigma_m) ** 2)
        field = z_hit * np.exp(-(self.dist_m ** 2) * inv_2s2) + z_rand
        return field.astype(np.float32)

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        ix = int(math.floor((x - self.origin_x) / self.resolution))
        iy = int(math.floor((y - self.origin_y) / self.resolution))
        return ix, iy

    def is_cell_free(self, x: float, y: float) -> bool:
        ix, iy = self.world_to_grid(x, y)
        if 0 <= ix < self.width and 0 <= iy < self.height:
            return bool(self.free[iy, ix])
        return False

    @classmethod
    def from_yaml(cls, yaml_path: str | Path) -> "OccupancyGridMap":
        ypath = Path(yaml_path).resolve()
        meta = _parse_simple_map_yaml(ypath)
        img_ref = Path(str(meta["image"]))
        img_path = img_ref if img_ref.is_absolute() else (ypath.parent / img_ref)
        if img_path.suffix.lower() == ".pgm":
            img = _read_pgm(img_path)
        else:
            from PIL import Image  # optional fallback for PNG maps
            img = np.asarray(Image.open(img_path).convert("L"), dtype=np.uint8)
        # Flip vertically so row 0 corresponds to origin_y (ROS OccupancyGrid convention)
        img = np.flipud(img)
        negate = int(meta.get("negate", 0))
        occ_prob = (img.astype(np.float32) / 255.0) if negate else ((255.0 - img.astype(np.float32)) / 255.0)
        occ_thresh = float(meta.get("occupied_thresh", 0.65))
        free_thresh = float(meta.get("free_thresh", 0.196))
        occupied = occ_prob >= occ_thresh
        free = occ_prob <= free_thresh
        origin = meta.get("origin", [0.0, 0.0, 0.0])
        return cls(
            occupied=occupied,
            free=free,
            resolution=float(meta["resolution"]),
            origin_x=float(origin[0]),
            origin_y=float(origin[1]),
        )

    @classmethod
    def from_ros_msg(cls, msg) -> "OccupancyGridMap":
        w = int(msg.info.width)
        h = int(msg.info.height)
        data = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
        occupied = data >= 65
        free = (data >= 0) & (data <= 20)
        return cls(
            occupied=occupied,
            free=free,
            resolution=float(msg.info.resolution),
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
        )


@dataclass
class ScanMatchCandidate:
    x: float
    y: float
    yaw: float
    score: float


@dataclass
class ColdStartEstimate:
    accepted: bool
    x: float
    y: float
    yaw: float
    score: float
    second_peak_score: float
    peak_margin: float
    flip180_score: float
    flip180_margin: float
    valid_beams: int
    solve_ms: float
    reason: str = "ok"


class StartingZoneLocalizerBase(ABC):
    """Pluggable interface for starting-zone cold-start initial localization backends."""

    backend_name: str = "base"

    @abstractmethod
    def estimate_scan(
        self,
        ranges: Sequence[float] | np.ndarray,
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
    ) -> ColdStartEstimate:
        """Estimate robot pose inside the legal starting zone from a single 2D LaserScan."""


class CorrelativeStartingZoneLocalizer(StartingZoneLocalizerBase):
    """Exhaustive coarse-to-fine 2D likelihood-field correlative scan matcher.

    Covers the entire legal starting zone polygon (minus base holes and footprint
    margin) across full 360-degree yaw, with explicit multi-peak NMS separation
    and 180-degree flip verification.
    """

    backend_name = "correlative_2d"

    def __init__(
        self,
        grid_map: OccupancyGridMap,
        zone: StartingZoneSpec,
        *,
        coarse_xy_step_m: float = 0.10,
        coarse_yaw_step_deg: float = 5.0,
        fine_xy_radius_m: float = 0.14,
        fine_xy_step_m: float = 0.02,
        fine_yaw_radius_deg: float = 6.0,
        fine_yaw_step_deg: float = 1.0,
        sigma_coarse_m: float = 0.16,
        sigma_fine_m: float = 0.08,
        max_coarse_beams: int = 120,
        max_fine_beams: int = 240,
        min_valid_beams: int = 24,
        min_match_score: float = 0.45,
        min_peak_margin: float = 0.025,
        min_flip180_margin: float = 0.04,
        nms_xy_m: float = 0.35,
        nms_yaw_deg: float = 25.0,
        top_k_refine: int = 8,
    ) -> None:
        self.grid_map = grid_map
        self.zone = zone
        self.coarse_xy_step_m = float(coarse_xy_step_m)
        self.coarse_yaw_step_deg = float(coarse_yaw_step_deg)
        self.fine_xy_radius_m = float(fine_xy_radius_m)
        self.fine_xy_step_m = float(fine_xy_step_m)
        self.fine_yaw_radius_deg = float(fine_yaw_radius_deg)
        self.fine_yaw_step_deg = float(fine_yaw_step_deg)
        self.max_coarse_beams = int(max_coarse_beams)
        self.max_fine_beams = int(max_fine_beams)
        self.min_valid_beams = int(min_valid_beams)
        self.min_match_score = float(min_match_score)
        self.min_peak_margin = float(min_peak_margin)
        self.min_flip180_margin = float(min_flip180_margin)
        self.nms_xy_m = float(nms_xy_m)
        self.nms_yaw_rad = math.radians(float(nms_yaw_deg))
        self.top_k_refine = int(top_k_refine)

        self.lf_coarse = grid_map.build_likelihood_field(sigma_coarse_m)
        self.lf_fine = grid_map.build_likelihood_field(sigma_fine_m)

        # Precompute legal (x, y) candidate grid inside the team's starting zone polygon
        xmin, xmax, ymin, ymax = zone.bounds()
        xs = np.arange(xmin, xmax + 1e-6, self.coarse_xy_step_m)
        ys = np.arange(ymin, ymax + 1e-6, self.coarse_xy_step_m)
        cands: list[tuple[float, float]] = []
        for x in xs:
            for y in ys:
                xf, yf = float(x), float(y)
                if zone.contains_footprint(xf, yf) and grid_map.is_cell_free(xf, yf):
                    cands.append((xf, yf))
        if not cands:
            raise ValueError(f"No valid free candidate positions inside starting zone '{zone.side}'")
        cand_arr = np.asarray(cands, dtype=np.float32)
        self.cand_x = cand_arr[:, 0]
        self.cand_y = cand_arr[:, 1]

        num_yaw = max(12, int(round(360.0 / self.coarse_yaw_step_deg)))
        self.coarse_yaws = np.linspace(-math.pi, math.pi, num_yaw, endpoint=False, dtype=np.float32)
        self.coarse_cos = np.cos(self.coarse_yaws)
        self.coarse_sin = np.sin(self.coarse_yaws)

        # Precompute local fine offset grids
        self._fine_dx = np.arange(-self.fine_xy_radius_m, self.fine_xy_radius_m + 1e-6, self.fine_xy_step_m, dtype=np.float32)
        self._fine_dy = np.arange(-self.fine_xy_radius_m, self.fine_xy_radius_m + 1e-6, self.fine_xy_step_m, dtype=np.float32)
        fx, fy = np.meshgrid(self._fine_dx, self._fine_dy, indexing="ij")
        self._fine_offsets_x = fx.ravel()
        self._fine_offsets_y = fy.ravel()
        self._fine_dyaw = np.radians(
            np.arange(-self.fine_yaw_radius_deg, self.fine_yaw_radius_deg + 1e-6, self.fine_yaw_step_deg, dtype=np.float32)
        )

    def _extract_beam_points(
        self,
        ranges: Sequence[float] | np.ndarray,
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        r = np.asarray(ranges, dtype=np.float32)
        if r.size == 0:
            return np.empty(0, dtype=np.float32), np.empty(0, dtype=np.float32)
        angles = float(angle_min) + np.arange(r.size, dtype=np.float32) * float(angle_increment)
        valid = np.isfinite(r) & (r >= max(0.15, float(range_min))) & (r <= float(range_max) - 0.05)
        r = r[valid]
        angles = angles[valid]
        if r.size == 0:
            return np.empty(0, dtype=np.float32), np.empty(0, dtype=np.float32)
        return r * np.cos(angles), r * np.sin(angles)

    @staticmethod
    def _subsample(bx: np.ndarray, by: np.ndarray, max_count: int) -> tuple[np.ndarray, np.ndarray]:
        if bx.size <= max_count:
            return bx, by
        idx = np.linspace(0, bx.size - 1, max_count, dtype=np.int32)
        return bx[idx], by[idx]

    def _score_pose_batch(
        self,
        lf: np.ndarray,
        px: np.ndarray,
        py: np.ndarray,
        rx: np.ndarray,
        ry: np.ndarray,
    ) -> np.ndarray:
        """Evaluate mean likelihood for N candidate (px, py) with K rotated beam endpoints (rx, ry)."""
        inv_res = 1.0 / self.grid_map.resolution
        ox = self.grid_map.origin_x
        oy = self.grid_map.origin_y
        w = self.grid_map.width
        h = self.grid_map.height

        ix = np.floor((px[:, None] + rx[None, :] - ox) * inv_res).astype(np.int32)
        iy = np.floor((py[:, None] + ry[None, :] - oy) * inv_res).astype(np.int32)
        in_bounds = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        ix_c = np.clip(ix, 0, w - 1)
        iy_c = np.clip(iy, 0, h - 1)
        vals = lf[iy_c, ix_c]
        vals = np.where(in_bounds, vals, 0.0)
        return vals.mean(axis=1)

    def _refine_around(
        self,
        cx: float,
        cy: float,
        cyaw: float,
        bx: np.ndarray,
        by: np.ndarray,
        *,
        enforce_zone: bool = True,
    ) -> ScanMatchCandidate:
        px = cx + self._fine_offsets_x
        py = cy + self._fine_offsets_y
        if enforce_zone:
            keep = np.array(
                [self.zone.contains_footprint(float(x), float(y)) for x, y in zip(px, py)],
                dtype=bool,
            )
            if np.any(keep):
                px = px[keep]
                py = py[keep]

        best_score = -1.0
        best_x, best_y, best_yaw = cx, cy, cyaw
        for dyaw in self._fine_dyaw:
            yaw = wrap_angle(cyaw + float(dyaw))
            c = math.cos(yaw)
            s = math.sin(yaw)
            rx = c * bx - s * by
            ry = s * bx + c * by
            scores = self._score_pose_batch(self.lf_fine, px, py, rx, ry)
            idx = int(np.argmax(scores))
            sc = float(scores[idx])
            if sc > best_score:
                best_score = sc
                best_x = float(px[idx])
                best_y = float(py[idx])
                best_yaw = yaw
        return ScanMatchCandidate(best_x, best_y, best_yaw, best_score)

    def estimate_scan(
        self,
        ranges: Sequence[float] | np.ndarray,
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
    ) -> ColdStartEstimate:
        t0 = time.perf_counter()
        bx_all, by_all = self._extract_beam_points(ranges, angle_min, angle_increment, range_min, range_max)
        n_valid = int(bx_all.size)
        if n_valid < self.min_valid_beams:
            return ColdStartEstimate(
                accepted=False, x=0.0, y=0.0, yaw=0.0, score=0.0,
                second_peak_score=0.0, peak_margin=0.0, flip180_score=0.0,
                flip180_margin=0.0, valid_beams=n_valid,
                solve_ms=(time.perf_counter() - t0) * 1000.0,
                reason=f"insufficient_beams({n_valid}<{self.min_valid_beams})",
            )

        bx_c, by_c = self._subsample(bx_all, by_all, self.max_coarse_beams)
        bx_f, by_f = self._subsample(bx_all, by_all, self.max_fine_beams)

        # Stage A: exhaustive coarse search over legal starting zone x 360 deg
        n_yaw = self.coarse_yaws.size
        n_xy = self.cand_x.size
        score_grid = np.empty((n_yaw, n_xy), dtype=np.float32)
        for a in range(n_yaw):
            c = float(self.coarse_cos[a])
            s = float(self.coarse_sin[a])
            rx = c * bx_c - s * by_c
            ry = s * bx_c + c * by_c
            score_grid[a] = self._score_pose_batch(self.lf_coarse, self.cand_x, self.cand_y, rx, ry)

        # NMS to extract distinct top-K coarse peaks
        flat_scores = score_grid.ravel()
        top_pool = min(flat_scores.size, max(self.top_k_refine * 32, 256))
        top_indices = np.argpartition(flat_scores, -top_pool)[-top_pool:]
        top_indices = top_indices[np.argsort(flat_scores[top_indices])[::-1]]

        coarse_peaks: list[ScanMatchCandidate] = []
        for flat_idx in top_indices:
            a = int(flat_idx // n_xy)
            p = int(flat_idx % n_xy)
            cx = float(self.cand_x[p])
            cy = float(self.cand_y[p])
            cyaw = float(self.coarse_yaws[a])
            sc = float(flat_scores[flat_idx])
            if any(
                math.hypot(cx - k.x, cy - k.y) < self.nms_xy_m and angle_diff(cyaw, k.yaw) < self.nms_yaw_rad
                for k in coarse_peaks
            ):
                continue
            coarse_peaks.append(ScanMatchCandidate(cx, cy, cyaw, sc))
            if len(coarse_peaks) >= self.top_k_refine:
                break

        # Stage B: fine refinement on each distinct peak
        refined = [self._refine_around(p.x, p.y, p.yaw, bx_f, by_f, enforce_zone=True) for p in coarse_peaks]
        refined.sort(key=lambda c: c.score, reverse=True)
        best = refined[0]

        second_score = 0.0
        for cand in refined[1:]:
            if math.hypot(cand.x - best.x, cand.y - best.y) >= self.nms_xy_m or angle_diff(cand.yaw, best.yaw) >= self.nms_yaw_rad:
                second_score = cand.score
                break
        peak_margin = best.score - second_score

        # Stage C: explicit anti-180-degree flip evaluation
        flip_cand = self._refine_around(best.x, best.y, wrap_angle(best.yaw + math.pi), bx_f, by_f, enforce_zone=False)
        flip180_margin = best.score - flip_cand.score

        solve_ms = (time.perf_counter() - t0) * 1000.0
        reason = "ok"
        accepted = True
        if best.score < self.min_match_score:
            accepted = False
            reason = f"low_score({best.score:.3f}<{self.min_match_score:.3f})"
        elif peak_margin < self.min_peak_margin:
            accepted = False
            reason = f"ambiguous_multipeak(margin={peak_margin:.3f}<{self.min_peak_margin:.3f})"
        elif flip180_margin < self.min_flip180_margin:
            accepted = False
            reason = f"ambiguous_180_flip(margin={flip180_margin:.3f}<{self.min_flip180_margin:.3f})"

        return ColdStartEstimate(
            accepted=accepted,
            x=best.x,
            y=best.y,
            yaw=best.yaw,
            score=best.score,
            second_peak_score=second_score,
            peak_margin=peak_margin,
            flip180_score=flip_cand.score,
            flip180_margin=flip180_margin,
            valid_beams=n_valid,
            solve_ms=solve_ms,
            reason=reason,
        )


class ColdStartConsensus:
    """Multi-frame consensus gate ensuring repeated scans agree before releasing AMCL."""

    def __init__(
        self,
        localizer: StartingZoneLocalizerBase,
        *,
        required_frames: int = 3,
        max_xy_spread_m: float = 0.15,
        max_yaw_spread_deg: float = 8.0,
    ) -> None:
        self.localizer = localizer
        self.required_frames = max(1, int(required_frames))
        self.max_xy_spread_m = float(max_xy_spread_m)
        self.max_yaw_spread_rad = math.radians(float(max_yaw_spread_deg))
        self.accepted_history: list[ColdStartEstimate] = []
        self.attempts = 0
        self.last_estimate: ColdStartEstimate | None = None

    def reset(self) -> None:
        self.accepted_history.clear()
        self.attempts = 0
        self.last_estimate = None

    def observe_scan(
        self,
        ranges: Sequence[float] | np.ndarray,
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        *,
        odom_yaw: float | None = None,
    ) -> tuple[bool, ColdStartEstimate]:
        self.attempts += 1
        est = self.localizer.estimate_scan(ranges, angle_min, angle_increment, range_min, range_max)
        # Only compare scan headings after removing the measured base rotation.
        # XY remains in map coordinates so translation still trips the spread gate.
        from dataclasses import replace
        if odom_yaw is not None:
            if not math.isfinite(odom_yaw):
                self.reset()
                raise ValueError("Invalid odometry yaw")
            est = replace(est, yaw=wrap_angle(est.yaw - odom_yaw))
        self.last_estimate = est
        if not est.accepted:
            self.accepted_history.clear()
            return False, est

        if self.accepted_history:
            ref = self.accepted_history[-1]
            if (
                math.hypot(est.x - ref.x, est.y - ref.y) > self.max_xy_spread_m
                or angle_diff(est.yaw, ref.yaw) > self.max_yaw_spread_rad
            ):
                self.accepted_history = [est]
                return False, est

        self.accepted_history.append(est)
        if len(self.accepted_history) < self.required_frames:
            return False, est

        xs = [e.x for e in self.accepted_history]
        ys = [e.y for e in self.accepted_history]
        mean_x = float(sum(xs) / len(xs))
        mean_y = float(sum(ys) / len(ys))
        mean_yaw = math.atan2(
            sum(math.sin(e.yaw) for e in self.accepted_history),
            sum(math.cos(e.yaw) for e in self.accepted_history),
        )
        fused = ColdStartEstimate(
            accepted=True,
            x=mean_x,
            y=mean_y,
            yaw=mean_yaw,
            score=float(sum(e.score for e in self.accepted_history) / len(self.accepted_history)),
            second_peak_score=est.second_peak_score,
            peak_margin=min(e.peak_margin for e in self.accepted_history),
            flip180_score=est.flip180_score,
            flip180_margin=min(e.flip180_margin for e in self.accepted_history),
            valid_beams=est.valid_beams,
            solve_ms=est.solve_ms,
            reason=f"consensus_{len(self.accepted_history)}/{self.required_frames}",
        )
        if odom_yaw is not None:
            fused = replace(fused, yaw=wrap_angle(fused.yaw + odom_yaw))
        return True, fused


def create_starting_zone_localizer(
    backend: str,
    grid_map: OccupancyGridMap,
    zone: StartingZoneSpec,
    **kwargs,
) -> StartingZoneLocalizerBase:
    name = str(backend or "correlative_2d").strip().lower()
    if name == "correlative_2d":
        return CorrelativeStartingZoneLocalizer(grid_map, zone, **kwargs)
    raise ValueError(f"Unsupported starting-zone cold-start localizer backend: '{backend}'")


def simulate_2d_scan(
    grid_map: OccupancyGridMap,
    x: float,
    y: float,
    yaw: float,
    *,
    num_beams: int = 360,
    range_min: float = 0.3,
    range_max: float = 10.0,
    noise_std_m: float = 0.02,
    dropout_prob: float = 0.05,
    rng: np.random.Generator | None = None,
) -> tuple[np.ndarray, float, float]:
    """Ray-cast a realistic noisy 2D LaserScan on ``grid_map`` for offline benchmarking."""
    angle_min = -math.pi
    angle_inc = 2.0 * math.pi / float(num_beams)
    angles = angle_min + np.arange(num_beams, dtype=np.float32) * angle_inc
    world_angles = angles + float(yaw)
    step = grid_map.resolution * 0.5
    steps = np.arange(range_min, range_max, step, dtype=np.float32)
    cos_a = np.cos(world_angles)[:, None]
    sin_a = np.sin(world_angles)[:, None]
    rx = float(x) + cos_a * steps[None, :]
    ry = float(y) + sin_a * steps[None, :]
    ix = np.floor((rx - grid_map.origin_x) / grid_map.resolution).astype(np.int32)
    iy = np.floor((ry - grid_map.origin_y) / grid_map.resolution).astype(np.int32)
    oob = (ix < 0) | (ix >= grid_map.width) | (iy < 0) | (iy >= grid_map.height)
    ix_c = np.clip(ix, 0, grid_map.width - 1)
    iy_c = np.clip(iy, 0, grid_map.height - 1)
    hit = oob | grid_map.occupied[iy_c, ix_c]
    has_hit = hit.any(axis=1)
    first_idx = np.argmax(hit, axis=1)
    ranges = np.where(has_hit, steps[first_idx], np.inf).astype(np.float32)
    if rng is not None:
        if noise_std_m > 0.0:
            finite = np.isfinite(ranges)
            ranges[finite] += rng.normal(0.0, noise_std_m, size=int(finite.sum())).astype(np.float32)
        if dropout_prob > 0.0:
            drop = rng.random(num_beams) < dropout_prob
            ranges[drop] = np.inf
    return ranges, angle_min, angle_inc
