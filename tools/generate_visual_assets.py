#!/usr/bin/env python3
"""Deterministic generator for lightweight game-level COLLADA (.dae) meshes and 512x512 PBR PNGs.

Pure Python 3 + NumPy + stdlib (zlib/struct). Zero external dependencies.
Outputs:
  - src/arm_description/materials/textures/*.png  (512x512 tileable albedo/normal/roughness maps)
  - src/arm_description/meshes/arm/*.dae          (9 multi-material Z-up robot link meshes)
  - src/arm_description/meshes/env/*.dae          (workcell, studio, & target prop meshes)
"""

from __future__ import annotations

import math
import os
import struct
import zlib
from pathlib import Path
from typing import Dict, List, Sequence, Tuple
import xml.etree.ElementTree as ET

import numpy as np

Vec3 = Tuple[float, float, float]
Mat4 = np.ndarray

ROOT_DIR = Path(__file__).resolve().parent.parent
ARM_MESH_DIR = ROOT_DIR / "src" / "arm_description" / "meshes" / "arm"
ENV_MESH_DIR = ROOT_DIR / "src" / "arm_description" / "meshes" / "env"
TEX_DIR = ROOT_DIR / "src" / "arm_description" / "materials" / "textures"

# Material library: (diffuse_rgba, ambient_rgba, specular_rgba, emission_rgba, shininess)
MATERIALS: Dict[str, Tuple[Tuple[float, ...], Tuple[float, ...], Tuple[float, ...], Tuple[float, ...], float]] = {
    "matte_obsidian":   ((0.12, 0.14, 0.17, 1.0), (0.06, 0.07, 0.09, 1.0), (0.28, 0.30, 0.34, 1.0), (0.0, 0.0, 0.0, 1.0), 32.0),
    "brushed_titanium": ((0.70, 0.74, 0.79, 1.0), (0.28, 0.30, 0.33, 1.0), (0.80, 0.84, 0.90, 1.0), (0.0, 0.0, 0.0, 1.0), 80.0),
    "anodized_cobalt":  ((0.11, 0.38, 0.76, 1.0), (0.05, 0.16, 0.34, 1.0), (0.48, 0.68, 0.95, 1.0), (0.0, 0.0, 0.0, 1.0), 64.0),
    "gunmetal_steel":   ((0.26, 0.29, 0.34, 1.0), (0.12, 0.13, 0.16, 1.0), (0.45, 0.48, 0.54, 1.0), (0.0, 0.0, 0.0, 1.0), 50.0),
    "rubber_grip":      ((0.07, 0.08, 0.09, 1.0), (0.04, 0.04, 0.05, 1.0), (0.08, 0.08, 0.08, 1.0), (0.0, 0.0, 0.0, 1.0), 8.0),
    "safety_amber":     ((0.92, 0.52, 0.08, 1.0), (0.35, 0.18, 0.03, 1.0), (0.45, 0.32, 0.16, 1.0), (0.0, 0.0, 0.0, 1.0), 40.0),
    "led_cyan":         ((0.12, 0.88, 0.98, 1.0), (0.10, 0.50, 0.60, 1.0), (0.60, 0.95, 1.00, 1.0), (0.12, 0.82, 0.95, 1.0), 96.0),
    "led_teal":         ((0.08, 0.88, 0.68, 1.0), (0.06, 0.45, 0.35, 1.0), (0.40, 0.95, 0.82, 1.0), (0.08, 0.80, 0.62, 1.0), 96.0),
    "led_amber":        ((0.98, 0.64, 0.12, 1.0), (0.45, 0.25, 0.05, 1.0), (0.80, 0.55, 0.20, 1.0), (0.65, 0.38, 0.06, 1.0), 80.0),
    "optical_glass":    ((0.05, 0.10, 0.18, 1.0), (0.04, 0.08, 0.14, 1.0), (0.95, 0.98, 1.00, 1.0), (0.02, 0.08, 0.14, 1.0), 120.0),
    "crimson_metal":    ((0.84, 0.15, 0.18, 1.0), (0.30, 0.05, 0.07, 1.0), (0.65, 0.30, 0.30, 1.0), (0.0, 0.0, 0.0, 1.0), 56.0),
    "emerald_metal":    ((0.12, 0.72, 0.34, 1.0), (0.05, 0.25, 0.12, 1.0), (0.35, 0.75, 0.48, 1.0), (0.0, 0.0, 0.0, 1.0), 56.0),
    "cobalt_payload":   ((0.16, 0.46, 0.92, 1.0), (0.06, 0.18, 0.36, 1.0), (0.45, 0.68, 0.95, 1.0), (0.0, 0.0, 0.0, 1.0), 56.0),
    "lab_floor_mat":    ((0.16, 0.18, 0.22, 1.0), (0.08, 0.09, 0.11, 1.0), (0.20, 0.22, 0.26, 1.0), (0.0, 0.0, 0.0, 1.0), 24.0),
    "lab_wall_mat":     ((0.12, 0.14, 0.18, 1.0), (0.06, 0.07, 0.09, 1.0), (0.14, 0.16, 0.20, 1.0), (0.0, 0.0, 0.0, 1.0), 16.0),
    "hazard_mat":       ((0.20, 0.18, 0.12, 1.0), (0.10, 0.09, 0.06, 1.0), (0.15, 0.15, 0.15, 1.0), (0.0, 0.0, 0.0, 1.0), 16.0),
}


# ---------------------------------------------------------------------------
# Pure Python PNG Writer (RGB / Grayscale)
# ---------------------------------------------------------------------------
def write_png(path: Path, arr: np.ndarray) -> None:
    """Write uint8 HxWx3 or HxW array to compressed PNG."""
    path.parent.mkdir(parents=True, exist_ok=True)
    if arr.ndim == 2:
        h, w = arr.shape
        color_type = 0
        raw = b"".join(b"\x00" + arr[y].tobytes() for y in range(h))
    elif arr.ndim == 3 and arr.shape[2] == 3:
        h, w, _ = arr.shape
        color_type = 2
        raw = b"".join(b"\x00" + arr[y].tobytes() for y in range(h))
    else:
        raise ValueError(f"Unsupported array shape for PNG: {arr.shape}")

    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", w, h, 8, color_type, 0, 0, 0)
    idat = zlib.compress(raw, level=9)
    png_bytes = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")
    path.write_bytes(png_bytes)


def height_to_normal(height: np.ndarray, strength: float = 2.5) -> np.ndarray:
    """Convert HxW float heightmap [0,1] into tileable uint8 tangent-space normal map."""
    dx = np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)
    dy = np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)
    nx = -dx * strength
    ny = -dy * strength
    nz = np.ones_like(height)
    norm = np.sqrt(nx * nx + ny * ny + nz * nz)
    nx, ny, nz = nx / norm, ny / norm, nz / norm
    rgb = np.stack([(nx * 0.5 + 0.5), (ny * 0.5 + 0.5), (nz * 0.5 + 0.5)], axis=-1)
    return np.clip(rgb * 255.0, 0, 255).astype(np.uint8)


def generate_textures() -> List[Path]:
    """Generate 512x512 tileable PBR textures for floor, optical table, backdrop wall, and hazard border."""
    rng = np.random.default_rng(42)
    N = 512
    yy, xx = np.mgrid[0:N, 0:N].astype(np.float32)
    written: List[Path] = []

    # 1. Lab Floor (1m x 1m tile divided into 2x2 sub-tiles with recessed seams + subtle crosshairs)
    noise = rng.normal(0.0, 1.0, (N, N)).astype(np.float32)
    smooth_noise = (noise + np.roll(noise, 1, 0) + np.roll(noise, 1, 1) + np.roll(noise, -1, 0)) * 0.25
    tile = 256
    tx = np.minimum(xx % tile, tile - (xx % tile))
    ty = np.minimum(yy % tile, tile - (yy % tile))
    seam = np.exp(-np.minimum(tx, ty) ** 2 / 4.5)
    # Subtle corner technical markers
    mx = np.abs((xx % tile) - tile * 0.5)
    my = np.abs((yy % tile) - tile * 0.5)
    cross = ((mx < 1.5) & (my < 10.0)) | ((my < 1.5) & (mx < 10.0))
    cross = cross.astype(np.float32) * 0.06

    base_floor = 0.19 + 0.015 * smooth_noise - 0.10 * seam + cross
    albedo_floor = np.stack([base_floor * 0.92, base_floor * 0.98, base_floor * 1.08], axis=-1)
    height_floor = 0.6 + 0.03 * smooth_noise - 0.45 * seam
    rough_floor = 0.52 + 0.08 * smooth_noise + 0.30 * seam

    p = TEX_DIR / "lab_floor_albedo.png"
    write_png(p, np.clip(albedo_floor * 255.0, 0, 255).astype(np.uint8)); written.append(p)
    p = TEX_DIR / "lab_floor_normal.png"
    write_png(p, height_to_normal(height_floor, strength=2.2)); written.append(p)
    p = TEX_DIR / "lab_floor_roughness.png"
    write_png(p, np.clip(rough_floor * 255.0, 0, 255).astype(np.uint8)); written.append(p)

    # 2. Optical Breadboard Table Top (brushed dark anodized aluminum + M6 hole grid)
    row_brush = rng.normal(0.0, 0.018, (N, 1)).astype(np.float32)
    fine_brush = rng.normal(0.0, 0.008, (N, N)).astype(np.float32)
    grid = 32  # 16x16 grid of mounting holes across 512px
    gx = (xx % grid) - grid * 0.5
    gy = (yy % grid) - grid * 0.5
    r = np.sqrt(gx * gx + gy * gy)
    hole = np.clip(1.0 - (r - 2.6) / 1.4, 0.0, 1.0)
    chamfer = np.exp(-((r - 4.2) ** 2) / 1.2) * 0.25

    base_opt = 0.26 + row_brush + fine_brush + 0.05 * chamfer - 0.21 * hole
    albedo_opt = np.stack([base_opt * 0.94, base_opt * 0.98, base_opt * 1.06], axis=-1)
    height_opt = 0.7 + row_brush * 0.5 - 0.65 * hole - 0.10 * chamfer
    rough_opt = 0.30 + row_brush * 1.5 + 0.50 * hole

    p = TEX_DIR / "optical_table_albedo.png"
    write_png(p, np.clip(albedo_opt * 255.0, 0, 255).astype(np.uint8)); written.append(p)
    p = TEX_DIR / "optical_table_normal.png"
    write_png(p, height_to_normal(height_opt, strength=3.0)); written.append(p)
    p = TEX_DIR / "optical_table_roughness.png"
    write_png(p, np.clip(rough_opt * 255.0, 0, 255).astype(np.uint8)); written.append(p)

    # 3. Architectural Lab Backdrop Wall (vertical acoustic slats + subtle horizontal panel seam)
    slat_phase = (xx % 64.0) / 64.0
    slat_groove = np.exp(-((slat_phase - 0.08) ** 2) / 0.0025) + np.exp(-((slat_phase - 0.92) ** 2) / 0.0025)
    h_seam = np.exp(-(((yy % 256.0) - 2.0) ** 2) / 4.0)
    wall_base = 0.14 + 0.008 * smooth_noise - 0.055 * slat_groove - 0.05 * h_seam
    albedo_wall = np.stack([wall_base * 0.88, wall_base * 0.96, wall_base * 1.12], axis=-1)
    height_wall = 0.6 - 0.35 * slat_groove - 0.3 * h_seam

    p = TEX_DIR / "lab_wall_albedo.png"
    write_png(p, np.clip(albedo_wall * 255.0, 0, 255).astype(np.uint8)); written.append(p)
    p = TEX_DIR / "lab_wall_normal.png"
    write_png(p, height_to_normal(height_wall, strength=2.4)); written.append(p)

    # 4. Hazard Safety Perimeter Strip (diagonal dark charcoal & muted industrial amber)
    stripe = (((xx + yy) % 64.0) < 32.0).astype(np.float32)
    edge_trim = ((yy < 20.0) | (yy > N - 20.0)).astype(np.float32)
    r_c = 0.10 + 0.72 * stripe * (1.0 - edge_trim) + 0.02 * smooth_noise
    g_c = 0.11 + 0.40 * stripe * (1.0 - edge_trim) + 0.02 * smooth_noise
    b_c = 0.13 + 0.02 * (1.0 - stripe) + 0.02 * smooth_noise
    albedo_haz = np.stack([r_c, g_c, b_c], axis=-1)
    p = TEX_DIR / "hazard_stripe_albedo.png"
    write_png(p, np.clip(albedo_haz * 255.0, 0, 255).astype(np.uint8)); written.append(p)

    return written


# ---------------------------------------------------------------------------
# Transform & Low-Poly Mesh Builder
# ---------------------------------------------------------------------------
def mat_identity() -> Mat4:
    return np.eye(4, dtype=np.float64)


def mat_translate(x: float, y: float, z: float) -> Mat4:
    m = np.eye(4, dtype=np.float64)
    m[0, 3], m[1, 3], m[2, 3] = x, y, z
    return m


def mat_rot_x(a: float) -> Mat4:
    c, s = math.cos(a), math.sin(a)
    m = np.eye(4, dtype=np.float64)
    m[1, 1], m[1, 2], m[2, 1], m[2, 2] = c, -s, s, c
    return m


def mat_rot_y(a: float) -> Mat4:
    c, s = math.cos(a), math.sin(a)
    m = np.eye(4, dtype=np.float64)
    m[0, 0], m[0, 2], m[2, 0], m[2, 2] = c, s, -s, c
    return m


def mat_rot_z(a: float) -> Mat4:
    c, s = math.cos(a), math.sin(a)
    m = np.eye(4, dtype=np.float64)
    m[0, 0], m[0, 1], m[1, 0], m[1, 1] = c, -s, s, c
    return m


class MeshBuilder:
    """Collects triangles grouped by material with crisp split normals and optional UVs."""

    def __init__(self) -> None:
        self.positions: List[Vec3] = []
        self.normals: List[Vec3] = []
        self.uvs: List[Tuple[float, float]] = [(0.0, 0.0)]
        self.tris_by_mat: Dict[str, List[Tuple[int, int, int, int, int, int, int, int, int]]] = {}

    @property
    def tri_count(self) -> int:
        return sum(len(v) for v in self.tris_by_mat.values())

    def _xform_pt(self, xf: Mat4, p: Vec3) -> Vec3:
        v = xf @ np.array([p[0], p[1], p[2], 1.0])
        return (float(v[0]), float(v[1]), float(v[2]))

    def _xform_nrm(self, xf: Mat4, n: Vec3) -> Vec3:
        v = xf[:3, :3] @ np.array([n[0], n[1], n[2]])
        ln = float(np.linalg.norm(v))
        if ln > 1e-9:
            v /= ln
        return (float(v[0]), float(v[1]), float(v[2]))

    def add_tri(
        self,
        mat: str,
        p0: Vec3, p1: Vec3, p2: Vec3,
        n0: Vec3 | None = None, n1: Vec3 | None = None, n2: Vec3 | None = None,
        uv0: Tuple[float, float] = (0.0, 0.0),
        uv1: Tuple[float, float] = (0.0, 0.0),
        uv2: Tuple[float, float] = (0.0, 0.0),
        xf: Mat4 | None = None,
    ) -> None:
        if xf is not None:
            p0 = self._xform_pt(xf, p0)
            p1 = self._xform_pt(xf, p1)
            p2 = self._xform_pt(xf, p2)
            if n0 is not None:
                n0 = self._xform_nrm(xf, n0)
            if n1 is not None:
                n1 = self._xform_nrm(xf, n1)
            if n2 is not None:
                n2 = self._xform_nrm(xf, n2)

        if n0 is None or n1 is None or n2 is None:
            ax, ay, az = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
            bx, by, bz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
            nx = ay * bz - az * by
            ny = az * bx - ax * bz
            nz = ax * by - ay * bx
            ln = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
            fn = (nx / ln, ny / ln, nz / ln)
            n0 = n0 or fn
            n1 = n1 or fn
            n2 = n2 or fn

        ip0 = len(self.positions); self.positions.append(p0)
        ip1 = len(self.positions); self.positions.append(p1)
        ip2 = len(self.positions); self.positions.append(p2)
        in0 = len(self.normals); self.normals.append(n0)
        in1 = len(self.normals); self.normals.append(n1)
        in2 = len(self.normals); self.normals.append(n2)
        iu0 = len(self.uvs); self.uvs.append(uv0)
        iu1 = len(self.uvs); self.uvs.append(uv1)
        iu2 = len(self.uvs); self.uvs.append(uv2)

        self.tris_by_mat.setdefault(mat, []).append((ip0, in0, iu0, ip1, in1, iu1, ip2, in2, iu2))

    def add_quad(
        self,
        mat: str,
        p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3,
        uv0: Tuple[float, float] = (0.0, 0.0),
        uv1: Tuple[float, float] = (1.0, 0.0),
        uv2: Tuple[float, float] = (1.0, 1.0),
        uv3: Tuple[float, float] = (0.0, 1.0),
        xf: Mat4 | None = None,
    ) -> None:
        self.add_tri(mat, p0, p1, p2, uv0=uv0, uv1=uv1, uv2=uv2, xf=xf)
        self.add_tri(mat, p0, p2, p3, uv0=uv0, uv1=uv2, uv2=uv3, xf=xf)

    def add_box(self, mat: str, sx: float, sy: float, sz: float, xf: Mat4 | None = None,
                uv_scale: Tuple[float, float] = (1.0, 1.0)) -> None:
        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        u, v = uv_scale
        # +Z, -Z, +X, -X, +Y, -Y (CCW outward)
        self.add_quad(mat, (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz), (0, 0), (u, 0), (u, v), (0, v), xf=xf)
        self.add_quad(mat, (-hx, hy, -hz), (hx, hy, -hz), (hx, -hy, -hz), (-hx, -hy, -hz), (0, 0), (u, 0), (u, v), (0, v), xf=xf)
        self.add_quad(mat, (hx, -hy, -hz), (hx, hy, -hz), (hx, hy, hz), (hx, -hy, hz), (0, 0), (u, 0), (u, v), (0, v), xf=xf)
        self.add_quad(mat, (-hx, hy, -hz), (-hx, -hy, -hz), (-hx, -hy, hz), (-hx, hy, hz), (0, 0), (u, 0), (u, v), (0, v), xf=xf)
        self.add_quad(mat, (hx, hy, -hz), (-hx, hy, -hz), (-hx, hy, hz), (hx, hy, hz), (0, 0), (u, 0), (u, v), (0, v), xf=xf)
        self.add_quad(mat, (-hx, -hy, -hz), (hx, -hy, -hz), (hx, -hy, hz), (-hx, -hy, hz), (0, 0), (u, 0), (u, v), (0, v), xf=xf)

    def add_chamfer_box(self, mat: str, sx: float, sy: float, sz: float, bevel: float = 0.006, xf: Mat4 | None = None) -> None:
        """Crisp beveled box (octagonal cross-section in XY + top/bottom chamfers, zero shading artifacts)."""
        b = min(bevel, sx * 0.25, sy * 0.25, sz * 0.25)
        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        # Build via 4-ring loft along Z with 8 chamfered corners
        pts_xy = [
            (hx - b, -hy), (hx, -hy + b),
            (hx, hy - b), (hx - b, hy),
            (-hx + b, hy), (-hx, hy - b),
            (-hx, -hy + b), (-hx + b, -hy),
        ]
        rings = [
            (-hz, 1.0 - b / max(hx, 1e-6), 1.0 - b / max(hy, 1e-6)),
            (-hz + b, 1.0, 1.0),
            (hz - b, 1.0, 1.0),
            (hz, 1.0 - b / max(hx, 1e-6), 1.0 - b / max(hy, 1e-6)),
        ]
        ring_verts: List[List[Vec3]] = []
        for z, scx, scy in rings:
            ring_verts.append([(x * scx, y * scy, z) for (x, y) in pts_xy])

        n_pts = len(pts_xy)
        for r_idx in range(len(rings) - 1):
            r0, r1 = ring_verts[r_idx], ring_verts[r_idx + 1]
            for i in range(n_pts):
                j = (i + 1) % n_pts
                self.add_quad(mat, r0[i], r0[j], r1[j], r1[i], xf=xf)

        # Caps
        bot_c = (0.0, 0.0, -hz)
        top_c = (0.0, 0.0, hz)
        for i in range(n_pts):
            j = (i + 1) % n_pts
            self.add_tri(mat, bot_c, ring_verts[0][j], ring_verts[0][i], xf=xf)
            self.add_tri(mat, top_c, ring_verts[-1][i], ring_verts[-1][j], xf=xf)

    def add_frustum(
        self,
        mat: str,
        r0: float,
        r1: float,
        length: float,
        segs: int = 20,
        cap_bottom: bool = True,
        cap_top: bool = True,
        smooth: bool = True,
        xf: Mat4 | None = None,
    ) -> None:
        """Cylinder / cone frustum centered on Z in [-length/2, +length/2]."""
        hz = length * 0.5
        dr = r0 - r1
        slope_len = math.hypot(dr, length) or 1.0
        nz = dr / slope_len
        nr = length / slope_len

        for i in range(segs):
            a0 = 2.0 * math.pi * i / segs
            a1 = 2.0 * math.pi * ((i + 1) % segs) / segs
            c0, s0 = math.cos(a0), math.sin(a0)
            c1, s1 = math.cos(a1), math.sin(a1)

            p00 = (r0 * c0, r0 * s0, -hz)
            p10 = (r0 * c1, r0 * s1, -hz)
            p11 = (r1 * c1, r1 * s1, hz)
            p01 = (r1 * c0, r1 * s0, hz)

            if smooth:
                n0 = (nr * c0, nr * s0, nz)
                n1 = (nr * c1, nr * s1, nz)
                self.add_tri(mat, p00, p10, p11, n0, n1, n1, xf=xf)
                self.add_tri(mat, p00, p11, p01, n0, n1, n0, xf=xf)
            else:
                self.add_quad(mat, p00, p10, p11, p01, xf=xf)

            if cap_bottom and r0 > 1e-6:
                self.add_tri(mat, (0.0, 0.0, -hz), p10, p00, xf=xf)
            if cap_top and r1 > 1e-6:
                self.add_tri(mat, (0.0, 0.0, hz), p01, p11, xf=xf)

    def add_beveled_cylinder(
        self,
        mat: str,
        radius: float,
        length: float,
        bevel: float = 0.004,
        segs: int = 20,
        xf: Mat4 | None = None,
    ) -> None:
        """Cylinder with crisp 45-deg top and bottom chamfers centered on Z."""
        b = min(bevel, radius * 0.35, length * 0.25)
        body_len = max(length - 2.0 * b, 1e-4)
        self.add_frustum(mat, radius - b, radius, b, segs=segs, cap_bottom=True, cap_top=False, smooth=True,
                         xf=(xf @ mat_translate(0, 0, -body_len * 0.5 - b * 0.5)) if xf is not None else mat_translate(0, 0, -body_len * 0.5 - b * 0.5))
        self.add_frustum(mat, radius, radius, body_len, segs=segs, cap_bottom=False, cap_top=False, smooth=True, xf=xf)
        self.add_frustum(mat, radius, radius - b, b, segs=segs, cap_bottom=False, cap_top=True, smooth=True,
                         xf=(xf @ mat_translate(0, 0, body_len * 0.5 + b * 0.5)) if xf is not None else mat_translate(0, 0, body_len * 0.5 + b * 0.5))

    def add_bolt_ring(self, mat: str, ring_radius: float, z: float, count: int = 6,
                      bolt_r: float = 0.0045, bolt_h: float = 0.005, xf: Mat4 | None = None) -> None:
        for i in range(count):
            a = 2.0 * math.pi * i / count
            bx, by = ring_radius * math.cos(a), ring_radius * math.sin(a)
            t = mat_translate(bx, by, z)
            self.add_frustum(mat, bolt_r, bolt_r, bolt_h, segs=6, smooth=False,
                             xf=(xf @ t) if xf is not None else t)

    def add_ring(self, mat: str, r_outer: float, r_inner: float, length: float, segs: int = 24, xf: Mat4 | None = None) -> None:
        """Hollow ring/collar centered on Z."""
        hz = length * 0.5
        for i in range(segs):
            a0 = 2.0 * math.pi * i / segs
            a1 = 2.0 * math.pi * ((i + 1) % segs) / segs
            c0, s0 = math.cos(a0), math.sin(a0)
            c1, s1 = math.cos(a1), math.sin(a1)
            # Outer wall
            self.add_tri(mat, (r_outer * c0, r_outer * s0, -hz), (r_outer * c1, r_outer * s1, -hz), (r_outer * c1, r_outer * s1, hz),
                         (c0, s0, 0), (c1, s1, 0), (c1, s1, 0), xf=xf)
            self.add_tri(mat, (r_outer * c0, r_outer * s0, -hz), (r_outer * c1, r_outer * s1, hz), (r_outer * c0, r_outer * s0, hz),
                         (c0, s0, 0), (c1, s1, 0), (c0, s0, 0), xf=xf)
            # Inner wall
            self.add_tri(mat, (r_inner * c1, r_inner * s1, -hz), (r_inner * c0, r_inner * s0, -hz), (r_inner * c0, r_inner * s0, hz),
                         (-c1, -s1, 0), (-c0, -s0, 0), (-c0, -s0, 0), xf=xf)
            self.add_tri(mat, (r_inner * c1, r_inner * s1, -hz), (r_inner * c0, r_inner * s0, hz), (r_inner * c1, r_inner * s1, hz),
                         (-c1, -s1, 0), (-c0, -s0, 0), (-c1, -s1, 0), xf=xf)
            # Top & bottom faces
            self.add_quad(mat, (r_inner * c0, r_inner * s0, hz), (r_outer * c0, r_outer * s0, hz),
                          (r_outer * c1, r_outer * s1, hz), (r_inner * c1, r_inner * s1, hz), xf=xf)
            self.add_quad(mat, (r_outer * c0, r_outer * s0, -hz), (r_inner * c0, r_inner * s0, -hz),
                          (r_inner * c1, r_inner * s1, -hz), (r_outer * c1, r_outer * s1, -hz), xf=xf)

    def write_dae(self, path: Path, mesh_id: str = "mesh") -> int:
        """Serialize mesh to Z-UP COLLADA 1.4.1 file and return triangle count."""
        path.parent.mkdir(parents=True, exist_ok=True)
        ns = "http://www.collada.org/2005/11/COLLADASchema"
        ET.register_namespace("", ns)
        root = ET.Element("COLLADA", {"xmlns": ns, "version": "1.4.1"})

        asset = ET.SubElement(root, "asset")
        ET.SubElement(asset, "unit", {"name": "meter", "meter": "1"})
        ET.SubElement(asset, "up_axis").text = "Z_UP"

        used_mats = list(self.tris_by_mat.keys())
        lib_eff = ET.SubElement(root, "library_effects")
        lib_mat = ET.SubElement(root, "library_materials")
        for m in used_mats:
            diff, amb, spec, emis, shin = MATERIALS[m]
            eff = ET.SubElement(lib_eff, "effect", {"id": f"{m}_eff"})
            prof = ET.SubElement(eff, "profile_COMMON")
            tech = ET.SubElement(prof, "technique", {"sid": "common"})
            phong = ET.SubElement(tech, "phong")
            for tag, val in [("emission", emis), ("ambient", amb), ("diffuse", diff), ("specular", spec)]:
                el = ET.SubElement(phong, tag)
                ET.SubElement(el, "color").text = " ".join(f"{x:.4f}" for x in val)
            sh_el = ET.SubElement(phong, "shininess")
            ET.SubElement(sh_el, "float").text = f"{shin:.1f}"

            mat_el = ET.SubElement(lib_mat, "material", {"id": m, "name": m})
            ET.SubElement(mat_el, "instance_effect", {"url": f"#{m}_eff"})

        lib_geo = ET.SubElement(root, "library_geometries")
        geo = ET.SubElement(lib_geo, "geometry", {"id": mesh_id, "name": mesh_id})
        mesh_el = ET.SubElement(geo, "mesh")

        def add_source(src_id: str, flat_vals: Sequence[float], params: Sequence[str]) -> None:
            src = ET.SubElement(mesh_el, "source", {"id": src_id})
            arr = ET.SubElement(src, "float_array", {"id": f"{src_id}-array", "count": str(len(flat_vals))})
            arr.text = " ".join(f"{v:.5f}" for v in flat_vals)
            tc = ET.SubElement(src, "technique_common")
            stride = len(params)
            acc = ET.SubElement(tc, "accessor", {"source": f"#{src_id}-array", "count": str(len(flat_vals) // stride), "stride": str(stride)})
            for p_name in params:
                ET.SubElement(acc, "param", {"name": p_name, "type": "float"})

        add_source(f"{mesh_id}-pos", [c for p in self.positions for c in p], ("X", "Y", "Z"))
        add_source(f"{mesh_id}-nrm", [c for n in self.normals for c in n], ("X", "Y", "Z"))
        add_source(f"{mesh_id}-uv", [c for uv in self.uvs for c in uv], ("S", "T"))

        verts = ET.SubElement(mesh_el, "vertices", {"id": f"{mesh_id}-vtx"})
        ET.SubElement(verts, "input", {"semantic": "POSITION", "source": f"#{mesh_id}-pos"})

        for m, tris in self.tris_by_mat.items():
            t_el = ET.SubElement(mesh_el, "triangles", {"material": m, "count": str(len(tris))})
            ET.SubElement(t_el, "input", {"semantic": "VERTEX", "source": f"#{mesh_id}-vtx", "offset": "0"})
            ET.SubElement(t_el, "input", {"semantic": "NORMAL", "source": f"#{mesh_id}-nrm", "offset": "1"})
            ET.SubElement(t_el, "input", {"semantic": "TEXCOORD", "source": f"#{mesh_id}-uv", "offset": "2", "set": "0"})
            ET.SubElement(t_el, "p").text = " ".join(str(idx) for tri in tris for idx in tri)

        lib_vis = ET.SubElement(root, "library_visual_scenes")
        vs = ET.SubElement(lib_vis, "visual_scene", {"id": "Scene", "name": "Scene"})
        node = ET.SubElement(vs, "node", {"id": mesh_id, "name": mesh_id})
        ig = ET.SubElement(node, "instance_geometry", {"url": f"#{mesh_id}"})
        bm = ET.SubElement(ig, "bind_material")
        tc = ET.SubElement(bm, "technique_common")
        for m in used_mats:
            ET.SubElement(tc, "instance_material", {"symbol": m, "target": f"#{m}"})

        sc = ET.SubElement(root, "scene")
        ET.SubElement(sc, "instance_visual_scene", {"url": "#Scene"})

        tree = ET.ElementTree(root)
        ET.indent(tree, space="  ")
        tree.write(path, encoding="utf-8", xml_declaration=True)
        return self.tri_count


# ---------------------------------------------------------------------------
# Robot Arm Link Builders (in exact URDF link coordinates)
# ---------------------------------------------------------------------------
def build_base_link() -> MeshBuilder:
    m = MeshBuilder()
    # Heavy chamfered mounting flange (z=0..0.022)
    m.add_frustum("gunmetal_steel", 0.114, 0.106, 0.022, segs=16, smooth=False, xf=mat_translate(0, 0, 0.011))
    m.add_bolt_ring("brushed_titanium", 0.098, 0.024, count=8, bolt_r=0.005, bolt_h=0.006)
    # Main tapered turret housing (z=0.022..0.104)
    m.add_frustum("matte_obsidian", 0.088, 0.076, 0.082, segs=24, smooth=True, xf=mat_translate(0, 0, 0.063))
    # Rear power/EtherCAT cable gland box (-X side)
    m.add_chamfer_box("gunmetal_steel", 0.044, 0.056, 0.048, bevel=0.005, xf=mat_translate(-0.074, 0, 0.048))
    m.add_frustum("rubber_grip", 0.012, 0.012, 0.026, segs=10, xf=mat_translate(-0.098, 0, 0.044) @ mat_rot_y(math.pi * 0.5))
    # Glowing cyan status ring + top brushed titanium bearing collar (z=0.104..0.120)
    m.add_frustum("led_cyan", 0.077, 0.077, 0.005, segs=24, smooth=True, xf=mat_translate(0, 0, 0.1065))
    m.add_beveled_cylinder("brushed_titanium", 0.072, 0.011, bevel=0.003, segs=24, xf=mat_translate(0, 0, 0.1145))
    return m


def build_link1() -> MeshBuilder:
    m = MeshBuilder()
    # Rotating waist collar (z=0..0.042)
    m.add_beveled_cylinder("anodized_cobalt", 0.064, 0.042, bevel=0.005, segs=22, xf=mat_translate(0, 0, 0.021))
    # Dual-cheek shoulder yoke spanning z=0.036..0.132, with joint2 pivot at (0, 0, 0.10)
    for sign in (-1.0, 1.0):
        m.add_chamfer_box("matte_obsidian", 0.096, 0.024, 0.076, bevel=0.006, xf=mat_translate(0, sign * 0.048, 0.074))
        m.add_chamfer_box("anodized_cobalt", 0.082, 0.008, 0.062, bevel=0.003, xf=mat_translate(0, sign * 0.061, 0.076))
    # Shoulder harmonic drive drum centered on joint2 (0, 0, 0.10), axis Y
    rot_y = mat_translate(0, 0, 0.10) @ mat_rot_x(math.pi * 0.5)
    m.add_beveled_cylinder("gunmetal_steel", 0.046, 0.134, bevel=0.004, segs=20, xf=rot_y)
    m.add_beveled_cylinder("brushed_titanium", 0.036, 0.146, bevel=0.003, segs=20, xf=rot_y)
    m.add_frustum("led_cyan", 0.047, 0.047, 0.004, segs=20, xf=mat_translate(0, 0.056, 0.10) @ mat_rot_x(math.pi * 0.5))
    m.add_bolt_ring("matte_obsidian", 0.024, 0.074, count=6, bolt_r=0.0032, bolt_h=0.003, xf=rot_y)
    return m


def build_link2() -> MeshBuilder:
    m = MeshBuilder()
    # Shoulder hub at z=0 (centered on joint2)
    m.add_beveled_cylinder("brushed_titanium", 0.038, 0.074, bevel=0.004, segs=18, xf=mat_rot_x(math.pi * 0.5))
    # Tapered aerospace dual-spar upper arm (z=0.02..0.33)
    m.add_chamfer_box("matte_obsidian", 0.058, 0.052, 0.30, bevel=0.008, xf=mat_translate(0, 0, 0.175))
    # Brushed titanium side armor rails
    for sign in (-1.0, 1.0):
        m.add_chamfer_box("brushed_titanium", 0.036, 0.008, 0.24, bevel=0.003, xf=mat_translate(0, sign * 0.028, 0.175))
    # Cobalt front/rear spine accent plates
    m.add_chamfer_box("anodized_cobalt", 0.008, 0.038, 0.21, bevel=0.003, xf=mat_translate(0.030, 0, 0.175))
    m.add_chamfer_box("anodized_cobalt", 0.008, 0.038, 0.21, bevel=0.003, xf=mat_translate(-0.030, 0, 0.175))
    # Elbow harmonic drive drum centered on joint3 (0, 0, 0.35), axis Y
    elb_xf = mat_translate(0, 0, 0.35) @ mat_rot_x(math.pi * 0.5)
    m.add_beveled_cylinder("gunmetal_steel", 0.044, 0.092, bevel=0.004, segs=20, xf=elb_xf)
    m.add_beveled_cylinder("brushed_titanium", 0.033, 0.102, bevel=0.003, segs=20, xf=elb_xf)
    m.add_frustum("led_cyan", 0.045, 0.045, 0.004, segs=20, xf=mat_translate(0, 0.042, 0.35) @ mat_rot_x(math.pi * 0.5))
    return m


def build_link3() -> MeshBuilder:
    m = MeshBuilder()
    # Forearm oriented along +X (x=0..0.20)
    rot_x = mat_rot_y(math.pi * 0.5)
    # Elbow clevis collar
    m.add_beveled_cylinder("matte_obsidian", 0.036, 0.064, bevel=0.004, segs=18, xf=mat_rot_x(math.pi * 0.5))
    # Tapered forearm housing
    m.add_chamfer_box("matte_obsidian", 0.165, 0.056, 0.058, bevel=0.007, xf=mat_translate(0.095, 0, 0))
    m.add_chamfer_box("anodized_cobalt", 0.130, 0.044, 0.012, bevel=0.003, xf=mat_translate(0.095, 0, 0.031))
    m.add_chamfer_box("brushed_titanium", 0.140, 0.064, 0.022, bevel=0.004, xf=mat_translate(0.095, 0, 0))
    # Roll bearing ring at x=0.20
    m.add_beveled_cylinder("gunmetal_steel", 0.038, 0.022, bevel=0.003, segs=20, xf=mat_translate(0.189, 0, 0) @ rot_x)
    m.add_frustum("led_cyan", 0.039, 0.039, 0.003, segs=20, xf=mat_translate(0.179, 0, 0) @ rot_x)
    return m


def build_link4() -> MeshBuilder:
    m = MeshBuilder()
    rot_x = mat_rot_y(math.pi * 0.5)
    # Forearm roll sleeve along +X (x=0..0.15)
    m.add_beveled_cylinder("brushed_titanium", 0.033, 0.095, bevel=0.004, segs=18, xf=mat_translate(0.052, 0, 0) @ rot_x)
    m.add_beveled_cylinder("gunmetal_steel", 0.035, 0.018, bevel=0.002, segs=18, xf=mat_translate(0.014, 0, 0) @ rot_x)
    m.add_beveled_cylinder("gunmetal_steel", 0.035, 0.014, bevel=0.002, segs=18, xf=mat_translate(0.088, 0, 0) @ rot_x)
    # Wrist pitch clevis arms bracketing joint5 at (0.15, 0, 0)
    for sign in (-1.0, 1.0):
        m.add_chamfer_box("matte_obsidian", 0.064, 0.012, 0.050, bevel=0.004, xf=mat_translate(0.128, sign * 0.030, 0))
    m.add_beveled_cylinder("gunmetal_steel", 0.028, 0.072, bevel=0.003, segs=18, xf=mat_translate(0.15, 0, 0) @ mat_rot_x(math.pi * 0.5))
    return m


def build_link5() -> MeshBuilder:
    m = MeshBuilder()
    rot_x = mat_rot_y(math.pi * 0.5)
    # Wrist pitch actuator centered at (0, 0, 0) -> (0.10, 0, 0)
    m.add_beveled_cylinder("anodized_cobalt", 0.030, 0.048, bevel=0.004, segs=18, xf=mat_rot_x(math.pi * 0.5))
    m.add_chamfer_box("matte_obsidian", 0.082, 0.044, 0.046, bevel=0.006, xf=mat_translate(0.048, 0, 0))
    m.add_beveled_cylinder("brushed_titanium", 0.029, 0.018, bevel=0.003, segs=18, xf=mat_translate(0.091, 0, 0) @ rot_x)
    return m


def build_link6() -> MeshBuilder:
    m = MeshBuilder()
    rot_x = mat_rot_y(math.pi * 0.5)
    # Wrist roll rotor + ISO tool changer flange (x=0..0.08)
    m.add_beveled_cylinder("gunmetal_steel", 0.027, 0.056, bevel=0.003, segs=18, xf=mat_translate(0.030, 0, 0) @ rot_x)
    m.add_frustum("led_cyan", 0.028, 0.028, 0.003, segs=18, xf=mat_translate(0.059, 0, 0) @ rot_x)
    # ISO tool changer flange
    m.add_beveled_cylinder("brushed_titanium", 0.032, 0.018, bevel=0.003, segs=18, xf=mat_translate(0.070, 0, 0) @ rot_x)
    m.add_bolt_ring("matte_obsidian", 0.022, 0.009, count=6, bolt_r=0.0025, bolt_h=0.003, xf=mat_translate(0.070, 0, 0) @ rot_x)
    return m


def build_ee_link() -> MeshBuilder:
    m = MeshBuilder()
    # 2-finger parallel servo gripper centered around (0, 0, 0) = ee_link
    m.add_chamfer_box("matte_obsidian", 0.038, 0.072, 0.040, bevel=0.005, xf=mat_translate(0.010, 0, 0))
    m.add_chamfer_box("brushed_titanium", 0.014, 0.082, 0.028, bevel=0.003, xf=mat_translate(0.026, 0, 0))
    # Twin articulated parallel fingers extending along +X
    for sign in (-1.0, 1.0):
        # Finger base carriage
        m.add_chamfer_box("gunmetal_steel", 0.024, 0.012, 0.024, bevel=0.002, xf=mat_translate(0.038, sign * 0.026, 0))
        # Tapered finger blade
        m.add_chamfer_box("brushed_titanium", 0.046, 0.009, 0.018, bevel=0.002, xf=mat_translate(0.064, sign * 0.023, 0))
        # Safety amber outer accent strip
        m.add_chamfer_box("safety_amber", 0.034, 0.003, 0.010, bevel=0.001, xf=mat_translate(0.060, sign * 0.0285, 0))
        # High-friction rubber grip pad on inner face
        m.add_chamfer_box("rubber_grip", 0.028, 0.004, 0.015, bevel=0.001, xf=mat_translate(0.072, sign * 0.0175, 0))
    return m


def build_wrist_cam_link() -> MeshBuilder:
    m = MeshBuilder()
    rot_x = mat_rot_y(math.pi * 0.5)
    # Compact stereo camera pod; +X lens face stays flush at x<=0.016 so FOV is 100% clear!
    m.add_chamfer_box("gunmetal_steel", 0.030, 0.064, 0.028, bevel=0.004, xf=mat_translate(-0.002, 0, 0))
    # Recessed dark optical faceplate
    m.add_chamfer_box("matte_obsidian", 0.004, 0.056, 0.022, bevel=0.001, xf=mat_translate(0.013, 0, 0))
    # Central main lens barrel + glass element
    m.add_ring("brushed_titanium", 0.0095, 0.0065, 0.005, segs=16, xf=mat_translate(0.015, 0, 0) @ rot_x)
    m.add_frustum("optical_glass", 0.0065, 0.0065, 0.002, segs=16, xf=mat_translate(0.0155, 0, 0) @ rot_x)
    # Dual stereo auxiliary IR/depth lenses
    for sign in (-1.0, 1.0):
        m.add_ring("brushed_titanium", 0.0052, 0.0034, 0.004, segs=12, xf=mat_translate(0.015, sign * 0.019, 0) @ rot_x)
        m.add_frustum("optical_glass", 0.0034, 0.0034, 0.002, segs=12, xf=mat_translate(0.0155, sign * 0.019, 0) @ rot_x)
    # Teal power indicator LED on top-right
    m.add_box("led_teal", 0.003, 0.006, 0.003, xf=mat_translate(0.014, -0.023, 0.008))
    # Angled strut connecting cleanly down toward link6
    m.add_chamfer_box("matte_obsidian", 0.018, 0.022, 0.028, bevel=0.003, xf=mat_translate(-0.008, 0, -0.024) @ mat_rot_y(-0.25))
    return m


# ---------------------------------------------------------------------------
# Environment & Workcell Mesh Builders
# ---------------------------------------------------------------------------
def build_pedestal(z_offset: float = 0.0) -> MeshBuilder:
    """Pedestal spanning [-0.39, +0.39] when z_offset=0 (Gazebo pose z=0.39 -> top at 0.78)."""
    m = MeshBuilder()
    t = lambda z: mat_translate(0, 0, z + z_offset)
    # Bolted octagonal baseplate
    m.add_frustum("gunmetal_steel", 0.215, 0.205, 0.028, segs=8, smooth=False, xf=t(-0.376))
    m.add_bolt_ring("brushed_titanium", 0.175, -0.360 + z_offset, count=8, bolt_r=0.008, bolt_h=0.008)
    # 4 structural gusset fins
    for i in range(4):
        ang = i * math.pi * 0.5 + math.pi * 0.25
        g_xf = mat_translate(0, 0, z_offset) @ mat_rot_z(ang) @ mat_translate(0.145, 0, -0.30)
        m.add_chamfer_box("matte_obsidian", 0.08, 0.016, 0.13, bevel=0.003, xf=g_xf)
    # Fluted dark-steel main column
    m.add_frustum("matte_obsidian", 0.118, 0.110, 0.70, segs=16, smooth=True, xf=t(-0.02))
    # Front status panel with glowing cyan LED bar
    m.add_chamfer_box("gunmetal_steel", 0.022, 0.11, 0.18, bevel=0.004, xf=mat_translate(0.112, 0, 0.16 + z_offset))
    m.add_box("led_cyan", 0.006, 0.068, 0.010, xf=mat_translate(0.123, 0, 0.22 + z_offset))
    m.add_box("led_amber", 0.006, 0.016, 0.008, xf=mat_translate(0.123, -0.024, 0.195 + z_offset))
    # Machined titanium top mounting flange (top at exact +0.39)
    m.add_frustum("brushed_titanium", 0.142, 0.135, 0.036, segs=24, smooth=True, xf=t(0.372))
    return m


def build_workbench_frame(z_offset: float = 0.0, x_offset: float = 0.0) -> MeshBuilder:
    """Open-frame industrial aluminum extrusion workbench (0.65 x 0.90, top at +0.39 + z_offset)."""
    m = MeshBuilder()
    # Top slab occupies z = +0.345..+0.390; frame sits below z = +0.345 down to -0.39
    lx, ly = 0.285, 0.410
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            px, py = x_offset + sx * lx, sy * ly
            # Leveling foot pad
            m.add_frustum("rubber_grip", 0.028, 0.024, 0.020, segs=12, xf=mat_translate(px, py, -0.380 + z_offset))
            # Extrusion leg
            m.add_chamfer_box("gunmetal_steel", 0.044, 0.044, 0.715, bevel=0.004, xf=mat_translate(px, py, -0.012 + z_offset))
    # Lower horizontal crossbars (z = -0.24)
    for sy in (-1.0, 1.0):
        m.add_chamfer_box("gunmetal_steel", 0.54, 0.036, 0.036, bevel=0.003, xf=mat_translate(x_offset, sy * ly, -0.24 + z_offset))
    for sx in (-1.0, 1.0):
        m.add_chamfer_box("gunmetal_steel", 0.036, 0.78, 0.036, bevel=0.003, xf=mat_translate(x_offset + sx * lx, 0, -0.24 + z_offset))
    # Lower equipment shelf + power/control unit with LEDs
    m.add_chamfer_box("matte_obsidian", 0.54, 0.78, 0.018, bevel=0.003, xf=mat_translate(x_offset, 0, -0.215 + z_offset))
    m.add_chamfer_box("gunmetal_steel", 0.24, 0.30, 0.12, bevel=0.006, xf=mat_translate(x_offset, -0.10, -0.145 + z_offset))
    m.add_box("led_cyan", 0.005, 0.040, 0.008, xf=mat_translate(x_offset - 0.121, -0.16, -0.125 + z_offset))
    m.add_box("led_teal", 0.005, 0.014, 0.008, xf=mat_translate(x_offset - 0.121, -0.11, -0.125 + z_offset))
    # Upper perimeter frame skirt + front safety-amber trim rail
    for sy in (-1.0, 1.0):
        m.add_chamfer_box("matte_obsidian", 0.62, 0.038, 0.055, bevel=0.004, xf=mat_translate(x_offset, sy * ly, 0.315 + z_offset))
    for sx in (-1.0, 1.0):
        m.add_chamfer_box("matte_obsidian", 0.038, 0.86, 0.055, bevel=0.004, xf=mat_translate(x_offset + sx * lx, 0, 0.315 + z_offset))
    m.add_box("safety_amber", 0.006, 0.80, 0.012, xf=mat_translate(x_offset - 0.312, 0, 0.320 + z_offset))
    return m


def build_workbench_top(z_offset: float = 0.0, x_offset: float = 0.0) -> MeshBuilder:
    """UV-mapped optical breadboard slab (0.65 x 0.90 x 0.045, top at +0.39 + z_offset)."""
    m = MeshBuilder()
    # Top at 0.390, bottom at 0.345 -> center at 0.3675
    m.add_box("brushed_titanium", 0.65, 0.90, 0.045, xf=mat_translate(x_offset, 0, 0.3675 + z_offset), uv_scale=(2.0, 2.8))
    return m


def build_lab_floor() -> MeshBuilder:
    m = MeshBuilder()
    m.add_quad("lab_floor_mat", (-10, -10, 0), (10, -10, 0), (10, 10, 0), (-10, 10, 0),
               (0, 0), (20, 0), (20, 20), (0, 20))
    return m


def build_lab_wall_panel() -> MeshBuilder:
    m = MeshBuilder()
    # Vertical panel 5.0m wide (Y) x 3.0m tall (Z) facing -X
    m.add_box("lab_wall_mat", 0.08, 5.0, 3.0, xf=mat_translate(0, 0, 1.5), uv_scale=(4.0, 2.0))
    return m


def build_safety_perimeter(z: float = 0.002) -> MeshBuilder:
    """Thin flat rectangular floor safety border framing pedestal + workbench."""
    m = MeshBuilder()
    w = 0.075
    x0, x1 = -0.45, 1.18
    y0, y1 = -0.68, 0.68
    # 4 border strips
    m.add_quad("hazard_mat", (x0, y0, z), (x1, y0, z), (x1, y0 + w, z), (x0, y0 + w, z), (0, 0), (8, 0), (8, 0.5), (0, 0.5))
    m.add_quad("hazard_mat", (x0, y1 - w, z), (x1, y1 - w, z), (x1, y1, z), (x0, y1, z), (0, 0), (8, 0), (8, 0.5), (0, 0.5))
    m.add_quad("hazard_mat", (x0, y0 + w, z), (x0 + w, y0 + w, z), (x0 + w, y1 - w, z), (x0, y1 - w, z), (0, 0), (0.5, 0), (0.5, 6), (0, 6))
    m.add_quad("hazard_mat", (x1 - w, y0 + w, z), (x1, y0 + w, z), (x1, y1 - w, z), (x1 - w, y1 - w, z), (0, 0), (0.5, 0), (0.5, 6), (0, 6))
    return m


def build_target_cube(mat: str, size: float) -> MeshBuilder:
    m = MeshBuilder()
    m.add_chamfer_box(mat, size, size, size, bevel=size * 0.12)
    m.add_chamfer_box("brushed_titanium", size * 0.55, size * 1.03, size * 0.14, bevel=0.002)
    m.add_chamfer_box("brushed_titanium", size * 1.03, size * 0.55, size * 0.14, bevel=0.002)
    return m


def build_target_canister() -> MeshBuilder:
    m = MeshBuilder()
    m.add_beveled_cylinder("emerald_metal", 0.035, 0.090, bevel=0.004, segs=20)
    m.add_ring("brushed_titanium", 0.0365, 0.033, 0.010, segs=20, xf=mat_translate(0, 0, 0.028))
    m.add_ring("brushed_titanium", 0.0365, 0.033, 0.010, segs=20, xf=mat_translate(0, 0, -0.028))
    m.add_frustum("led_teal", 0.016, 0.016, 0.003, segs=16, xf=mat_translate(0, 0, 0.045))
    return m


def build_target_pad() -> MeshBuilder:
    m = MeshBuilder()
    m.add_beveled_cylinder("matte_obsidian", 0.085, 0.010, bevel=0.002, segs=24)
    m.add_ring("safety_amber", 0.072, 0.056, 0.003, segs=24, xf=mat_translate(0, 0, 0.005))
    m.add_frustum("led_amber", 0.026, 0.026, 0.003, segs=20, xf=mat_translate(0, 0, 0.005))
    return m


def build_parts_tray() -> MeshBuilder:
    m = MeshBuilder()
    # Compact divided tabletop tray (0.14 x 0.20 x 0.024), bottom at z=0
    m.add_chamfer_box("matte_obsidian", 0.14, 0.20, 0.008, bevel=0.002, xf=mat_translate(0, 0, 0.004))
    for sx in (-1.0, 1.0):
        m.add_chamfer_box("gunmetal_steel", 0.012, 0.20, 0.022, bevel=0.002, xf=mat_translate(sx * 0.064, 0, 0.013))
    for sy in (-1.0, 0.0, 1.0):
        m.add_chamfer_box("gunmetal_steel", 0.14, 0.012, 0.022, bevel=0.002, xf=mat_translate(0, sy * 0.094 if sy != 0 else 0.0, 0.013))
    return m


def build_rviz_workcell_stage() -> MeshBuilder:
    """Combined visual-only studio stage in base_link coordinates (floor at z=-0.78, tabletop at z=0)."""
    m = MeshBuilder()
    # Pedestal (-0.78 .. 0.0)
    ped = build_pedestal(z_offset=-0.39)
    # Workbench frame + dark anodized top (center x=0.62, top at z=0.0)
    wb_frame = build_workbench_frame(z_offset=-0.39, x_offset=0.62)
    wb_top = build_workbench_top(z_offset=-0.39, x_offset=0.62)
    # Safety perimeter on floor z = -0.778
    haz = build_safety_perimeter(z=-0.778)
    # Tabletop target props matching teleop_arena.sdf positions (shifted by z=-0.78)
    red = build_target_cube("crimson_metal", 0.07)
    grn = build_target_canister()
    blu = build_target_cube("cobalt_payload", 0.065)
    pad = build_target_pad()
    tray = build_parts_tray()

    def merge(src: MeshBuilder, xf: Mat4 | None = None, override_mat: str | None = None) -> None:
        for mat, tris in src.tris_by_mat.items():
            target_mat = override_mat or mat
            for (ip0, in0, iu0, ip1, in1, iu1, ip2, in2, iu2) in tris:
                m.add_tri(
                    target_mat,
                    src.positions[ip0], src.positions[ip1], src.positions[ip2],
                    src.normals[in0], src.normals[in1], src.normals[in2],
                    src.uvs[iu0], src.uvs[iu1], src.uvs[iu2],
                    xf=xf,
                )

    merge(ped)
    merge(wb_frame)
    merge(wb_top, override_mat="gunmetal_steel")
    merge(haz, override_mat="safety_amber")
    merge(red, xf=mat_translate(0.52, 0.16, 0.035) @ mat_rot_z(0.25))
    merge(grn, xf=mat_translate(0.58, -0.15, 0.045))
    merge(blu, xf=mat_translate(0.70, 0.02, 0.0325) @ mat_rot_z(-0.4))
    merge(pad, xf=mat_translate(0.46, -0.02, 0.005))
    merge(tray, xf=mat_translate(0.83, -0.33, 0.0))
    return m


def main() -> None:
    tex_files = generate_textures()
    arm_builders = {
        "base_link.dae": build_base_link(),
        "link1.dae": build_link1(),
        "link2.dae": build_link2(),
        "link3.dae": build_link3(),
        "link4.dae": build_link4(),
        "link5.dae": build_link5(),
        "link6.dae": build_link6(),
        "ee_link.dae": build_ee_link(),
        "wrist_cam_link.dae": build_wrist_cam_link(),
    }
    env_builders = {
        "pedestal.dae": build_pedestal(0.0),
        "workbench_frame.dae": build_workbench_frame(0.0, 0.0),
        "workbench_top.dae": build_workbench_top(0.0, 0.0),
        "lab_floor.dae": build_lab_floor(),
        "lab_wall_panel.dae": build_lab_wall_panel(),
        "safety_perimeter.dae": build_safety_perimeter(0.002),
        "target_cube_red.dae": build_target_cube("crimson_metal", 0.07),
        "target_canister_green.dae": build_target_canister(),
        "target_cube_blue.dae": build_target_cube("cobalt_payload", 0.065),
        "target_pad_amber.dae": build_target_pad(),
        "parts_tray.dae": build_parts_tray(),
        "rviz_workcell_stage.dae": build_rviz_workcell_stage(),
    }

    arm_tris = 0
    for name, builder in arm_builders.items():
        arm_tris += builder.write_dae(ARM_MESH_DIR / name, mesh_id=name.replace(".dae", ""))

    env_tris = 0
    for name, builder in env_builders.items():
        env_tris += builder.write_dae(ENV_MESH_DIR / name, mesh_id=name.replace(".dae", ""))

    total_bytes = sum(f.stat().st_size for f in tex_files)
    total_bytes += sum((ARM_MESH_DIR / n).stat().st_size for n in arm_builders)
    total_bytes += sum((ENV_MESH_DIR / n).stat().st_size for n in env_builders)

    print(f"Generated {len(tex_files)} textures, {len(arm_builders)} arm meshes ({arm_tris} tris), "
          f"{len(env_builders)} env meshes ({env_tris} tris).")
    print(f"Total asset footprint: {total_bytes / 1024.0:.1f} KB ({total_bytes / (1024.0 * 1024.0):.2f} MB)")


if __name__ == "__main__":
    main()
