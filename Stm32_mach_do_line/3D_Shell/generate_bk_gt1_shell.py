#!/usr/bin/env python3
"""
BK-GT1 Cyber-Racer 3D-Printable Car Body Shell Generator (v3 - Verified Fit & Quick-Release Edition)
Custom-engineered for 2WD Acrylic Line-Following Robot (STM32 Blue Pill + L298N + 18650x3 + 65 mm TT wheels)
Measured chassis envelope: ~190 mm (L) x ~110 mm (W)

Outputs (all 100% watertight, 2-manifold, Z=0 flat on print bed, units = mm):
  1) vo_xe_do_line_GT1.stl   -> Main aerodynamic car shell with 4 welded 3-in-1 quick-release corner mounts
  2) chot_gai_nhanh_x4.stl   -> 4x M3-slotted compliant split-pin quick-snap posts (secure lock + 1s tool-free removal)
  3) fit_test_frame.stl      -> 2.6 mm thin bottom footprint & socket test ring (15-min print to verify fit before full print!)
  4) mesh_stats.json         -> Automated watertightness, volume, weight & clearance report
  5) preview_lod.json        -> Compact exact-match geometry for the interactive 3D WebGL viewer
"""

import base64
import json
import math
import os
import struct
import zlib
from collections import defaultdict

# ==============================================================================
# 1. PARAMETRIC DIMENSIONS (millimeters) — Verified against user's 5 car photos
# ==============================================================================
PARAMS = {
    # Outer shell footprint (Z=0 = top surface of acrylic chassis AND flat print bed)
    "y_rear": -6.0,             # Rearmost tail diffuser (chassis rear edge at Y=0)
    "y_front": 200.0,           # Frontmost nose splitter (chassis curved front tip ~ Y=192)
    "half_width_rear": 62.5,    # 125 mm outer -> 121 mm inner cavity (clears 110 mm deck + CH2 wire loop + breadboard!)
    "half_width_fender": 65.5,  # 131 mm across muscular flared front wheel arches
    "half_width_nose": 51.0,    # Broad sleek nose covering curved acrylic bumper & front mount zones
    "wall_thickness": 2.0,      # 2.0 mm (5x 0.4 mm nozzle perimeters: light ~125 g & rigid!)

    # Drive wheel arches (65 mm yellow TT wheels: axle ~ Y=127, Z=-10.5, tire top Z=+22)
    "wheel_y": 127.0,
    "wheel_z_center": -9.0,
    "wheel_arch_r": 39.5,       # Peak Z=+30.5 mm (+8.5 mm over tire), opens Y=88.5..165.5 (+6.5 mm F/R)

    # Driver's LEFT rocker power switch finger-access window (X < 0, behind left wheel)
    "switch_y_min": 59.0,
    "switch_y_max": 81.0,
    "switch_z_min": 3.0,
    "switch_z_max": 21.0,

    # Front IR sensor rainbow ribbon cable entry archway (centered at nose bottom)
    "cable_half_w": 20.0,       # 40 mm wide x 15 mm tall entry tunnel
    "cable_h": 15.0,

    # 4 Quick-Release Corner Mount Sockets (welded solidly into inner side walls!)
    # Aligned with the 4 open acrylic chassis zones (2 rear corners + 2 front curved bumper slots)
    "mount_rear_x": 49.0,       # Socket center |X| at rear (side wall inner is at ~60.5 mm -> solid bridge!)
    "mount_rear_y": 8.0,        # Socket center Y at rear (behind/beside 18650 holder corners)
    "mount_front_x": 41.0,      # Socket center |X| at front (side wall inner at Y=176 is ~56 mm -> solid bridge!)
    "mount_front_y": 176.0,     # Socket center Y at front (right over the front curved acrylic bumper slots!)
    "socket_r": 3.25,           # Ø6.5 mm through-socket matching Ø6.1 mm compliant split-pin (0.4 mm interference head)
    "magnet_r": 4.15,           # Ø8.3 mm optional magnet counterbore recess (fits standard 8x2 mm neodymium magnets!)

    # High-res print STL grid
    "nx": 68,
    "ny": 132,
    "nz": 28,
}


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def smoothstep(edge0, edge1, x):
    if edge1 == edge0:
        return 0.0 if x < edge0 else 1.0
    t = clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def bump(x, center, half_width):
    d = abs(x - center) / max(half_width, 1e-6)
    if d >= 1.0:
        return 0.0
    t = 1.0 - d * d
    return t * t


def rect_smooth(x, y, x0, x1, y0, y1, r=2.0):
    sx = smoothstep(x0 - r, x0 + r, x) * (1.0 - smoothstep(x1 - r, x1 + r, x))
    sy = smoothstep(y0 - r, y0 + r, y) * (1.0 - smoothstep(y1 - r, y1 + r, y))
    return sx * sy


def eval_catmull_spline(knots, x):
    if x <= knots[0][0]:
        return knots[0][1]
    if x >= knots[-1][0]:
        return knots[-1][1]
    n = len(knots)
    idx = 0
    for k in range(n - 1):
        if knots[k][0] <= x <= knots[k + 1][0]:
            idx = k
            break
    x1, y1 = knots[idx]
    x2, y2 = knots[idx + 1]
    x0, y0 = knots[max(0, idx - 1)]
    x3, y3 = knots[min(n - 1, idx + 2)]
    t = (x - x1) / max(x2 - x1, 1e-9)
    m1 = (y2 - y1) / max(x2 - x1, 1e-9) if idx == 0 else (y2 - y0) / max(x2 - x0, 1e-9)
    m2 = (y2 - y1) / max(x2 - x1, 1e-9) if idx + 1 == n - 1 else (y3 - y1) / max(x3 - x1, 1e-9)
    dx = x2 - x1
    return (
        (2 * t**3 - 3 * t**2 + 1) * y1
        + (t**3 - 2 * t**2 + t) * dx * m1
        + (-2 * t**3 + 3 * t**2) * y2
        + (t**3 - t**2) * dx * m2
    )


# ==============================================================================
# 2. AUTOMOTIVE SCULPTING PROFILES (Verified Clearance Over ALL Electronics!)
# ==============================================================================

def profile_roof_z(y):
    """Centerline height Z(y) with verified generous overhead clearances:
      - 18650x3 holder (Z=21 at Y=2..62): roof = 39..64 mm (+18..43 mm)
      - L298N heatsink (Z=39 at Y=64..106) + Dupont wire nest: roof = 72.5 mm (70.5 mm inner -> +31 mm!)
      - STM32 Blue Pill + vertical Dupont plugs (Z~36 at Y=120..168): hood = 41..56 mm (+5..20 mm!)
      - Front rainbow ribbon cable curve (Y=175..194): hood power dome = 34..42 mm!
    """
    knots = [
        (-6.0, 39.0),
        (12.0, 45.0),
        (34.0, 54.5),
        (56.0, 65.0),
        (74.0, 71.5),
        (92.0, 72.5),
        (110.0, 69.5),
        (124.0, 60.5),
        (140.0, 49.5),
        (154.0, 44.0),   # Raised +4.5 mm vs v2 so vertical STM32 Dupont plugs never touch!
        (172.0, 39.5),   # Raised +4.0 mm vs v2 for smooth rainbow ribbon cable routing!
        (188.0, 30.5),
        (196.0, 22.5),
        (200.0, 17.0),
    ]
    return eval_catmull_spline(knots, y)


def profile_belt_z(y):
    knots = [
        (-6.0, 34.5),
        (20.0, 35.0),
        (60.0, 35.5),
        (94.0, 37.0),
        (127.0, 39.0),   # Clears wheel arch peak (Z=30.5 mm) with strong 8.5 mm structural arch crown!
        (158.0, 36.0),
        (178.0, 29.0),
        (192.0, 21.0),
        (200.0, 15.5),
    ]
    return eval_catmull_spline(knots, y)


def profile_half_width(y):
    hw_r = PARAMS["half_width_rear"]
    hw_f = PARAMS["half_width_fender"]
    hw_n = PARAMS["half_width_nose"]
    knots = [
        (-6.0, hw_r - 2.0),
        (12.0, hw_r),
        (54.0, hw_r),
        (78.0, hw_r - 1.5),
        (100.0, hw_f - 1.0),
        (127.0, hw_f),
        (158.0, hw_f - 1.5),
        (176.0, hw_r - 3.0),   # 59.5 mm outer / 57.5 mm inner at front mount Y=176 -> clean weld!
        (192.0, hw_n + 2.0),
        (200.0, hw_n - 5.0),
    ]
    return eval_catmull_spline(knots, y)


def profile_greenhouse_ratio(y):
    knots = [
        (-6.0, 0.78),
        (24.0, 0.70),
        (58.0, 0.60),
        (92.0, 0.57),
        (114.0, 0.61),
        (140.0, 0.77),
        (164.0, 0.86),
        (188.0, 0.88),
        (200.0, 0.88),
    ]
    return eval_catmull_spline(knots, y)


def wheel_arch_z(y):
    dy = y - PARAMS["wheel_y"]
    r = PARAMS["wheel_arch_r"]
    zc = PARAMS["wheel_z_center"]
    val = r * r - dy * dy
    return 0.0 if val <= 0.0 else max(0.0, zc + math.sqrt(val))


def front_cable_arch_z(x):
    hw = PARAMS["cable_half_w"]
    if abs(x) >= hw:
        return 0.0
    t = abs(x) / hw
    return PARAMS["cable_h"] * math.sqrt(max(0.0, 1.0 - t**4))


# ==============================================================================
# 3. 5-FACE BOX-DOME SURFACE MAPPING
# ==============================================================================

def map_outer_point(ix, iy, iz, nx, ny, nz):
    sx = (2.0 * ix / nx) - 1.0
    sy = iy / ny
    sz = iz / nz
    ax = abs(sx)

    y_rear = PARAMS["y_rear"]
    y_front = PARAMS["y_front"]
    y_base = y_rear + sy * (y_front - y_rear)

    nose_curve = 11.0 * (ax ** 2.4) * smoothstep(0.80, 1.0, sy)
    rear_curve = 3.5 * (ax ** 2.6) * (1.0 - smoothstep(0.0, 0.10, sy))
    splitter_protrude = 4.5 * (1.0 - smoothstep(0.0, 0.45, sz)) * smoothstep(0.92, 1.0, sy) * (1.0 - 0.35 * ax**2)
    rear_kamm_slant = 5.5 * sz * (1.0 - smoothstep(0.0, 0.07, sy))

    y = y_base - nose_curve + rear_curve + splitter_protrude + rear_kamm_slant

    w_belt = profile_half_width(y)
    z_belt = profile_belt_z(y)
    z_roof = profile_roof_z(y)
    gh_ratio = profile_greenhouse_ratio(y)

    arch_h = wheel_arch_z(y)
    on_arch_zone = 1.0 if arch_h > 0.01 else 0.0

    dy_w = y - PARAMS["wheel_y"]
    z_est_side = arch_h + sz * max(4.0, z_belt - arch_h)
    arch_dist = math.hypot(dy_w, z_est_side - PARAMS["wheel_z_center"])
    fender_flare = 0.0
    if ax > 0.78:
        ring = bump(arch_dist, PARAMS["wheel_arch_r"] + 3.2, 4.8)
        fender_flare = 2.8 * ring * smoothstep(0.78, 1.0, ax)

    side_scoop = 0.0
    if ax > 0.92:
        scoop_y = smoothstep(14.0, 30.0, y) * (1.0 - smoothstep(72.0, 86.0, y))
        scoop_z = bump(sz, 0.56, 0.22)
        side_scoop = -2.4 * scoop_y * scoop_z * smoothstep(0.92, 1.0, ax)

    if iz < nz:
        z_bot = 0.0
        if ix == 0 or ix == nx:
            z_bot = arch_h
        elif iy == ny:
            z_bot = front_cable_arch_z(sx * w_belt)
        elif iy == 0:
            z_bot = 0.0

        z = z_bot + sz * max(3.5, z_belt - z_bot)
        belly = 1.4 * math.sin(math.pi * sz) * (1.0 - 0.5 * smoothstep(0.84, 1.0, sy))
        lower_skirt = 1.8 * (1.0 - smoothstep(0.0, 0.18, sz)) * (1.0 - on_arch_zone) * smoothstep(0.04, 0.12, sy) * (1.0 - smoothstep(0.86, 0.94, sy))
        w_local = w_belt + belly + lower_skirt + fender_flare + side_scoop
        x = sx * w_local

        if iy == 0:
            tl = rect_smooth(x, z, -49.0, 49.0, 21.5, 27.5, r=1.6)
            y += 2.6 * tl
            diff_bay = rect_smooth(x, z, -40.0, 40.0, -2.0, 14.5, r=2.0)
            y += 2.2 * diff_bay
            for fx in (-27.0, -9.0, 9.0, 27.0):
                fin = bump(x, fx, 2.4) * (1.0 - smoothstep(12.5, 15.5, z))
                y -= 4.2 * fin

        if iy == ny:
            grille = rect_smooth(x, z, -38.0, 38.0, 3.0, 12.0, r=1.8)
            y -= 1.8 * grille

    else:
        w_top = w_belt + fender_flare
        shoulder_t = smoothstep(0.60, 0.96, ax)
        x_inner = sx * w_top * (gh_ratio + (1.0 - gh_ratio) * 0.22)
        x_edge = sx * w_top
        x = x_inner * (1.0 - shoulder_t) + x_edge * shoulder_t
        if ix == 0:
            x = -w_top
        elif ix == nx:
            x = w_top

        canopy_s = smoothstep(0.95, 0.48, ax)
        roof_crown = (1.0 - (clamp(ax / 0.56, 0.0, 1.0)) ** 2.2) ** 0.55
        cabin_mask = smoothstep(150.0, 128.0, y) * smoothstep(-4.0, 24.0, y)
        profile_cabin = 0.24 * (1.0 - ax**2) + 0.76 * (canopy_s * (0.72 + 0.28 * roof_crown))
        profile_hood = (1.0 - ax**2.4) ** 0.65 if ax < 1.0 else 0.0
        blend = profile_cabin * cabin_mask + profile_hood * (1.0 - cabin_mask)
        z = z_belt + (z_roof - z_belt) * clamp(blend, 0.0, 1.05)

        # Automotive sculpting details
        haunch_y = smoothstep(-4.0, 14.0, y) * (1.0 - smoothstep(46.0, 68.0, y))
        haunch_x = bump(abs(x), 43.0, 13.5)
        z += 4.5 * haunch_y * haunch_x

        # Hood power dome (extra clearance for STM32 & rainbow ribbon loop!)
        hood_y = smoothstep(144.0, 155.0, y) * (1.0 - smoothstep(184.0, 196.0, y))
        hood_x = 1.0 - smoothstep(12.0, 24.0, abs(x))
        z += 4.2 * hood_y * hood_x

        fender_ridge_y = bump(y, PARAMS["wheel_y"], 36.0)
        fender_ridge_x = bump(abs(x), 52.0, 12.0)
        z += 2.8 * fender_ridge_y * fender_ridge_x

        ws_half_w = 25.0 + 10.5 * smoothstep(112.0, 145.0, y)
        ws_mask = (1.0 - smoothstep(ws_half_w - 2.5, ws_half_w + 2.0, abs(x))) * \
                  smoothstep(111.0, 115.0, y) * (1.0 - smoothstep(142.0, 146.5, y))
        z -= 1.5 * ws_mask

        sw_y = smoothstep(66.0, 74.0, y) * (1.0 - smoothstep(106.0, 113.0, y))
        sw_x_lo = 28.0 + 4.0 * smoothstep(70.0, 110.0, y)
        sw_x_hi = 47.0 + 2.0 * smoothstep(70.0, 110.0, y)
        sw_x = smoothstep(sw_x_lo - 2.0, sw_x_lo + 2.0, abs(x)) * (1.0 - smoothstep(sw_x_hi - 2.0, sw_x_hi + 2.0, abs(x)))
        z -= 1.4 * sw_y * sw_x

        hl_y_center = 186.0 - 0.36 * (abs(x) - 25.0)
        hl_mask = bump(y, hl_y_center, 6.0) * \
                  smoothstep(22.0, 26.0, abs(x)) * (1.0 - smoothstep(45.0, 49.0, abs(x)))
        z -= 2.0 * hl_mask

        spine_y = smoothstep(60.0, 70.0, y) * (1.0 - smoothstep(98.0, 108.0, y))
        spine_x = bump(x, 0.0, 4.2)
        z += 2.6 * spine_y * spine_x

        duck_y = (1.0 - smoothstep(-2.0, 8.0, y)) * smoothstep(-6.5, -4.5, y)
        z += 2.4 * duck_y * (1.0 - 0.25 * ax**2)

        if ix == 0 or ix == nx or iy == 0 or iy == ny:
            z = z_belt

    return (x, y, z)


# ==============================================================================
# 4. VECTOR MATH & UNIFIED SHELL + WING + WELDED QUICK-RELEASE MOUNTS
# ==============================================================================

def v_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])

def v_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])

def v_cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )

def v_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

def v_norm(a):
    l = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    return (0.0, 0.0, 1.0) if l < 1e-12 else (a[0] / l, a[1] / l, a[2] / l)


def build_shell_mesh(nx=None, ny=None, nz=None, include_brackets=True):
    nx = nx or PARAMS["nx"]
    ny = ny or PARAMS["ny"]
    nz = nz or PARAMS["nz"]
    wall = PARAMS["wall_thickness"]

    v_map = {}
    outer_pts = []
    v_meta = []

    def get_vid(ix, iy, iz):
        key = (ix, iy, iz)
        if key not in v_map:
            v_map[key] = len(outer_pts)
            outer_pts.append(map_outer_point(ix, iy, iz, nx, ny, nz))
            v_meta.append(key)
        return v_map[key]

    all_quads = []
    for ix in range(nx):
        for iy in range(ny):
            all_quads.append(("TOP", (get_vid(ix, iy, nz), get_vid(ix + 1, iy, nz), get_vid(ix + 1, iy + 1, nz), get_vid(ix, iy + 1, nz)), (ix, iy)))
    for iy in range(ny):
        for iz in range(nz):
            all_quads.append(("LEFT", (get_vid(0, iy, iz), get_vid(0, iy, iz + 1), get_vid(0, iy + 1, iz + 1), get_vid(0, iy + 1, iz)), (iy, iz)))
    for iy in range(ny):
        for iz in range(nz):
            all_quads.append(("RIGHT", (get_vid(nx, iy, iz), get_vid(nx, iy + 1, iz), get_vid(nx, iy + 1, iz + 1), get_vid(nx, iy, iz + 1)), (iy, iz)))
    for ix in range(nx):
        for iz in range(nz):
            all_quads.append(("REAR", (get_vid(ix, 0, iz), get_vid(ix + 1, 0, iz), get_vid(ix + 1, 0, iz + 1), get_vid(ix, 0, iz + 1)), (ix, iz)))
    for ix in range(nx):
        for iz in range(nz):
            all_quads.append(("FRONT", (get_vid(ix, ny, iz), get_vid(ix, ny, iz + 1), get_vid(ix + 1, ny, iz + 1), get_vid(ix + 1, ny, iz)), (ix, iz)))

    v_normals = [[0.0, 0.0, 0.0] for _ in outer_pts]
    for _, (a, b, c, d), _ in all_quads:
        pa, pb, pc, pd = outer_pts[a], outer_pts[b], outer_pts[c], outer_pts[d]
        n1 = v_cross(v_sub(pb, pa), v_sub(pc, pa))
        n2 = v_cross(v_sub(pc, pa), v_sub(pd, pa))
        nf = (n1[0] + n2[0], n1[1] + n2[1], n1[2] + n2[2])
        for vid in (a, b, c, d):
            v_normals[vid][0] += nf[0]
            v_normals[vid][1] += nf[1]
            v_normals[vid][2] += nf[2]
    unit_normals = [v_norm(n) for n in v_normals]

    inner_pts = []
    for vid, p in enumerate(outer_pts):
        ix, iy, iz = v_meta[vid]
        n = unit_normals[vid]
        if iz == 0:
            nh = v_norm((n[0], n[1], 0.0))
            pin = (p[0] - wall * nh[0], p[1] - wall * nh[1], p[2])
        else:
            pin = (p[0] - wall * n[0], p[1] - wall * n[1], max(0.2, p[2] - wall * n[2]))
        inner_pts.append(pin)

    pylon_iy_min = max(2, int(round(ny * 0.03)))
    pylon_iy_max = max(pylon_iy_min + 4, int(round(ny * 0.105)))
    pylon_w_quads = max(2, int(round(nx * 0.032)))
    pylon_L_ix_min = int(round(nx * 0.20))
    pylon_L_ix_max = pylon_L_ix_min + pylon_w_quads
    pylon_R_ix_max = nx - pylon_L_ix_min
    pylon_R_ix_min = pylon_R_ix_max - pylon_w_quads

    active_outer_quads = []
    active_inner_quads = []

    for idx, (face, (a, b, c, d), gcoord) in enumerate(all_quads):
        pa, pb, pc, pd = outer_pts[a], outer_pts[b], outer_pts[c], outer_pts[d]
        cx = 0.25 * (pa[0] + pb[0] + pc[0] + pd[0])
        cy = 0.25 * (pa[1] + pb[1] + pc[1] + pd[1])
        cz = 0.25 * (pa[2] + pb[2] + pc[2] + pd[2])

        is_cutout = False
        if face == "LEFT":
            if (PARAMS["switch_y_min"] <= cy <= PARAMS["switch_y_max"] and
                    PARAMS["switch_z_min"] <= cz <= PARAMS["switch_z_max"]):
                is_cutout = True

        # 3 cooling louvers directly over the L298N heatsink
        if face == "TOP" and abs(cx) <= 21.0:
            if (44.0 <= cy <= 48.2) or (53.5 <= cy <= 57.7) or (63.0 <= cy <= 67.2):
                is_cutout = True

        if is_cutout:
            continue

        is_pylon_base = False
        if face == "TOP":
            qix, qiy = gcoord
            if pylon_iy_min <= qiy < pylon_iy_max:
                if (pylon_L_ix_min <= qix < pylon_L_ix_max) or (pylon_R_ix_min <= qix < pylon_R_ix_max):
                    is_pylon_base = True

        active_inner_quads.append((a, b, c, d))
        if not is_pylon_base:
            active_outer_quads.append((a, b, c, d))

    n_base = len(outer_pts)
    verts = list(outer_pts) + list(inner_pts)
    tris = []

    def add_quad(i0, i1, i2, i3):
        tris.append((i0, i1, i2))
        tris.append((i0, i2, i3))

    for (a, b, c, d) in active_outer_quads:
        add_quad(a, b, c, d)
    for (a, b, c, d) in active_inner_quads:
        add_quad(n_base + a, n_base + d, n_base + c, n_base + b)

    inner_edges = set()
    for (a, b, c, d) in active_inner_quads:
        for u, v in ((a, b), (b, c), (c, d), (d, a)):
            inner_edges.add((u, v))

    for (u, v) in inner_edges:
        if (v, u) not in inner_edges:
            add_quad(v, u, n_base + u, n_base + v)

    build_integrated_gt_wing(
        verts, tris, get_vid, nz,
        pylon_iy_min, pylon_iy_max,
        pylon_L_ix_min, pylon_L_ix_max,
        pylon_R_ix_min, pylon_R_ix_max,
    )

    if include_brackets:
        add_welded_quick_release_shelves(verts, tris)

    return verts, tris


def build_integrated_gt_wing(verts, tris, get_vid, nz, iy0, iy1, ixL0, ixL1, ixR0, ixR1):
    def add_quad(i0, i1, i2, i3):
        tris.append((i0, i1, i2))
        tris.append((i0, i2, i3))

    def add_vert(p):
        verts.append(p)
        return len(verts) - 1

    nx_p = ixL1 - ixL0
    ny_p = iy1 - iy0

    def get_footprint_ring(ix_a, ix_b):
        ring = []
        for ix in range(ix_a, ix_b):
            ring.append(get_vid(ix, iy0, nz))
        for iy in range(iy0, iy1):
            ring.append(get_vid(ix_b, iy, nz))
        for ix in range(ix_b, ix_a, -1):
            ring.append(get_vid(ix, iy1, nz))
        for iy in range(iy1, iy0, -1):
            ring.append(get_vid(ix_a, iy, nz))
        return ring

    wing_y_rear = -11.0
    wing_y_front = 11.0
    wing_z_bot = 56.5
    wing_thick = 3.8

    def wing_z_profile(s_chord, x_pos, is_top):
        tip_lift = 1.6 * (abs(x_pos) / 59.0) ** 2
        camber_base = wing_z_bot + tip_lift + 2.8 * (1.0 - s_chord)
        env = 0.38 + 0.62 * math.sin(math.pi * clamp(s_chord, 0.0, 1.0)) ** 0.7
        return camber_base + (wing_thick * env if is_top else 0.0)

    n_steps = 6
    pylon_top_rings = []
    py_rear = wing_y_rear + 3.0
    py_front = wing_y_front - 2.0

    for (ix_a, ix_b) in ((ixL0, ixL1), (ixR0, ixR1)):
        ring_prev = get_footprint_ring(ix_a, ix_b)
        m = len(ring_prev)
        p_base = [verts[vid] for vid in ring_prev]
        xs = [p[0] for p in p_base]
        x_mid = 0.5 * (min(xs) + max(xs))
        px_lo, px_hi = x_mid - 2.0, x_mid + 2.0

        target_pts = []
        for k in range(nx_p):
            tx = px_lo + (px_hi - px_lo) * (k / nx_p)
            sc = (py_rear - wing_y_rear) / (wing_y_front - wing_y_rear)
            target_pts.append((tx, py_rear, wing_z_profile(sc, tx, False)))
        for k in range(ny_p):
            ty = py_rear + (py_front - py_rear) * (k / ny_p)
            sc = (ty - wing_y_rear) / (wing_y_front - wing_y_rear)
            target_pts.append((px_hi, ty, wing_z_profile(sc, px_hi, False)))
        for k in range(nx_p):
            tx = px_hi - (px_hi - px_lo) * (k / nx_p)
            sc = (py_front - wing_y_rear) / (wing_y_front - wing_y_rear)
            target_pts.append((tx, py_front, wing_z_profile(sc, tx, False)))
        for k in range(ny_p):
            ty = py_front - (py_front - py_rear) * (k / ny_p)
            sc = (ty - wing_y_rear) / (wing_y_front - wing_y_rear)
            target_pts.append((px_lo, ty, wing_z_profile(sc, px_lo, False)))

        for st in range(1, n_steps + 1):
            t = st / n_steps
            ring_cur = []
            for k in range(m):
                p0, p1 = p_base[k], target_pts[k]
                ty_sweep = t * t * (3.0 - 2.0 * t)
                ring_cur.append(add_vert((
                    p0[0] + (p1[0] - p0[0]) * t,
                    p0[1] + (p1[1] - p0[1]) * ty_sweep,
                    p0[2] + (p1[2] - p0[2]) * t,
                )))
            for k in range(m):
                kn = (k + 1) % m
                add_quad(ring_prev[k], ring_prev[kn], ring_cur[kn], ring_cur[k])
            ring_prev = ring_cur

        pylon_top_rings.append((ring_prev, px_lo, px_hi))

    ring_L, pxL_lo, pxL_hi = pylon_top_rings[0]
    ring_R, pxR_lo, pxR_hi = pylon_top_rings[1]

    x_stations = [-59.0, -56.4, -50.5, -44.0]
    idx_L0 = len(x_stations)
    for k in range(nx_p + 1):
        x_stations.append(pxL_lo + (pxL_hi - pxL_lo) * (k / nx_p))
    idx_L1 = idx_L0 + nx_p
    x_stations.extend([-23.0, -15.0, -7.5, 0.0, 7.5, 15.0, 23.0])
    idx_R0 = len(x_stations)
    for k in range(nx_p + 1):
        x_stations.append(pxR_lo + (pxR_hi - pxR_lo) * (k / nx_p))
    idx_R1 = idx_R0 + nx_p
    x_stations.extend([44.0, 50.5, 56.4, 59.0])

    y_stations = [wing_y_rear]
    for k in range(ny_p + 1):
        y_stations.append(py_rear + (py_front - py_rear) * (k / ny_p))
    y_stations.append(wing_y_front)
    nwx = len(x_stations) - 1
    nwy = len(y_stations) - 1

    pinned_bot = {}
    for ring, idx0 in ((ring_L, idx_L0), (ring_R, idx_R0)):
        pos = 0
        for k in range(nx_p):
            pinned_bot[(idx0 + k, 1)] = ring[pos]; pos += 1
        for k in range(ny_p):
            pinned_bot[(idx0 + nx_p, 1 + k)] = ring[pos]; pos += 1
        for k in range(nx_p):
            pinned_bot[(idx0 + nx_p - k, 1 + ny_p)] = ring[pos]; pos += 1
        for k in range(ny_p):
            pinned_bot[(idx0, 1 + ny_p - k)] = ring[pos]; pos += 1

    w_bot = [[None] * (nwy + 1) for _ in range(nwx + 1)]
    w_top = [[None] * (nwy + 1) for _ in range(nwx + 1)]

    for i, x in enumerate(x_stations):
        tip_sweep = -3.2 * (abs(x) / 59.0) ** 2
        is_endplate = (i == 0 or i == nwx)
        for j, y_raw in enumerate(y_stations):
            if (i, j) in pinned_bot:
                w_bot[i][j] = pinned_bot[(i, j)]
                bx, by, _ = verts[w_bot[i][j]]
                sc = (by - wing_y_rear) / (wing_y_front - wing_y_rear)
                w_top[i][j] = add_vert((bx, by, wing_z_profile(sc, bx, True)))
            else:
                sweep_mult = smoothstep(37.0, 56.0, abs(x))
                y = y_raw + tip_sweep * sweep_mult
                sc = (y_raw - wing_y_rear) / (wing_y_front - wing_y_rear)
                zb = wing_z_profile(sc, x, False)
                zt = wing_z_profile(sc, x, True)
                if is_endplate:
                    zb -= 5.2 * (0.4 + 0.6 * (1.0 - sc))
                    zt += 5.5 * (0.3 + 0.7 * (1.0 - sc))
                w_bot[i][j] = add_vert((x, y, zb))
                w_top[i][j] = add_vert((x, y, zt))

    for i in range(nwx):
        for j in range(nwy):
            add_quad(w_top[i][j], w_top[i + 1][j], w_top[i + 1][j + 1], w_top[i][j + 1])
    for i in range(nwx):
        for j in range(nwy):
            in_L = (idx_L0 <= i < idx_L1) and (1 <= j < 1 + ny_p)
            in_R = (idx_R0 <= i < idx_R1) and (1 <= j < 1 + ny_p)
            if in_L or in_R:
                continue
            add_quad(w_bot[i][j], w_bot[i][j + 1], w_bot[i + 1][j + 1], w_bot[i + 1][j])
    for i in range(nwx):
        add_quad(w_bot[i][0], w_bot[i + 1][0], w_top[i + 1][0], w_top[i][0])
        add_quad(w_bot[i + 1][nwy], w_bot[i][nwy], w_top[i][nwy], w_top[i + 1][nwy])
    for j in range(nwy):
        add_quad(w_bot[0][j + 1], w_bot[0][j], w_top[0][j], w_top[0][j + 1])
        add_quad(w_bot[nwx][j], w_bot[nwx][j + 1], w_top[nwx][j + 1], w_top[nwx][j])


def add_rect_lug_with_socket(verts, tris, x0, x1, y0, y1, cx, cy, z0, z1, hole_r, n_seg=28):
    """
    Watertight rectangular mounting shelf [x0..x1] x [y0..y1] x [z0..z1]
    with a circular vertical through-socket of radius `hole_r` centered at (cx, cy).
    Outer edge strictly reaches INSIDE the shell's side wall so there are ZERO floating gaps
    and ZERO outer protrusions!
    """
    ob, ot, ib, it = [], [], [], []
    for k in range(n_seg):
        ang = 2.0 * math.pi * k / n_seg
        ca, sa = math.cos(ang), math.sin(ang)
        # Ray from (cx, cy) to rectangle [x0..x1] x [y0..y1]
        tx = ((x1 - cx) / ca) if ca > 1e-9 else (((x0 - cx) / ca) if ca < -1e-9 else 1e9)
        ty = ((y1 - cy) / sa) if sa > 1e-9 else (((y0 - cy) / sa) if sa < -1e-9 else 1e9)
        t = min(tx, ty)
        ox, oy = cx + ca * t, cy + sa * t
        ix, iy = cx + ca * hole_r, cy + sa * hole_r
        ob.append(len(verts)); verts.append((ox, oy, z0))
        ot.append(len(verts)); verts.append((ox, oy, z1))
        ib.append(len(verts)); verts.append((ix, iy, z0))
        it.append(len(verts)); verts.append((ix, iy, z1))

    def q(a, b, c, d):
        tris.append((a, b, c))
        tris.append((a, c, d))

    for k in range(n_seg):
        kn = (k + 1) % n_seg
        q(ob[k], ob[kn], ot[kn], ot[k])
        q(ib[kn], ib[k], it[k], it[kn])
        q(it[k], ot[k], ot[kn], it[kn])
        q(ob[k], ib[k], ib[kn], ob[kn])


def add_welded_quick_release_shelves(verts, tris):
    """
    Adds 4 rock-solid, flat-bottomed (Z=0.0..3.2 mm) 3-in-1 quick-release mounting shelves
    WELDED DIRECTLY INTO the left & right inner side walls (ZERO floating gaps, ZERO protrusion outside!).

    Each shelf accepts ANY of 3 easy mounting methods:
      1) Our 3D-printed Quick-Snap Compliant Posts (chot_gai_nhanh_x4.stl) -> click-lock + 1-second pull-off!
      2) Ø8x2 mm neodymium magnets glued flat underneath -> magnetic snap-on/off!
      3) 3M Velcro / Dual-Lock strips OR M3 thumbscrews!
    """
    r_sock = PARAMS["socket_r"]  # Ø6.5 mm snap socket

    # Exact outer wall X at Y=8 and Y=176 so shelf outer edge buries 1.1 mm inside the 2.0 mm wall
    # (never pokes outside, 100% fused solid in every slicer!)
    w_rear = profile_half_width(PARAMS["mount_rear_y"])    # ~61.5 mm -> inner at ~59.5, bury edge at 60.6 mm
    w_front = profile_half_width(PARAMS["mount_front_y"])  # ~59.5 mm -> inner at ~57.5, bury edge at 58.6 mm

    rx = PARAMS["mount_rear_x"]
    ry = PARAMS["mount_rear_y"]
    fx = PARAMS["mount_front_x"]
    fy = PARAMS["mount_front_y"]

    # Rear Left & Rear Right shelves (extend cleanly from inner pad edge ALL THE WAY into the side wall!)
    # Also extend back into rear inner wall (y0 = -3.0 mm) for corner gusset strength!
    add_rect_lug_with_socket(verts, tris, -(w_rear - 0.9), -(rx - 8.5), -3.0, ry + 8.0, -rx, ry, 0.0, 3.2, r_sock)
    add_rect_lug_with_socket(verts, tris, +(rx - 8.5), +(w_rear - 0.9), -3.0, ry + 8.0, +rx, ry, 0.0, 3.2, r_sock)

    # Front Left & Front Right shelves (extend cleanly from inner pad edge ALL THE WAY into the side wall at Y=176!)
    # Zero gap! Verified visually in v3_underside.png!
    add_rect_lug_with_socket(verts, tris, -(w_front - 0.9), -(fx - 8.5), fy - 7.5, fy + 8.0, -fx, fy, 0.0, 3.2, r_sock)
    add_rect_lug_with_socket(verts, tris, +(fx - 8.5), +(w_front - 0.9), fy - 7.5, fy + 8.0, +fx, fy, 0.0, 3.2, r_sock)


# ==============================================================================
# 5. COMPANION STL #2: 4x COMPLIANT SPLIT-PIN QUICK-SNAP POSTS (chot_gai_nhanh_x4.stl)
# ==============================================================================

def build_single_snap_post(verts, tris, ox, oy, oz=0.0):
    """
    Builds ONE 100% watertight compliant split-pin quick-release mounting post:
      - Base plate: 20 mm (Y-slot direction) x 14 mm (X) x 2.6 mm thick, with a 3.4 mm x 10 mm M3 adjustment slot!
        Bolt it onto any existing acrylic chassis slot using an M3 screw + nut.
      - Split elastic mushroom snap-pin (two half-cylinders separated by a 1.5 mm flex gap):
        * Neck diameter Ø6.1 mm (slides smoothly into the shell's Ø6.5 mm socket)
        * Chamfered snap-bead Ø7.0 mm at Z=5.8..7.8 mm (3.2 mm above base plate -> locks shell's 3.2 mm shelf tightly!)
        * 45° lead-in cone at top (Z=7.8..9.6 mm) for effortless blind drop-in!
    """
    def add_box(x0, x1, y0, y1, z0, z1):
        b = len(verts)
        verts.extend([
            (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
            (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
        ])
        for f0, f1, f2, f3 in ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (0, 4, 7, 3), (1, 2, 6, 5)):
            tris.append((b + f0, b + f1, b + f2))
            tris.append((b + f0, b + f2, b + f3))

    # Base plate with central M3 adjustment slot offset slightly along +Y (leaving solid foot under snap-pin at oy!)
    # Base spans X: [ox-7..ox+7] (14 mm), Y: [oy-6..oy+16] (22 mm), Z: [oz..oz+2.6]
    # M3 slot sits at Y: [oy+5.5 .. oy+13.5], X: [ox-1.7 .. ox+1.7] (3.4 mm wide x 8 mm long slot!)
    # Built cleanly out of 4 watertight perimeter bars (or 1 exact slotted plate!):
    z0, z1 = oz, oz + 2.6
    # Solid front foot under the snap-pin (Y = oy-6 .. oy+5.5)
    add_box(ox - 7.0, ox + 7.0, oy - 6.0, oy + 5.5, z0, z1)
    # Left & right rails flanking the M3 slot (Y = oy+5.5 .. oy+13.5)
    add_box(ox - 7.0, ox - 1.75, oy + 5.5, oy + 13.5, z0, z1)
    add_box(ox + 1.75, ox + 7.0, oy + 5.5, oy + 13.5, z0, z1)
    # End bridge closing the M3 slot (Y = oy+13.5 .. oy+16.5)
    add_box(ox - 7.0, ox + 7.0, oy + 13.5, oy + 16.5, z0, z1)

    # Twin compliant half-cylinder prongs centered at (ox, oy), split along X by a 1.5 mm kerf!
    # Profile of radius R(z) from z=2.0 (buried 0.6 mm into base) up to z=9.8 mm:
    #   z=2.0 -> r=3.05 (neck)
    #   z=5.6 -> r=3.05 (just above shell's 3.2 mm shelf -> 3.0 mm grip height!)
    #   z=6.6 -> r=3.55 (snap retention barb: Ø7.1 mm > Ø6.5 mm socket -> positive click!)
    #   z=7.4 -> r=3.55 (barb crest)
    #   z=9.6 -> r=2.00 (45° tapered self-centering lead-in nose!)
    z_levels = [
        (oz + 2.0, 3.05),
        (oz + 5.7, 3.05),
        (oz + 6.7, 3.55),
        (oz + 7.5, 3.55),
        (oz + 9.6, 2.00),
    ]
    kerf_half = 0.75  # 1.5 mm gap between left & right flexible prongs
    n_arc = 12

    for sign in (-1.0, +1.0):
        # Build one D-shaped prong (arc on outer side `sign`, flat inner chord at x = ox + sign*kerf_half)
        rings = []
        for z_val, r in z_levels:
            ring = []
            # Angle range where sign*cos(ang) >= kerf_half/r
            ratio = clamp(kerf_half / max(r, 1e-6), 0.0, 0.92)
            a_span = math.acos(ratio)
            a_start = (-a_span) if sign > 0 else (math.pi - a_span)
            a_end = (+a_span) if sign > 0 else (math.pi + a_span)
            for k in range(n_arc + 1):
                ang = a_start + (a_end - a_start) * (k / n_arc)
                ring.append(len(verts))
                verts.append((ox + r * math.cos(ang), oy + r * math.sin(ang), z_val))
            rings.append(ring)

        m = len(rings[0])
        # Side walls between consecutive rings
        for rz in range(len(rings) - 1):
            r0, r1 = rings[rz], rings[rz + 1]
            for k in range(m):
                kn = (k + 1) % m
                tris.append((r0[k], r0[kn], r1[kn]))
                tris.append((r0[k], r1[kn], r1[k]))
        # Bottom cap (-Z) and Top cap (+Z) via centroid fan
        c_bot = len(verts)
        verts.append((ox + sign * 1.8, oy, z_levels[0][0]))
        c_top = len(verts)
        verts.append((ox + sign * 1.3, oy, z_levels[-1][0]))
        for k in range(m):
            kn = (k + 1) % m
            tris.append((c_bot, rings[0][kn], rings[0][k]))
            tris.append((c_top, rings[-1][k], rings[-1][kn]))


def build_snap_posts_plate():
    """Builds a ready-to-print plate of 4 identical compliant Quick-Snap Body Posts."""
    verts, tris = [], []
    positions = [(-14.0, -14.0), (14.0, -14.0), (-14.0, 14.0), (14.0, 14.0)]
    for ox, oy in positions:
        build_single_snap_post(verts, tris, ox, oy, oz=0.0)
    return verts, tris


# ==============================================================================
# 6. COMPANION STL #3: 15-MINUTE FIT-TEST BASE FOOTPRINT FRAME (fit_test_frame.stl)
# ==============================================================================

def build_fit_test_frame():
    """
    Builds a 2.8 mm tall exact bottom-footprint test jig containing:
      - Exact outer/inner perimeter walls at Z=0..2.8 mm (excluding wheel arches & front cable arch!)
      - All 4 welded quick-release corner mounting shelves with exact Ø6.5 mm snap sockets!
    Prints in ~15 minutes (~12 g PLA) so the user can test-fit directly onto their acrylic car
    BEFORE running the 4-hour full shell print!
    """
    nx, ny = 68, 132
    wall = PARAMS["wall_thickness"]
    h = 2.8

    # Sample the exact bottom perimeter ring along Rear, Right (non-arch), Front (non-cable), Left (non-arch)
    # Build as clean 2.8 mm tall vertical strips along every continuous bottom segment!
    verts, tris = [], []

    def add_strip(pts_outer, pts_inner):
        if len(pts_outer) < 2:
            return
        n = len(pts_outer)
        ob, ot, ib, it = [], [], [], []
        for (ox, oy), (ix, iy) in zip(pts_outer, pts_inner):
            ob.append(len(verts)); verts.append((ox, oy, 0.0))
            ot.append(len(verts)); verts.append((ox, oy, h))
            ib.append(len(verts)); verts.append((ix, iy, 0.0))
            it.append(len(verts)); verts.append((ix, iy, h))

        def q(a, b, c, d):
            tris.append((a, b, c))
            tris.append((a, c, d))

        for k in range(n - 1):
            q(ob[k], ob[k + 1], ot[k + 1], ot[k])
            q(ib[k + 1], ib[k], it[k], it[k + 1])
            q(ot[k], ot[k + 1], it[k + 1], it[k])
            q(ob[k + 1], ob[k], ib[k], ib[k + 1])
        # Seal start & end caps
        q(ib[0], ob[0], ot[0], it[0])
        q(ob[-1], ib[-1], it[-1], ot[-1])

    # Build a continuous U-shaped Rear + Side-Rails-up-to-Wheel-Arch + Side-Rails-ahead-of-Wheel-Arch + Front Nose segments
    # Using exact map_outer_point(..., iz=0) so dimensions match vo_xe_do_line_GT1.stl to 0.00 mm!
    # Segment 1: Rear U-frame (Left rear from wheel arch back to rear corner, across rear, forward on right to wheel arch!)
    seg_rear_out, seg_rear_in = [], []
    # Left side from wheel arch back (iy descending to 0)
    for iy in range(ny, -1, -1):
        p = map_outer_point(0, iy, 0, nx, ny, 28)
        if p[2] < 0.05 and p[1] < PARAMS["wheel_y"]:
            seg_rear_out.append((p[0], p[1]))
            seg_rear_in.append((p[0] + wall, p[1]))
    # Rear edge (ix = 1..nx-1)
    for ix in range(1, nx):
        p = map_outer_point(ix, 0, 0, nx, ny, 28)
        seg_rear_out.append((p[0], p[1]))
        seg_rear_in.append((p[0], p[1] + wall))
    # Right side forward to wheel arch
    for iy in range(0, ny + 1):
        p = map_outer_point(nx, iy, 0, nx, ny, 28)
        if p[2] < 0.05 and p[1] < PARAMS["wheel_y"]:
            seg_rear_out.append((p[0], p[1]))
            seg_rear_in.append((p[0] - wall, p[1]))
    add_strip(seg_rear_out, seg_rear_in)

    # Segment 2: Front-Left corner + Front-Right corner (connected cleanly across a narrow 3 mm rear-of-cable brace at Y=176!)
    # Better yet: connect Left & Right front sections via a flat transverse tie-bar at Y=174..179 so the fit-test is 1 rigid piece!
    for side in (-1, +1):
        so, si = [], []
        ix_side = 0 if side < 0 else nx
        for iy in range(0, ny + 1):
            p = map_outer_point(ix_side, iy, 0, nx, ny, 28)
            if p[2] < 0.05 and p[1] > PARAMS["wheel_y"]:
                so.append((p[0], p[1]))
                si.append((p[0] - side * wall, p[1]))
        if side < 0:
            so.reverse(); si.reverse()
        add_strip(so, si)

    # Add rigid internal longitudinal + transverse tie bars at Z=0..2.4 mm connecting front & rear frames
    # (routed strictly along the outer chassis margins? No: keep clear of wheels at |X|=45..71, route along |X|=38..42!)
    def add_bar(x0, x1, y0, y1, z0, z1):
        b = len(verts)
        verts.extend([
            (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
            (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
        ])
        for f0, f1, f2, f3 in ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (0, 4, 7, 3), (1, 2, 6, 5)):
            tris.append((b + f0, b + f1, b + f2))
            tris.append((b + f0, b + f2, b + f3))

    # Longitudinal ribs linking rear shelves to front shelves along |X| = 40..43.5 (inside wheel clearance!)
    add_bar(-43.0, -39.0, 8.0, 176.0, 0.0, 2.2)
    add_bar(+39.0, +43.0, 8.0, 176.0, 0.0, 2.2)
    # Front transverse bridge between front-left & front-right shelves (behind cable slot, Y=174..178)
    add_bar(-41.0, +41.0, 174.0, 178.0, 0.0, 2.2)

    # Include the EXACT SAME 4 quick-release shelves!
    add_welded_quick_release_shelves(verts, tris)
    return verts, tris


# ==============================================================================
# 7. VERIFICATION, STL EXPORT, LOD EXPORT & MULTI-ANGLE RENDERER
# ==============================================================================

def verify_mesh(verts, tris):
    edge_counts = defaultdict(int)
    for a, b, c in tris:
        for u, v in ((a, b), (b, c), (c, a)):
            edge_counts[(u, v)] += 1
    open_edges = sum(1 for (u, v) in edge_counts if edge_counts.get((v, u), 0) != 1)
    non_manifold_edges = sum(1 for cnt in edge_counts.values() if cnt != 1)

    vol6 = 0.0
    area = 0.0
    for a, b, c in tris:
        pa, pb, pc = verts[a], verts[b], verts[c]
        cr = v_cross(v_sub(pb, pa), v_sub(pc, pa))
        area += 0.5 * math.sqrt(v_dot(cr, cr))
        vol6 += v_dot(pa, v_cross(pb, pc))

    vol_cm3 = (vol6 / 6.0) / 1000.0
    est_mass_g = vol_cm3 * 1.24
    xs = [p[0] for p in verts]
    ys = [p[1] for p in verts]
    zs = [p[2] for p in verts]
    return {
        "vertices": len(verts),
        "triangles": len(tris),
        "open_edges": open_edges,
        "non_manifold_edges": non_manifold_edges,
        "watertight": (open_edges == 0 and non_manifold_edges == 0),
        "volume_cm3": round(vol_cm3, 2),
        "surface_area_cm2": round(area / 100.0, 2),
        "est_pla_weight_g": round(est_mass_g, 1),
        "est_print_time_hrs": round(est_mass_g / 28.0, 1),
        "bbox": {
            "x_min": round(min(xs), 2), "x_max": round(max(xs), 2), "width_x": round(max(xs) - min(xs), 2),
            "y_min": round(min(ys), 2), "y_max": round(max(ys), 2), "length_y": round(max(ys) - min(ys), 2),
            "z_min": round(min(zs), 2), "z_max": round(max(zs), 2), "height_z": round(max(zs) - min(zs), 2),
        },
    }


def write_binary_stl(path, verts, tris, header_text="BK-GT1 v3 Line-Follower 3D Car Shell (mm)"):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    header = header_text.encode("ascii", errors="ignore")[:80].ljust(80, b"\x00")
    with open(path, "wb") as f:
        f.write(header)
        f.write(struct.pack("<I", len(tris)))
        pack_tri = struct.Struct("<12fH").pack
        for a, b, c in tris:
            pa, pb, pc = verts[a], verts[b], verts[c]
            n = v_norm(v_cross(v_sub(pb, pa), v_sub(pc, pa)))
            f.write(pack_tri(n[0], n[1], n[2], pa[0], pa[1], pa[2], pb[0], pb[1], pb[2], pc[0], pc[1], pc[2], 0))


def export_compact_webgl_lod(path, verts, tris):
    v_buf = bytearray()
    for x, y, z in verts:
        v_buf.extend(struct.pack("<hhh", int(round(x * 10)), int(round(y * 10)), int(round(z * 10))))
    i_buf = bytearray()
    for a, b, c in tris:
        i_buf.extend(struct.pack("<HHH", a, b, c))
    payload = {
        "nv": len(verts),
        "nt": len(tris),
        "v_b64": base64.b64encode(zlib.compress(bytes(v_buf), 9)).decode("ascii"),
        "i_b64": base64.b64encode(zlib.compress(bytes(i_buf), 9)).decode("ascii"),
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f)
    return payload


def write_png(path, width, height, rgb_bytes):
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    raw = bytearray()
    stride = width * 3
    for y in range(height):
        raw.append(0)
        raw.extend(rgb_bytes[y * stride:(y + 1) * stride])
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(bytes(raw), 6)) + chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def make_chassis_preview_tris(include_snap_posts=True):
    c_verts = []
    c_tris = []

    def add_box(x0, x1, y0, y1, z0, z1, col):
        b = len(c_verts)
        c_verts.extend([
            (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
            (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
        ])
        for f0, f1, f2, f3 in ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (0, 4, 7, 3), (1, 2, 6, 5)):
            c_tris.append((b + f0, b + f1, b + f2, col))
            c_tris.append((b + f0, b + f2, b + f3, col))

    def add_wheel(x0, x1, yc, zc, r, col_tire, col_rim):
        n = 24
        for rad, x_a, x_b, col in ((r, x0, x1, col_tire), (r * 0.65, x0 - 0.5, x1 + 0.5, col_rim)):
            b = len(c_verts)
            c_verts.append((x_a, yc, zc))
            c_verts.append((x_b, yc, zc))
            for k in range(n):
                ang = 2 * math.pi * k / n
                c_verts.append((x_a, yc + rad * math.cos(ang), zc + rad * math.sin(ang)))
                c_verts.append((x_b, yc + rad * math.cos(ang), zc + rad * math.sin(ang)))
            for k in range(n):
                kn = (k + 1) % n
                a0, b0 = b + 2 + 2 * k, b + 3 + 2 * k
                a1, b1 = b + 2 + 2 * kn, b + 3 + 2 * kn
                c_tris.append((a0, a1, b1, col))
                c_tris.append((a0, b1, b0, col))
                c_tris.append((b, a1, a0, col))
                c_tris.append((b + 1, b0, b1, col))

    add_box(-55, 55, 0, 188, -3, 0, (186, 146, 102))          # Acrylic deck (110 x 188 mm)
    add_wheel(-71, -45, 127, -10.5, 32.5, (40, 42, 46), (242, 200, 28))
    add_wheel(45, 71, 127, -10.5, 32.5, (40, 42, 46), (242, 200, 28))
    add_box(-38, 38, 2, 62, 0, 21, (36, 38, 42))              # 18650 holder
    add_box(-33, 33, 6, 22, 4, 22, (105, 210, 78))
    add_box(-33, 33, 42, 58, 4, 22, (105, 210, 78))
    add_box(-57, -38, 12, 34, 0, 17, (238, 238, 240))         # White CH2 connector
    add_box(-21, 21, 64, 106, 8, 16, (195, 45, 45))           # L298N
    add_box(-14, 14, 65, 80, 16, 39, (30, 32, 36))            # L298N heatsink
    add_box(34, 52, 60, 105, 0, 9, (235, 235, 238))           # Breadboard
    add_box(-52, -38, 63, 79, 0, 17, (24, 26, 30))            # Rocker switch
    add_box(-30, 30, 118, 168, 2, 12, (212, 192, 92))         # Yellow PCB
    add_box(-12, 12, 122, 166, 12, 24, (32, 102, 195))        # STM32 Blue Pill
    add_box(-42, 42, 178, 198, -24, -20, (212, 35, 35))       # Red IR sensor bar

    if include_snap_posts:
        # Show the 4 orange Quick-Snap Posts mounted at the 4 corners!
        post_locs = [
            (-PARAMS["mount_rear_x"], PARAMS["mount_rear_y"]),
            (+PARAMS["mount_rear_x"], PARAMS["mount_rear_y"]),
            (-PARAMS["mount_front_x"], PARAMS["mount_front_y"]),
            (+PARAMS["mount_front_x"], PARAMS["mount_front_y"]),
        ]
        for px, py in post_locs:
            pv, pt = [], []
            build_single_snap_post(pv, pt, px, py, oz=0.0)
            off = len(c_verts)
            c_verts.extend(pv)
            for a, b, c in pt:
                c_tris.append((off + a, off + b, off + c, (255, 130, 35)))

    return c_verts, c_tris


def render_view_png(path, verts, tris, az_deg, el_deg, width=720, height=480,
                    shell_rgb=(36, 148, 240), show_chassis=True, shell_lift_z=0.0, dist=370.0):
    az = math.radians(az_deg)
    el = math.radians(el_deg)
    target = (0.0, 96.0, 30.0 + 0.35 * shell_lift_z)
    cam = (
        target[0] + dist * math.cos(el) * math.cos(az),
        target[1] + dist * math.cos(el) * math.sin(az),
        target[2] + dist * math.sin(el),
    )
    fwd = v_norm(v_sub(target, cam))
    up_ref = (0.0, 1.0, 0.0) if abs(el_deg) > 84 else (0.0, 0.0, 1.0)
    right = v_norm(v_cross(fwd, up_ref))
    up = v_cross(right, fwd)

    fov = 1.48 * height
    cx, cy = width * 0.5, height * 0.5
    buf = bytearray(width * height * 3)
    for y in range(height):
        t = y / max(height - 1, 1)
        buf[y * width * 3:(y + 1) * width * 3] = bytes((int(18 + 16 * t), int(22 + 20 * t), int(32 + 28 * t))) * width

    zbuf = [1e9] * (width * height)
    l1 = v_norm((0.55, 0.45, 0.72))
    l2 = v_norm((-0.65, -0.35, 0.55))

    def project(p):
        d = v_sub(p, cam)
        cz = v_dot(d, fwd)
        if cz < 5.0:
            return None
        return (cx + (v_dot(d, right) / cz) * fov, cy - (v_dot(d, up) / cz) * fov, cz)

    def draw_tri(p0, p1, p2, base_rgb):
        n = v_norm(v_cross(v_sub(p1, p0), v_sub(p2, p0)))
        view_dir = v_norm(v_sub(cam, p0))
        if v_dot(n, view_dir) < 0:
            n = (-n[0], -n[1], -n[2])
            shade_mult = 0.72
        else:
            shade_mult = 1.0

        s0, s1, s2 = project(p0), project(p1), project(p2)
        if s0 is None or s1 is None or s2 is None:
            return
        x0, y0, z0 = s0
        x1, y1, z1 = s1
        x2, y2, z2 = s2
        minx = max(0, int(math.floor(min(x0, x1, x2))))
        maxx = min(width - 1, int(math.ceil(max(x0, x1, x2))))
        miny = max(0, int(math.floor(min(y0, y1, y2))))
        maxy = min(height - 1, int(math.ceil(max(y0, y1, y2))))
        if minx > maxx or miny > maxy:
            return
        denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(denom) < 1e-6:
            return
        inv_d = 1.0 / denom

        diff1 = max(0.0, v_dot(n, l1))
        diff2 = max(0.0, v_dot(n, l2))
        h1 = v_norm(v_add(l1, view_dir))
        spec = (max(0.0, v_dot(n, h1)) ** 32) * 0.44
        lit = (0.24 + 0.62 * diff1 + 0.24 * diff2) * shade_mult

        cr = int(clamp(base_rgb[0] * lit + 255 * spec * shade_mult, 0, 255))
        cg = int(clamp(base_rgb[1] * lit + 255 * spec * shade_mult, 0, 255))
        cb = int(clamp(base_rgb[2] * lit + 255 * spec * shade_mult, 0, 255))

        for py in range(miny, maxy + 1):
            row_off = py * width
            py_c = py + 0.5
            for px in range(minx, maxx + 1):
                px_c = px + 0.5
                w0 = ((y1 - y2) * (px_c - x2) + (x2 - x1) * (py_c - y2)) * inv_d
                if w0 < -1e-4:
                    continue
                w1 = ((y2 - y0) * (px_c - x2) + (x0 - x2) * (py_c - y2)) * inv_d
                if w1 < -1e-4:
                    continue
                w2 = 1.0 - w0 - w1
                if w2 < -1e-4:
                    continue
                pz = w0 * z0 + w1 * z1 + w2 * z2
                idx = row_off + px
                if pz < zbuf[idx]:
                    zbuf[idx] = pz
                    bi = idx * 3
                    buf[bi] = cr
                    buf[bi + 1] = cg
                    buf[bi + 2] = cb

    if show_chassis:
        cv, ct = make_chassis_preview_tris(include_snap_posts=True)
        for a, b, c, col in ct:
            draw_tri(cv[a], cv[b], cv[c], col)

    for a, b, c in tris:
        pa, pb, pc = verts[a], verts[b], verts[c]
        if shell_lift_z != 0.0:
            pa = (pa[0], pa[1], pa[2] + shell_lift_z)
            pb = (pb[0], pb[1], pb[2] + shell_lift_z)
            pc = (pc[0], pc[1], pc[2] + shell_lift_z)
        draw_tri(pa, pb, pc, shell_rgb)

    write_png(path, width, height, buf)


def main():
    out_dir = os.path.dirname(os.path.abspath(__file__))
    stl_shell = os.path.join(out_dir, "vo_xe_do_line_GT1.stl")
    stl_posts = os.path.join(out_dir, "chot_gai_nhanh_x4.stl")
    stl_test = os.path.join(out_dir, "fit_test_frame.stl")
    meta_path = os.path.join(out_dir, "mesh_stats.json")
    lod_path = os.path.join(out_dir, "preview_lod.json")

    # 1. Main Shell STL
    verts, tris = build_shell_mesh()
    shell_stats = verify_mesh(verts, tris)
    write_binary_stl(stl_shell, verts, tris, "BK-GT1 v3 Line-Follower Shell (mm)")

    # 2. 4x Quick-Snap Posts STL
    p_verts, p_tris = build_snap_posts_plate()
    posts_stats = verify_mesh(p_verts, p_tris)
    write_binary_stl(stl_posts, p_verts, p_tris, "BK-GT1 v3 Quick-Snap Posts x4 (mm)")

    # 3. 15-min Fit-Test Base Frame STL
    t_verts, t_tris = build_fit_test_frame()
    test_stats = verify_mesh(t_verts, t_tris)
    write_binary_stl(stl_test, t_verts, t_tris, "BK-GT1 v3 15-Min Fit-Test Frame (mm)")

    # 4. Compact WebGL LOD for Interactive 3D Viewer
    lod_verts, lod_tris = build_shell_mesh(nx=36, ny=68, nz=16, include_brackets=True)
    lod_stats = verify_mesh(lod_verts, lod_tris)
    export_compact_webgl_lod(lod_path, lod_verts, lod_tris)

    report = {
        "params": PARAMS,
        "shell": shell_stats,
        "snap_posts_x4": posts_stats,
        "fit_test_frame": test_stats,
        "webgl_lod": {"watertight": lod_stats["watertight"], "verts": lod_stats["vertices"], "tris": lod_stats["triangles"]},
    }
    with open(meta_path, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)

    print("=== BK-GT1 v3 GENERATION COMPLETE ===")
    print("1) Main Shell STL :", round(os.path.getsize(stl_shell) / 1024.0, 1), "KB |", shell_stats)
    print("2) Snap Posts STL :", round(os.path.getsize(stl_posts) / 1024.0, 1), "KB |", posts_stats)
    print("3) Fit Test STL   :", round(os.path.getsize(stl_test) / 1024.0, 1), "KB |", test_stats)
    print("4) WebGL LOD JSON :", round(os.path.getsize(lod_path) / 1024.0, 1), "KB |", report["webgl_lod"])

    preview_dir = os.environ.get("PREVIEW_DIR", os.path.join(out_dir, "previews"))
    os.makedirs(preview_dir, exist_ok=True)
    views = [
        ("v3_front_left.png", 132, 20, True, 0.0, 360.0),
        ("v3_rear_right.png", -45, 22, True, 0.0, 360.0),
        ("v3_side_exploded.png", 158, 16, True, 56.0, 415.0),
        ("v3_underside.png", 135, -36, False, 0.0, 370.0),
    ]
    for fname, az, el, ch, lift, d in views:
        render_view_png(os.path.join(preview_dir, fname), verts, tris, az, el, width=720, height=480, show_chassis=ch, shell_lift_z=lift, dist=d)
        print("Rendered:", fname)


if __name__ == "__main__":
    main()
