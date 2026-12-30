#!/usr/bin/env python3
"""
3D-Printable Beveled Serif Letter "I" — First Test Print Model
Matches the user's reference gold 3D serif "I":
  - Total letter height (Y) : 40.0 mm (4.0 cm)
  - Stem width (X)          : 10.0 mm (1.0 cm)
  - Serif cap width (X)     : 21.0 mm (matches exact 1:2 visual proportion of reference!)
  - Extrusion thickness (Z) : 10.0 mm (1.0 cm)
  - Front face bevel        : 1.2 mm crisp 45-degree chamfer (prints UP cleanly with ZERO supports!)
  - Smooth concave serif fillets (R = 3.2 mm)

Pre-oriented LYING FLAT ON ITS BACK (Z = 0) for 100% support-free, rock-solid FDM printing!
"""

import json
import math
import os
import struct
import zlib
from collections import defaultdict

# ==============================================================================
# 1. EXACT 2D SERIF "I" CONTOUR (CCW polygon in XY plane, units = mm)
# ==============================================================================

def build_serif_I_outline(H=40.0, stem_w=10.0, serif_w=21.0, serif_h=4.0, fillet_r=3.2, n_arc=14):
    """
    Generate exact symmetric CCW 2D outline of a classic serif capital 'I'
    centered at (0, 0), spanning X in [-serif_w/2, +serif_w/2], Y in [-H/2, +H/2].
    Includes smooth quarter-circle concave fillets at all 4 serif-to-stem junctions!
    """
    hh = H / 2.0
    hs = stem_w / 2.0
    hf = serif_w / 2.0
    r = min(fillet_r, hf - hs - 0.5, hh - serif_h - 1.0)
    y_bar = hh - serif_h  # Inner horizontal edge of top/bottom serif bars

    pts = []

    def add_arc(cx, cy, rad, a0, a1, steps):
        for k in range(steps + 1):
            ang = a0 + (a1 - a0) * (k / steps)
            pts.append((cx + rad * math.cos(ang), cy + rad * math.sin(ang)))

    # Walk Counter-Clockwise (CCW) starting at bottom-left outer corner:
    # 1. Bottom edge: (-hf, -hh) -> (+hf, -hh) -> (+hf, -y_bar)
    pts.append((-hf, -hh))
    pts.append((+hf, -hh))
    pts.append((+hf, -y_bar))

    # 2. Bottom-right concave fillet: from (hs + r, -y_bar) around center (hs + r, -y_bar + r) to (hs, -y_bar + r)
    #    Angle goes from -pi/2 (bottom) clockwise to -pi (left)
    add_arc(hs + r, -y_bar + r, r, -math.pi / 2.0, -math.pi, n_arc)

    # 3. Top-right concave fillet: from (hs, y_bar - r) around center (hs + r, y_bar - r) to (hs + r, y_bar)
    #    Angle goes from pi (left) clockwise to pi/2 (top)
    add_arc(hs + r, +y_bar - r, r, math.pi, math.pi / 2.0, n_arc)

    # 4. Top-right serif tip -> Top edge -> Top-left serif tip
    pts.append((+hf, +y_bar))
    pts.append((+hf, +hh))
    pts.append((-hf, +hh))
    pts.append((-hf, +y_bar))

    # 5. Top-left concave fillet: from (-hs - r, y_bar) around center (-hs - r, y_bar - r) to (-hs, y_bar - r)
    #    Angle goes from pi/2 (top) clockwise to 0 (right)
    add_arc(-hs - r, +y_bar - r, r, math.pi / 2.0, 0.0, n_arc)

    # 6. Bottom-left concave fillet: from (-hs, -y_bar + r) around center (-hs - r, -y_bar + r) to (-hs - r, -y_bar)
    #    Angle goes from 0 (right) clockwise to -pi/2 (bottom)
    add_arc(-hs - r, -y_bar + r, r, 0.0, -math.pi / 2.0, n_arc)

    # 7. Back to (-hf, -y_bar) (loop closes to (-hf, -hh))
    pts.append((-hf, -y_bar))

    # Deduplicate near-identical consecutive points
    clean = []
    for p in pts:
        if not clean or math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-6:
            clean.append(p)
    if math.hypot(clean[0][0] - clean[-1][0], clean[0][1] - clean[-1][1]) < 1e-6:
        clean.pop()
    return clean


def offset_polygon_inward(poly, dist):
    """Exact mitered inward offset of a CCW 2D polygon by `dist` mm."""
    n = len(poly)
    out = []
    for i in range(n):
        p_prev = poly[(i - 1) % n]
        p_cur = poly[i]
        p_next = poly[(i + 1) % n]

        e1 = (p_cur[0] - p_prev[0], p_cur[1] - p_prev[1])
        e2 = (p_next[0] - p_cur[0], p_next[1] - p_cur[1])
        l1 = math.hypot(*e1) + 1e-12
        l2 = math.hypot(*e2) + 1e-12
        # For CCW polygon, inward normal of edge (dx, dy) is (-dy, dx)
        n1 = (-e1[1] / l1, e1[0] / l1)
        n2 = (-e2[1] / l2, e2[0] / l2)

        bx = n1[0] + n2[0]
        by = n1[1] + n2[1]
        bl = math.hypot(bx, by)
        if bl < 1e-9:
            out.append((p_cur[0] + n1[0] * dist, p_cur[1] + n1[1] * dist))
        else:
            bx /= bl
            by /= bl
            denom = max(0.35, bx * n1[0] + by * n1[1])
            scale = dist / denom
            out.append((p_cur[0] + bx * scale, p_cur[1] + by * scale))
    return out


def ear_clip_triangulate(poly):
    """Exact ear-clipping triangulation for any simple CCW 2D polygon."""
    n = len(poly)
    idxs = list(range(n))
    tris = []

    def cross2(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def pt_in_tri(p, a, b, c):
        c1 = cross2(a, b, p)
        c2 = cross2(b, c, p)
        c3 = cross2(c, a, p)
        return (c1 >= -1e-9) and (c2 >= -1e-9) and (c3 >= -1e-9)

    guard = 0
    while len(idxs) > 3 and guard < n * n + 100:
        guard += 1
        ear_found = False
        m = len(idxs)
        for k in range(m):
            i0 = idxs[(k - 1) % m]
            i1 = idxs[k]
            i2 = idxs[(k + 1) % m]
            a, b, c = poly[i0], poly[i1], poly[i2]
            if cross2(a, b, c) <= 1e-9:
                continue
            inside = False
            for j in range(m):
                ij = idxs[j]
                if ij in (i0, i1, i2):
                    continue
                if pt_in_tri(poly[ij], a, b, c):
                    inside = True
                    break
            if not inside:
                tris.append((i0, i1, i2))
                idxs.pop(k)
                ear_found = True
                break
        if not ear_found:
            break
    if len(idxs) == 3:
        tris.append((idxs[0], idxs[1], idxs[2]))
    return tris


def build_letter_I_mesh(H=40.0, stem_w=10.0, serif_w=21.0, serif_h=4.0, depth=10.0, bevel=1.2, back_bevel=0.4):
    """
    Build a 100% watertight 2-manifold beveled 3D serif 'I' lying flat on Z=0..depth:
      - Z = 0.0                : tiny 0.4 mm anti-elephant-foot bottom chamfer (clean crisp bed edge!)
      - Z = 0.4 .. depth-bevel : crisp vertical side walls
      - Z = depth-bevel..depth : classic 45-degree glossy front bevel matching reference photo!
    """
    base_poly = build_serif_I_outline(H=H, stem_w=stem_w, serif_w=serif_w, serif_h=serif_h, fillet_r=3.2, n_arc=14)
    bot_poly = offset_polygon_inward(base_poly, back_bevel)
    top_poly = offset_polygon_inward(base_poly, bevel)

    # 4 rings sharing identical vertex count N -> 100% structured quad side strips!
    rings_2d = [
        (bot_poly, 0.0),
        (base_poly, back_bevel),
        (base_poly, depth - bevel),
        (top_poly, depth),
    ]

    n = len(base_poly)
    verts = []
    ring_ids = []
    for poly, z in rings_2d:
        ids = []
        for x, y in poly:
            ids.append(len(verts))
            verts.append((x, y, z))
        ring_ids.append(ids)

    tris = []
    # Side walls between consecutive rings (outward CCW)
    for r in range(len(ring_ids) - 1):
        r0, r1 = ring_ids[r], ring_ids[r + 1]
        for k in range(n):
            kn = (k + 1) % n
            tris.append((r0[k], r0[kn], r1[kn]))
            tris.append((r0[k], r1[kn], r1[k]))

    # Top cap (+Z, CCW) & Bottom cap (-Z, CW)
    top_cap_tris = ear_clip_triangulate(top_poly)
    bot_cap_tris = ear_clip_triangulate(bot_poly)
    for a, b, c in top_cap_tris:
        tris.append((ring_ids[-1][a], ring_ids[-1][b], ring_ids[-1][c]))
    for a, b, c in bot_cap_tris:
        tris.append((ring_ids[0][a], ring_ids[0][c], ring_ids[0][b]))

    return verts, tris


# ==============================================================================
# 2. VERIFY, EXPORT BINARY STL, & RENDER GOLD PREVIEW PNG
# ==============================================================================

def v_sub(a, b): return (a[0]-b[0], a[1]-b[1], a[2]-b[2])
def v_add(a, b): return (a[0]+b[0], a[1]+b[1], a[2]+b[2])
def v_cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def v_dot(a, b): return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
def v_norm(a):
    l = math.sqrt(v_dot(a, a))
    return (0.0, 0.0, 1.0) if l < 1e-12 else (a[0]/l, a[1]/l, a[2]/l)


def verify_mesh(verts, tris):
    ec = defaultdict(int)
    for a, b, c in tris:
        for u, v in ((a, b), (b, c), (c, a)):
            ec[(u, v)] += 1
    open_e = sum(1 for (u, v) in ec if ec.get((v, u), 0) != 1)
    non_m = sum(1 for cnt in ec.values() if cnt != 1)
    vol6 = sum(v_dot(verts[a], v_cross(verts[b], verts[c])) for a, b, c in tris)
    vol_cm3 = (vol6 / 6.0) / 1000.0
    xs = [p[0] for p in verts]; ys = [p[1] for p in verts]; zs = [p[2] for p in verts]
    # Typical 15% infill + 3 walls uses ~65% of solid volume
    est_g = vol_cm3 * 1.24 * 0.72
    return {
        "vertices": len(verts),
        "triangles": len(tris),
        "open_edges": open_e,
        "non_manifold_edges": non_m,
        "watertight": (open_e == 0 and non_m == 0 and vol_cm3 > 0),
        "volume_cm3": round(vol_cm3, 2),
        "est_pla_weight_g": round(est_g, 1),
        "est_print_time_min": int(round(max(10, est_g * 2.8))),
        "bbox_mm": {
            "width_x": round(max(xs) - min(xs), 2),
            "height_y": round(max(ys) - min(ys), 2),
            "thickness_z": round(max(zs) - min(zs), 2),
        },
    }


def write_binary_stl(path, verts, tris):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    header = b"Serif Letter I 40mm x 10mm Test Print (mm) - Support-Free".ljust(80, b"\x00")
    with open(path, "wb") as f:
        f.write(header)
        f.write(struct.pack("<I", len(tris)))
        pack_tri = struct.Struct("<12fH").pack
        for a, b, c in tris:
            pa, pb, pc = verts[a], verts[b], verts[c]
            n = v_norm(v_cross(v_sub(pb, pa), v_sub(pc, pa)))
            f.write(pack_tri(n[0], n[1], n[2], pa[0], pa[1], pa[2], pb[0], pb[1], pb[2], pc[0], pc[1], pc[2], 0))


def write_png(path, width, height, rgb):
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
    raw = bytearray()
    for y in range(height):
        raw.append(0)
        raw.extend(rgb[y*width*3:(y+1)*width*3])
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(bytes(raw), 6)) + chunk(b"IEND", b""))


def render_preview(path, verts, tris, az_deg=35, el_deg=32, width=540, height=400):
    az, el = math.radians(az_deg), math.radians(el_deg)
    dist = 95.0
    tgt = (0.0, 0.0, 5.0)
    cam = (tgt[0] + dist*math.cos(el)*math.cos(az), tgt[1] + dist*math.cos(el)*math.sin(az), tgt[2] + dist*math.sin(el))
    fwd = v_norm(v_sub(tgt, cam))
    right = v_norm(v_cross(fwd, (0.0, 0.0, 1.0)))
    up = v_cross(right, fwd)
    fov = 1.65 * height
    cx, cy = width * 0.5, height * 0.5
    buf = bytearray(width * height * 3)
    for y in range(height):
        t = y / max(height - 1, 1)
        buf[y*width*3:(y+1)*width*3] = bytes((int(20+14*t), int(24+16*t), int(34+22*t))) * width
    zbuf = [1e9] * (width * height)
    l1 = v_norm((0.55, -0.45, 0.78))
    l2 = v_norm((-0.65, 0.55, 0.45))
    gold = (232, 184, 58)

    def proj(p):
        d = v_sub(p, cam)
        cz = v_dot(d, fwd)
        return None if cz < 2 else (cx + (v_dot(d, right)/cz)*fov, cy - (v_dot(d, up)/cz)*fov, cz)

    for a, b, c in tris:
        p0, p1, p2 = verts[a], verts[b], verts[c]
        n = v_norm(v_cross(v_sub(p1, p0), v_sub(p2, p0)))
        vd = v_norm(v_sub(cam, p0))
        if v_dot(n, vd) <= -0.05:
            continue
        s0, s1, s2 = proj(p0), proj(p1), proj(p2)
        if not (s0 and s1 and s2): continue
        x0, y0, z0 = s0; x1, y1, z1 = s1; x2, y2, z2 = s2
        minx, maxx = max(0, int(min(x0,x1,x2))), min(width-1, int(max(x0,x1,x2))+1)
        miny, maxy = max(0, int(min(y0,y1,y2))), min(height-1, int(max(y0,y1,y2))+1)
        denom = (y1-y2)*(x0-x2) + (x2-x1)*(y0-y2)
        if abs(denom) < 1e-6: continue
        inv_d = 1.0 / denom
        h1 = v_norm(v_add(l1, vd))
        spec = (max(0.0, v_dot(n, h1)) ** 28) * 115
        lit = 0.24 + 0.65*max(0.0, v_dot(n, l1)) + 0.25*max(0.0, v_dot(n, l2))
        cr, cg, cb = min(255, int(gold[0]*lit + spec)), min(255, int(gold[1]*lit + spec)), min(255, int(gold[2]*lit + spec))
        for py in range(miny, maxy+1):
            row = py * width
            for px in range(minx, maxx+1):
                w0 = ((y1-y2)*(px+0.5-x2) + (x2-x1)*(py+0.5-y2)) * inv_d
                if w0 < -1e-4: continue
                w1 = ((y2-y0)*(px+0.5-x2) + (x0-x2)*(py+0.5-y2)) * inv_d
                if w1 < -1e-4: continue
                w2 = 1.0 - w0 - w1
                if w2 < -1e-4: continue
                zz = w0*z0 + w1*z1 + w2*z2
                idx = row + px
                if zz < zbuf[idx]:
                    zbuf[idx] = zz
                    o = idx * 3
                    buf[o], buf[o+1], buf[o+2] = cr, cg, cb

    write_png(path, width, height, buf)


def main():
    out_dir = os.path.dirname(os.path.abspath(__file__))
    verts, tris = build_letter_I_mesh(H=32.0, stem_w=10.0, serif_w=18.0, serif_h=3.4, depth=10.0, bevel=1.2, back_bevel=0.4)
    stats = verify_mesh(verts, tris)
    assert stats["watertight"], f"Mesh not watertight: {stats}"

    stl_path = os.path.join(out_dir, "chu_I_test_3_2cm.stl")
    write_binary_stl(stl_path, verts, tris)
    print("STL written:", os.path.basename(stl_path), f"({os.path.getsize(stl_path)/1024:.1f} KB)")
    print("Stats:", json.dumps(stats, indent=2))

    preview_dir = os.environ.get("PREVIEW_DIR", out_dir)
    os.makedirs(preview_dir, exist_ok=True)
    render_preview(os.path.join(preview_dir, "chu_I_render.png"), verts, tris)
    print("Rendered: chu_I_render.png")


if __name__ == "__main__":
    main()
