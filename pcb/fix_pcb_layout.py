#!/usr/bin/env python3
"""
Rebuilds pcb/90mm-ultrasonic-microphone-array.kicad_pcb from the schematic-synced
netlist with:
  - 90 mm circular board outline + milled 32 mm central lens cutout on Edge.Cuts
  - 16x SPH0641LU4H-1 microphones placed symmetrically at exact R = 35.000 mm
    acoustic port coordinates (22.5 deg step, matching files/beamformer_model.py)
  - Correct KiCad 10 board-absolute pad rotations inside rotated footprints
  - Local 100 nF decoupling capacitors (C1..C16) beside each mic
  - Centered landscape 2x10 IDC header (J1), 33 ohm clock series resistor (R1),
    and 10 uF bulk capacitor (C17)
  - Collision-free concentric 2-layer polar routing + solid dual-layer GND pours
    (islands removed) and stitching vias
"""
import math
import os
import re
import uuid

CX, CY = 45.0, 45.0
OUTER_R = 45.0
LENS_R = 16.0
MIC_PORT_R = 35.0
MIC_PORT_OFFSET_Y = 0.77
MIC_FP_R = MIC_PORT_R - MIC_PORT_OFFSET_Y  # 34.230 mm

CLK_RING_R = 34.0  # B.Cu clock distribution ring right under mic inner pads, clear of 35mm holes

_UUID_NS = uuid.UUID("90a01641-4800-4000-8000-000000000000")
_uuid_seq = 0


def next_uuid(tag: str) -> str:
    global _uuid_seq
    _uuid_seq += 1
    return str(uuid.uuid5(_UUID_NS, f"{tag}:{_uuid_seq}"))


def rot_pt(fx: float, fy: float, rot_deg: float, lx: float, ly: float):
    a = math.radians(rot_deg)
    return (
        fx + lx * math.cos(a) + ly * math.sin(a),
        fy - lx * math.sin(a) + ly * math.cos(a),
    )


def polar(r: float, deg: float):
    a = math.radians(deg)
    return (CX + r * math.cos(a), CY - r * math.sin(a))


def vdd_ring_r(deg: float) -> float:
    """VDD ring radius: R=30.9mm along bottom arc [242, 298] to clear R1/C17, R=30.0mm elsewhere."""
    d = deg % 360.0
    if 242.0 <= d <= 298.0:
        return 30.9
    if 238.0 < d < 242.0:
        return 30.0 + 0.9 * (d - 238.0) / 4.0
    if 298.0 < d < 302.0:
        return 30.9 - 0.9 * (d - 298.0) / 4.0
    return 30.0


def make_seg(x1, y1, x2, y2, width, layer, net_name):
    if math.hypot(x2 - x1, y2 - y1) < 1e-4:
        return ""
    return (
        f'\t(segment\n'
        f'\t\t(start {x1:.4f} {y1:.4f})\n'
        f'\t\t(end {x2:.4f} {y2:.4f})\n'
        f'\t\t(width {width:.3f})\n'
        f'\t\t(layer "{layer}")\n'
        f'\t\t(net "{net_name}")\n'
        f'\t\t(uuid "{next_uuid("seg")}")\n'
        f'\t)\n'
    )


def make_polyline(pts, width, layer, net_name):
    return "".join(
        make_seg(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], width, layer, net_name)
        for i in range(len(pts) - 1)
    )


def make_arc_segs(r_fn_or_val, deg_start, deg_end, width, layer, net_name, step_deg=4.0):
    delta = deg_end - deg_start
    n_steps = max(1, int(math.ceil(abs(delta) / step_deg)))
    r_fn = r_fn_or_val if callable(r_fn_or_val) else (lambda _d, rv=r_fn_or_val: rv)
    pts = []
    for k in range(n_steps + 1):
        d = deg_start + delta * (k / n_steps)
        pts.append(polar(r_fn(d), d))
    return make_polyline(pts, width, layer, net_name)


def make_via(x, y, net_name, size=0.8, drill=0.4):
    return (
        f'\t(via\n'
        f'\t\t(at {x:.4f} {y:.4f})\n'
        f'\t\t(size {size:.3f})\n'
        f'\t\t(drill {drill:.3f})\n'
        f'\t\t(layers "F.Cu" "B.Cu")\n'
        f'\t\t(net "{net_name}")\n'
        f'\t\t(uuid "{next_uuid("via")}")\n'
        f'\t)\n'
    )


def make_zone(layer: str):
    return (
        f'\t(zone\n'
        f'\t\t(net "GND")\n'
        f'\t\t(net_name "GND")\n'
        f'\t\t(layer "{layer}")\n'
        f'\t\t(uuid "{next_uuid("zone")}")\n'
        f'\t\t(hatch edge 0.5)\n'
        f'\t\t(connect_pads\n'
        f'\t\t\t(clearance 0.25)\n'
        f'\t\t)\n'
        f'\t\t(min_thickness 0.25)\n'
        f'\t\t(filled_areas_thickness no)\n'
        f'\t\t(fill yes\n'
        f'\t\t\t(thermal_gap 0.25)\n'
        f'\t\t\t(thermal_bridge_width 0.3)\n'
        f'\t\t\t(island_removal_mode 0)\n'
        f'\t\t)\n'
        f'\t\t(polygon\n'
        f'\t\t\t(pts\n'
        f'\t\t\t\t(xy -1 -1) (xy 91 -1) (xy 91 91) (xy -1 91)\n'
        f'\t\t\t)\n'
        f'\t\t)\n'
        f'\t)\n'
    )


def extract_top_level_blocks(text: str, prefix: str):
    spans = []
    pos = 0
    needle = f"\n\t({prefix}"
    while True:
        idx = text.find(needle, pos)
        if idx < 0:
            break
        start = idx + 1
        depth = 0
        i = start
        in_str = False
        while i < len(text):
            ch = text[i]
            if ch == '"' and text[i - 1] != "\\":
                in_str = not in_str
            elif not in_str:
                if ch == "(":
                    depth += 1
                elif ch == ")":
                    depth -= 1
                    if depth == 0:
                        end = i + 1
                        spans.append((start, end))
                        pos = end
                        break
            i += 1
    return spans


def strip_blocks(text: str, prefixes):
    spans = []
    for p in prefixes:
        spans.extend(extract_top_level_blocks(text, p))
    spans.sort(reverse=True)
    for a, b in spans:
        text = text[:a] + text[b:]
    return text


def set_fp_at_and_ref_silk(fp_block: str, x: float, y: float, rot: float, ref_at=None, hide_ref: bool = False):
    rot_norm = rot % 360.0
    rot_str = f" {rot_norm:.4f}".rstrip("0").rstrip(".") if abs(rot_norm) > 1e-6 else ""
    fp_block = re.sub(
        r'(\t\(at\s+)[^\)]+(\))',
        rf'\g<1>{x:.4f} {y:.4f}{rot_str}\2',
        fp_block,
        count=1,
    )

    # KiCad 10 stores board-absolute angles on every (pad ... (at px py [rot])) inside a footprint.
    def _update_pad_at(pm):
        pblk = pm.group(0)
        return re.sub(
            r'(\(at\s+[-\d.]+\s+[-\d.]+)(?:\s+[-\d.]+)?(\))',
            rf'\g<1>{rot_str}\2',
            pblk,
            count=1,
        )

    fp_block = re.sub(
        r'\(pad\s+[^\n]+\n\s+\(at\s+[^\)]+\)',
        _update_pad_at,
        fp_block,
    )

    if ref_at is not None or hide_ref:
        m_ref = re.search(r'\(property "Reference" "[^"]+".*?\n\t\t\)', fp_block, re.S)
        if m_ref:
            rblk = m_ref.group(0)
            if ref_at is not None:
                rx, ry, rrot = ref_at
                rblk = re.sub(r'\(at [^\)]+\)', f'(at {rx:.3f} {ry:.3f} {rrot:.1f})', rblk, count=1)
            if hide_ref and "(hide yes)" not in rblk:
                rblk = rblk.replace('(layer "F.SilkS")', '(layer "F.SilkS")\n\t\t\t(hide yes)')
            fp_block = fp_block[: m_ref.start()] + rblk + fp_block[m_ref.end() :]
    return fp_block


def replace_h5_footprint(fp_block: str) -> str:
    fp_block = re.sub(
        r'\(descr "[^"]*"\)',
        '(descr "32 mm central optical camera lens aperture marker (actual cutout milled via board Edge.Cuts)")',
        fp_block,
        count=1,
    )
    fp_block = re.sub(r'\n\t\t\(pad "" np_thru_hole circle.*?\n\t\t\)', "", fp_block, flags=re.S)
    fp_block = re.sub(
        r'\(fp_rect\s+\(start -16\.25 -16\.25\)\s+\(end 16\.25 16\.25\).*?\n\t\t\)',
        '(fp_circle\n\t\t\t(center 0 0)\n\t\t\t(end 16.25 0)\n\t\t\t(stroke\n\t\t\t\t(width 0.05)\n\t\t\t\t(type solid)\n\t\t\t)\n\t\t\t(fill no)\n\t\t\t(layer "F.CrtYd")\n\t\t\t(uuid "7778b813-abc5-4e79-86f6-fb4088580eb3")\n\t\t)',
        fp_block,
        flags=re.S,
    )
    fp_block = re.sub(
        r'\(fp_rect\s+\(start -16 -16\)\s+\(end 16 16\).*?\n\t\t\)',
        '(fp_circle\n\t\t\t(center 0 0)\n\t\t\t(end 16 0)\n\t\t\t(stroke\n\t\t\t\t(width 0.1)\n\t\t\t\t(type solid)\n\t\t\t)\n\t\t\t(fill no)\n\t\t\t(layer "F.Fab")\n\t\t\t(uuid "80152fa5-82fa-4e4d-81d0-c5d58b086369")\n\t\t)',
        fp_block,
        flags=re.S,
    )
    return fp_block


def rebuild_pcb(pcb_path: str):
    with open(pcb_path, "r", encoding="utf-8") as f:
        text = f.read().replace("\r\n", "\n")

    text = strip_blocks(text, ["segment", "via", "zone", "gr_circle", "gr_line", "gr_arc", "gr_rect", "gr_poly", "gr_text"])

    fp_spans = extract_top_level_blocks(text, "footprint")
    placements = {}

    new_parts = []
    last = 0
    for a, b in fp_spans:
        new_parts.append(text[last:a])
        blk = text[a:b]
        m_ref = re.search(r'\(property "Reference" "([^"]+)"', blk)
        ref = m_ref.group(1) if m_ref else "?"

        if ref.startswith("MK"):
            idx = int(ref[2:]) - 1
            th = 22.5 * idx
            rot = (th + 90.0) % 360.0
            fx, fy = polar(MIC_FP_R, th)
            t_rot = ((rot + 90.0) % 180.0) - 90.0
            ref_local = (-3.60, 2.20, t_rot) if (idx % 4 == 2) else (0.0, 2.90, t_rot)
            blk = set_fp_at_and_ref_silk(blk, fx, fy, rot, ref_at=ref_local)
            placements[ref] = (fx, fy, rot, th)

        elif ref.startswith("C") and ref != "C17":
            idx = int(ref[1:]) - 1
            th_c = 22.5 * idx + 9.0
            rot = (th_c + 90.0) % 360.0
            fx, fy = polar(34.8, th_c)
            blk = set_fp_at_and_ref_silk(blk, fx, fy, rot, hide_ref=True)
            placements[ref] = (fx, fy, rot, th_c)

        elif ref in ("H1", "H2", "H3", "H4"):
            ang_map = {"H1": 45.0, "H2": 135.0, "H3": 225.0, "H4": 315.0}
            fx, fy = polar(40.0, ang_map[ref])
            blk = set_fp_at_and_ref_silk(blk, fx, fy, 0.0, hide_ref=True)
            placements[ref] = (fx, fy, 0.0, ang_map[ref])

        elif ref == "H5":
            blk = replace_h5_footprint(blk)
            blk = set_fp_at_and_ref_silk(blk, CX, CY, 0.0, hide_ref=True)
            placements[ref] = (CX, CY, 0.0, 0.0)

        elif ref == "J1":
            jx, jy, jrot = 33.57, 67.80, 90.0
            blk = set_fp_at_and_ref_silk(blk, jx, jy, jrot, ref_at=(-6.0, 21.5, 0.0))
            placements[ref] = (jx, jy, jrot, 0.0)

        elif ref == "R1":
            rx, ry, rrot = 43.73, 73.50, 270.0
            blk = set_fp_at_and_ref_silk(blk, rx, ry, rrot, ref_at=(0.0, 1.95, 0.0))
            placements[ref] = (rx, ry, rrot, 0.0)

        elif ref == "C17":
            bx, by, brot = 47.20, 74.00, 0.0
            blk = set_fp_at_and_ref_silk(blk, bx, by, brot, ref_at=(3.40, 0.0, 0.0))
            placements[ref] = (bx, by, brot, 0.0)

        new_parts.append(blk)
        last = b
    new_parts.append(text[last:])
    text = "".join(new_parts)

    geom = []

    # 1. Board Outline (90 mm outer circle + 32 mm central lens aperture)
    geom.append(
        f'\t(gr_circle\n\t\t(center {CX:.4f} {CY:.4f})\n\t\t(end {CX + OUTER_R:.4f} {CY:.4f})\n'
        f'\t\t(stroke\n\t\t\t(width 0.05)\n\t\t\t(type default)\n\t\t)\n\t\t(fill no)\n'
        f'\t\t(layer "Edge.Cuts")\n\t\t(uuid "{next_uuid("ec_outer")}")\n\t)\n'
    )
    geom.append(
        f'\t(gr_circle\n\t\t(center {CX:.4f} {CY:.4f})\n\t\t(end {CX + LENS_R:.4f} {CY:.4f})\n'
        f'\t\t(stroke\n\t\t\t(width 0.05)\n\t\t\t(type default)\n\t\t)\n\t\t(fill no)\n'
        f'\t\t(layer "Edge.Cuts")\n\t\t(uuid "{next_uuid("ec_inner")}")\n\t)\n'
    )

    # 1b. Clean Silkscreen Board Legend (upper inner open region, well clear of 16mm lens aperture & copper openings)
    geom.append(
        f'\t(gr_text "16CH PDM ARRAY\\nR=35mm 90mm"\n'
        f'\t\t(at {CX:.4f} 23.5000 0)\n'
        f'\t\t(layer "F.SilkS")\n'
        f'\t\t(uuid "{next_uuid("title_f")}")\n'
        f'\t\t(effects\n'
        f'\t\t\t(font\n'
        f'\t\t\t\t(size 1.2 1.2)\n'
        f'\t\t\t\t(thickness 0.18)\n'
        f'\t\t\t)\n'
        f'\t\t)\n'
        f'\t)\n'
    )

    jx, jy, jrot, _ = placements["J1"]
    j1_pins = {}
    for p in range(1, 21):
        col = (p - 1) // 2
        row = (p - 1) % 2
        j1_pins[p] = rot_pt(jx, jy, jrot, row * 2.54, col * 2.54)

    def mk_pad(idx_0, lx, ly):
        fx, fy, frot, _ = placements[f"MK{idx_0+1}"]
        return rot_pt(fx, fy, frot, lx, ly)

    def cap_pad(idx_0, lx, ly):
        fx, fy, frot, _ = placements[f"C{idx_0+1}"]
        return rot_pt(fx, fy, frot, lx, ly)

    # 2. VDD Power Routing: continuous 360-deg F.Cu ring (R=30.0mm upper, bowed R=30.9mm bottom)
    geom.append(make_arc_segs(vdd_ring_r, 0.0, 360.0, 0.50, "F.Cu", "VDD", step_deg=3.0))

    bx_c17, by_c17, _, _ = placements["C17"]
    c17_p1 = rot_pt(bx_c17, by_c17, 0.0, -0.95, 0.0)
    c17_p2 = rot_pt(bx_c17, by_c17, 0.0, +0.95, 0.0)
    # J1.12 -> J1.11 -> C17.1 -> F.Cu VDD ring at bottom
    geom.append(make_seg(j1_pins[12][0], j1_pins[12][1], j1_pins[11][0], j1_pins[11][1], 0.50, "F.Cu", "VDD"))
    geom.append(make_seg(j1_pins[11][0], j1_pins[11][1], c17_p1[0], c17_p1[1], 0.50, "F.Cu", "VDD"))
    geom.append(make_seg(c17_p1[0], c17_p1[1], c17_p1[0], 75.87, 0.50, "F.Cu", "VDD"))

    for m in range(16):
        th = 22.5 * m
        p5 = mk_pad(m, +0.8375, -1.304)
        p5_elbow = mk_pad(m, +2.85, -1.40)
        c_p1 = cap_pad(m, -0.48, 0.0)
        geom.append(make_polyline([p5, p5_elbow, c_p1], 0.25, "F.Cu", "VDD"))

        ring_ang = th + 4.9
        ring_pt = polar(vdd_ring_r(ring_ang), ring_ang)
        if m % 2 == 1:
            # Odd mics fall in the empty gap between DATA pairs: direct F.Cu radial tap
            geom.append(make_seg(ring_pt[0], ring_pt[1], p5_elbow[0], p5_elbow[1], 0.30, "F.Cu", "VDD"))

            # SELECT (Pin 2) tied to VDD outward around Pad 3 -> own decoupling cap VDD pad
            p2 = mk_pad(m, -0.8375, -0.482)
            p2_out = mk_pad(m, -1.85, -0.482)
            v_sel = mk_pad(m, -1.85, +1.85)
            v_sel_mid = mk_pad(m, 0.0, +2.25)
            v_sel2 = mk_pad(m, +2.85, +1.50)
            geom.append(make_polyline([p2, p2_out, v_sel], 0.20, "F.Cu", "VDD"))
            geom.append(make_via(v_sel[0], v_sel[1], "VDD"))
            geom.append(make_polyline([v_sel, v_sel_mid, v_sel2], 0.20, "B.Cu", "VDD"))
            geom.append(make_via(v_sel2[0], v_sel2[1], "VDD"))
            geom.append(make_seg(v_sel2[0], v_sel2[1], c_p1[0], c_p1[1], 0.20, "F.Cu", "VDD"))
        else:
            # Even mics bridge across their DATA pair arc on B.Cu into the F.Cu VDD ring
            geom.append(make_via(p5_elbow[0], p5_elbow[1], "VDD"))
            geom.append(make_via(ring_pt[0], ring_pt[1], "VDD"))
            geom.append(make_seg(p5_elbow[0], p5_elbow[1], ring_pt[0], ring_pt[1], 0.30, "B.Cu", "VDD"))

    # 3. PDM_CLK_IN & PDM_CLK Distribution (B.Cu Ring at R = 34.0 mm, split left & right from 270 deg)
    rx_p, ry_p, rrot_p, _ = placements["R1"]
    r1_p1 = rot_pt(rx_p, ry_p, rrot_p, -0.51, 0.0)  # PDM_CLK_IN (top, 72.99)
    r1_p2 = rot_pt(rx_p, ry_p, rrot_p, +0.51, 0.0)  # PDM_CLK (bottom, 74.01)
    geom.append(make_seg(j1_pins[9][0], j1_pins[9][1], r1_p1[0], r1_p1[1], 0.25, "F.Cu", "PDM_CLK_IN"))

    geom.append(make_seg(r1_p2[0], r1_p2[1], 43.73, 74.75, 0.25, "F.Cu", "PDM_CLK"))
    geom.append(make_via(43.73, 74.75, "PDM_CLK"))
    clk_bot = polar(CLK_RING_R, 270.0)
    geom.append(make_polyline([(43.73, 74.75), (43.73, 79.00), clk_bot], 0.25, "B.Cu", "PDM_CLK"))
    geom.append(make_arc_segs(CLK_RING_R, 270.0, 93.2, 0.25, "B.Cu", "PDM_CLK", step_deg=4.0))
    geom.append(make_arc_segs(CLK_RING_R, -90.0, 71.0, 0.25, "B.Cu", "PDM_CLK", step_deg=4.0))

    for m in range(16):
        th = 22.5 * m
        p4 = mk_pad(m, +0.8375, -0.482)
        p4_clr = mk_pad(m, +1.85, -0.482)
        v_clk = mk_pad(m, +1.85, +0.15)
        ring_pt = polar(CLK_RING_R, th + 3.1)
        geom.append(make_polyline([p4, p4_clr, v_clk], 0.20, "F.Cu", "PDM_CLK"))
        geom.append(make_via(v_clk[0], v_clk[1], "PDM_CLK"))
        geom.append(make_seg(v_clk[0], v_clk[1], ring_pt[0], ring_pt[1], 0.25, "B.Cu", "PDM_CLK"))

    # 4. DATA_0 .. DATA_7 Routing (8 pairs -> J1.1 .. J1.8)
    pair_mid_pts = {}
    for pair in range(8):
        dname = f"DATA_{pair}"
        m_a, m_b = 2 * pair, 2 * pair + 1
        pa = mk_pad(m_a, -0.8375, -1.304)
        pb = mk_pad(m_b, -0.8375, -1.304)
        th_a = 22.5 * m_a - 1.4
        th_b = 22.5 * m_b - 1.4
        ta = polar(32.15, th_a)
        tb = polar(32.15, th_b)
        geom.append(make_seg(pa[0], pa[1], ta[0], ta[1], 0.20, "F.Cu", dname))
        geom.append(make_seg(pb[0], pb[1], tb[0], tb[1], 0.20, "F.Cu", dname))
        geom.append(make_arc_segs(32.15, th_a, th_b, 0.20, "F.Cu", dname, step_deg=4.5))
        pair_mid_pts[pair] = 0.5 * (th_a + th_b)

    def bridge_to_ring(dname, ang_deg, r_ring, r_outer=32.15):
        """Drops from F.Cu R=32.15 via B.Cu radial bridge directly onto F.Cu r_ring."""
        v_out = polar(31.30, ang_deg)
        v_in = polar(r_ring, ang_deg)
        p_outer = polar(r_outer, ang_deg)
        geom.append(make_seg(p_outer[0], p_outer[1], v_out[0], v_out[1], 0.20, "F.Cu", dname))
        geom.append(make_via(v_out[0], v_out[1], dname))
        geom.append(make_seg(v_out[0], v_out[1], v_in[0], v_in[1], 0.20, "B.Cu", dname))
        geom.append(make_via(v_in[0], v_in[1], dname))

    # Left-side concentric arcs + 100% planar F.Cu fanout into J1
    left_specs = [
        (5, 21.6, pair_mid_pts[5], 232.0, 6),
        (3, 23.0, pair_mid_pts[3], 231.0, 4),
        (2, 24.4, pair_mid_pts[2], 228.0, 3),
        (4, 25.8, pair_mid_pts[4], 228.0, 5),
    ]
    for pair, r_ring, th_s, th_e, jpin in left_specs:
        dname = f"DATA_{pair}"
        bridge_to_ring(dname, th_s, r_ring)
        geom.append(make_arc_segs(r_ring, th_s, th_e, 0.20, "F.Cu", dname, step_deg=4.0))
        arc_end = polar(r_ring, th_e)
        px, py = j1_pins[jpin]
        if jpin == 6:
            geom.append(make_polyline([arc_end, (px, arc_end[1]), (px, py)], 0.20, "F.Cu", dname))
        elif jpin == 4:
            geom.append(make_polyline([arc_end, (32.56, 63.75), (px, 63.75), (px, py)], 0.20, "F.Cu", dname))
        elif jpin == 3:
            geom.append(make_polyline([arc_end, (31.50, 69.55), (px, 69.55), (px, py)], 0.20, "F.Cu", dname))
        elif jpin == 5:
            geom.append(make_polyline([arc_end, (30.90, 70.45), (px, 70.45), (px, py)], 0.20, "F.Cu", dname))

    # Right-side concentric arcs + non-crossing B.Cu channels into J1
    d1_th = pair_mid_pts[1]
    bridge_to_ring("DATA_1", d1_th, 24.4)
    geom.append(make_arc_segs(24.4, d1_th, -30.0, 0.20, "F.Cu", "DATA_1", step_deg=4.0))
    v_d1 = polar(24.4, -30.0)
    geom.append(make_via(v_d1[0], v_d1[1], "DATA_1"))
    px2, py2 = j1_pins[2]
    geom.append(make_polyline([v_d1, (v_d1[0], 62.40), (px2, 62.40), (px2, py2)], 0.20, "B.Cu", "DATA_1"))

    d7_th = pair_mid_pts[7] - 360.0
    bridge_to_ring("DATA_7", d7_th, 27.2)
    geom.append(make_arc_segs(27.2, d7_th, -43.0, 0.20, "F.Cu", "DATA_7", step_deg=4.0))
    v_d7 = polar(27.2, -43.0)
    geom.append(make_via(v_d7[0], v_d7[1], "DATA_7"))
    px8, py8 = j1_pins[8]
    geom.append(make_polyline([v_d7, (px8, v_d7[1]), (px8, py8)], 0.20, "B.Cu", "DATA_7"))

    d0_th = pair_mid_pts[0]
    bridge_to_ring("DATA_0", d0_th, 25.8)
    geom.append(make_arc_segs(25.8, d0_th, -54.0, 0.20, "F.Cu", "DATA_0", step_deg=4.0))
    v_d0 = polar(25.8, -54.0)
    geom.append(make_via(v_d0[0], v_d0[1], "DATA_0"))
    px1, py1 = j1_pins[1]
    geom.append(make_polyline([v_d0, (v_d0[0], 71.00), (px1, 71.00), (px1, py1)], 0.20, "B.Cu", "DATA_0"))

    # DATA_6 (bottom pair ~280 deg): B.Cu north to y=72.40 -> via at J1.7 x=41.19 -> F.Cu into J1.7
    p_d6 = polar(32.15, pair_mid_pts[6])
    px7, py7 = j1_pins[7]
    geom.append(make_via(p_d6[0], p_d6[1], "DATA_6"))
    geom.append(make_polyline([p_d6, (p_d6[0], 72.40), (px7, 72.40)], 0.20, "B.Cu", "DATA_6"))
    geom.append(make_via(px7, 72.40, "DATA_6"))
    geom.append(make_seg(px7, 72.40, px7, py7, 0.20, "F.Cu", "DATA_6"))

    # 5. Direct GND Connections (solid grounding + >0.33mm NPTH clearance on MK Pad 3 stubs)
    geom.append(make_seg(c17_p2[0], c17_p2[1], j1_pins[13][0], j1_pins[13][1], 0.50, "F.Cu", "GND"))
    for p_gnd in (13, 14, 15, 16, 17, 18, 19, 20):
        gx, gy = j1_pins[p_gnd]
        if p_gnd % 2 == 1 and p_gnd < 19:
            nx, ny = j1_pins[p_gnd + 2]
            geom.append(make_seg(gx, gy, nx, ny, 0.50, "F.Cu", "GND"))
        if p_gnd % 2 == 1:
            ex, ey = j1_pins[p_gnd + 1]
            geom.append(make_seg(gx, gy, ex, ey, 0.50, "F.Cu", "GND"))

    for m in range(16):
        th = 22.5 * m
        # Start outside NPTH Keepout: local (0, +1.50) overlaps Pad 3 copper ring (1.2825..1.5825)
        # while staying >0.35 mm clear of the 0.5 mm acoustic port NPTH.
        p3_outer = mk_pad(m, 0.0, +1.50)
        v_ang = th - 5.0 if (m % 4 == 2) else th
        vg3 = polar(37.7, v_ang)
        if m % 4 == 2:
            p3_mid = mk_pad(m, 0.0, +1.85)
            geom.append(make_polyline([p3_outer, p3_mid, vg3], 0.25, "F.Cu", "GND"))
        else:
            geom.append(make_seg(p3_outer[0], p3_outer[1], vg3[0], vg3[1], 0.25, "F.Cu", "GND"))
        geom.append(make_via(vg3[0], vg3[1], "GND"))

        # Cap Pin 2 (GND) -> short stub outward to GND via
        cp2 = cap_pad(m, +0.48, 0.0)
        vg_cap = polar(36.8, th + 10.5)
        geom.append(make_seg(cp2[0], cp2[1], vg_cap[0], vg_cap[1], 0.25, "F.Cu", "GND"))
        geom.append(make_via(vg_cap[0], vg_cap[1], "GND"))

        # Even mics (m % 2 == 0): Pin 2 (SELECT) tied directly to GND via
        if m % 2 == 0:
            p2 = mk_pad(m, -0.8375, -0.482)
            s1 = mk_pad(m, -1.85, -0.482)
            s2 = mk_pad(m, -1.85, +0.95)
            geom.append(make_polyline([p2, s1, s2], 0.25, "F.Cu", "GND"))
            geom.append(make_via(s2[0], s2[1], "GND"))

    # 6. Perimeter & Inner-Aperture GND Stitching Vias
    for k in range(24):
        ang = 15.0 * k
        if min(abs(((ang - h + 180) % 360) - 180) for h in (45, 135, 225, 315)) > 8.0:
            vx, vy = polar(42.5, ang)
            geom.append(make_via(vx, vy, "GND"))

    for k in range(16):
        ang = 22.5 * k
        if not (230.0 <= ang <= 310.0):
            vx, vy = polar(18.2, ang)
            geom.append(make_via(vx, vy, "GND"))

    # Inter-pair GND stitching vias tying outer F.Cu pour (R>30.9) directly to inner B.Cu pour (R<33.8)
    for ang in (36.0, 81.0, 126.0, 171.0, 216.0, 306.0, 351.0):
        vx, vy = polar(32.2, ang)
        geom.append(make_via(vx, vy, "GND"))

    # 7. Dual-Layer Solid GND Copper Pours (always remove isolated islands)
    geom.append(make_zone("F.Cu"))
    geom.append(make_zone("B.Cu"))

    idx_end = text.rfind(")")
    out_text = text[:idx_end] + "".join(geom) + ")\n"
    with open(pcb_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(out_text)
    print(f"Rebuilt {pcb_path} successfully.")


if __name__ == "__main__":
    pcb_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), "90mm-ultrasonic-microphone-array.kicad_pcb")
    rebuild_pcb(pcb_file)
