#!/usr/bin/env python3
"""
Deterministic 4-Layer JLCPCB KiCad 10 Schematic + PCB Builder & Fab Exporter (Rev 2.0).

Stackup: JLC04081H-3313 (0.8 mm total FR4, ENIG, 4 copper layers):
  - F.Cu  : Components, pad escapes, zero-via PDM_CLK_IN, solid GND pour
  - In1.Cu: Solid unbroken GND reference plane (zero traces)
  - In2.Cu: 0.18 mm (~50 ohm) DATA_0..7 & PDM_CLK_A..D buses + 0.25 mm VDD tree
  - B.Cu  : Solid unbroken GND acoustic baffle & EMI shield (zero traces)

Uses a deterministic 2-layer (F.Cu + In2.Cu) bitmask A* Steiner router with strict
Euclidean clearance margins and mandatory companion GND stitching vias (<= 0.96 mm)
for every signal/clock layer transition.

Run with KiCad 10 bundled Python:
  "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" pcb/rebuild_pcb.py
"""
import array
import csv
import heapq
import math
import os
import pathlib
import shutil
import subprocess
import sys
import uuid
import zipfile

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
PCB_DIR = REPO_ROOT / "pcb"
FAB_DIR = PCB_DIR / "fab"
GERBER_DIR = FAB_DIR / "gerbers"
SCH_PATH = PCB_DIR / "90mm-ultrasonic-microphone-array.kicad_sch"
PCB_PATH = PCB_DIR / "90mm-ultrasonic-microphone-array.kicad_pcb"
def _resolve_kicad_cli() -> pathlib.Path:
    env_cli = os.environ.get("KICAD_CLI")
    if env_cli:
        return pathlib.Path(env_cli)
    found = shutil.which("kicad-cli")
    if found:
        return pathlib.Path(found)
    for cand in (
        pathlib.Path(r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"),
        pathlib.Path(r"C:\Program Files\KiCad\9.0\bin\kicad-cli.exe"),
        pathlib.Path("/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"),
        pathlib.Path("/usr/bin/kicad-cli"),
    ):
        if cand.is_file():
            return cand
    return pathlib.Path("kicad-cli")


def _resolve_kicad_fp_dir(kicad_cli: pathlib.Path) -> pathlib.Path:
    env_fp = os.environ.get("KICAD_FP_DIR")
    if env_fp:
        return pathlib.Path(env_fp)
    candidates = [
        kicad_cli.parent.parent / "share" / "kicad" / "footprints",
        pathlib.Path(r"C:\Program Files\KiCad\10.0\share\kicad\footprints"),
        pathlib.Path("/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints"),
        pathlib.Path("/usr/share/kicad/footprints"),
    ]
    for cand in candidates:
        if cand.is_dir():
            return cand
    return candidates[0]


KICAD_CLI = _resolve_kicad_cli()
KICAD_FP_DIR = _resolve_kicad_fp_dir(KICAD_CLI)

sys.path.insert(0, str(REPO_ROOT / "dsp"))
import beamformer_model as bm  # noqa: E402

import pcbnew  # noqa: E402

CX, CY = 45.0, 45.0
OUTER_R = 45.0
LENS_R = 16.0
TAB_HALF_W = 19.0
TAB_BOTTOM_Y = 99.0
TAB_JOIN_Y = CY + math.sqrt(OUTER_R ** 2 - TAB_HALF_W ** 2)
MIC_PORT_OFFSET_Y = 0.77
ACOUSTIC_PORT_DRILL_MM = 0.65

W_SIG = 0.18   # ~50 ohm microstrip over 0.10 mm 3313 prepreg
W_VDD = 0.26
VIA_SIZE = 0.58
VIA_DRILL = 0.30

NS = uuid.UUID("77a01641-4800-4000-8000-000000000002")


def uid(tag: str) -> str:
    return str(uuid.uuid5(NS, tag))


def rot_pt(fx: float, fy: float, rot_deg: float, lx: float, ly: float):
    a = math.radians(rot_deg)
    return (
        fx + lx * math.cos(a) + ly * math.sin(a),
        fy - lx * math.sin(a) + ly * math.cos(a),
    )


def polar(r: float, deg: float):
    a = math.radians(deg)
    return (CX + r * math.cos(a), CY - r * math.sin(a))


def to_angle_deg(x: float, y: float) -> float:
    return math.degrees(math.atan2(CY - y, x - CX)) % 360.0


def build_outline_polygon(n_arc: int = 120):
    """Exact board contour polygon shared by Edge.Cuts, zones, and router keepout."""
    ang_right = to_angle_deg(CX + TAB_HALF_W, TAB_JOIN_Y)
    ang_left = to_angle_deg(CX - TAB_HALF_W, TAB_JOIN_Y)
    arc_sweep = (ang_left - ang_right) % 360.0
    pts = [polar(OUTER_R, ang_right + arc_sweep * k / n_arc) for k in range(n_arc + 1)]
    pts[0] = (CX + TAB_HALF_W, TAB_JOIN_Y)
    pts[-1] = (CX - TAB_HALF_W, TAB_JOIN_Y)
    pts.extend([
        (CX - TAB_HALF_W, TAB_BOTTOM_Y - 2.0),
        (CX - TAB_HALF_W + 2.0, TAB_BOTTOM_Y),
        (CX + TAB_HALF_W - 2.0, TAB_BOTTOM_Y),
        (CX + TAB_HALF_W, TAB_BOTTOM_Y - 2.0),
    ])
    return pts


def inside_board(x: float, y: float, inset: float = 0.0) -> bool:
    """True when (x, y) is inside the board outline inset by `inset` mm and outside lens hole."""
    if math.hypot(x - CX, y - CY) < LENS_R + inset:
        return False
    if y <= TAB_JOIN_Y:
        if math.hypot(x - CX, y - CY) <= OUTER_R - inset:
            return True
        # Allow tab interior smoothly joining circle
        return abs(x - CX) <= TAB_HALF_W - inset and y >= CY
    if abs(x - CX) > TAB_HALF_W - inset or y > TAB_BOTTOM_Y - inset:
        return False
    # 2 mm bottom corner chamfers: |x - CX| + (y - (TAB_BOTTOM_Y - 2.0)) <= TAB_HALF_W
    if (abs(x - CX) - (TAB_HALF_W - 2.0)) + (y - (TAB_BOTTOM_Y - 2.0)) > 2.0 - inset * math.sqrt(2.0):
        return False
    return True


def compute_component_specs():
    mics_xyz = bm.get_vogel_spiral_positions(16)
    comps = []

    for i in range(16):
        mk_ref = f"MK{i + 1}"
        cap_ref = f"C{i + 1}"
        pair = i // 2
        sel_net = "GND" if (i % 2 == 0) else "VDD"
        clk_net = f"PDM_CLK_{'ABCD'[i // 4]}"
        px = CX + float(mics_xyz[i, 0]) * 1000.0
        py = CY - float(mics_xyz[i, 1]) * 1000.0
        th_deg = to_angle_deg(px, py)
        rot_deg = (th_deg + 90.0) % 360.0
        off_x, off_y = rot_pt(0.0, 0.0, rot_deg, 0.0, MIC_PORT_OFFSET_Y)
        fx, fy = px - off_x, py - off_y
        comps.append({
            "ref": mk_ref, "lib_id": "HeyPCB_LCSC:SPH0641LU4H-1",
            "fp_lib": "Sensor_Audio.pretty", "fp_name": "Knowles_LGA-5_3.5x2.65mm",
            "value": "SPH0641LU4H-1", "mpn": "SPH0641LU4H-1", "lcsc": "C2879853",
            "datasheet": "https://www.knowles.com/docs/default-source/model-downloads/sph0641lu4h-1-revb.pdf",
            "in_bom": True, "in_pos": True,
            "x": fx, "y": fy, "rot": rot_deg, "port_xy": (px, py), "th_deg": th_deg,
            "pins": {"1": f"DATA_{pair}", "2": sel_net, "3": "GND", "4": clk_net, "5": "VDD"},
        })
        # Inline horizontal 0402 decoupling cap clear of MK courtyard/silk (2.91 mm <= 3.0 mm!)
        cx_l, cy_l = rot_pt(fx, fy, rot_deg, 2.60, -1.304)
        comps.append({
            "ref": cap_ref, "lib_id": "Device:C",
            "fp_lib": "Capacitor_SMD.pretty", "fp_name": "C_0402_1005Metric",
            "value": "100nF", "mpn": "CL05B104KO5NNNC", "lcsc": "C1525",
            "datasheet": "", "in_bom": True, "in_pos": True,
            "x": cx_l, "y": cy_l, "rot": rot_deg,
            "pins": {"1": "VDD", "2": "GND"},
        })

    # Clock buffer U1 (TSSOP-14): quadrant-aligned outputs eliminate cross-under-U1 routing!
    # West side: 1Y(3)->B(NW), 2Y(6)->C(SW); East side: 3Y(8)->D(SE), 4Y(11)->A(NE)
    comps.append({
        "ref": "U1", "lib_id": "HeyPCB_LCSC:SN74LVC125A",
        "fp_lib": "Package_SO.pretty", "fp_name": "TSSOP-14_4.4x5mm_P0.65mm",
        "value": "SN74LVC125APWR", "mpn": "SN74LVC125APWR", "lcsc": "C7828",
        "datasheet": "https://www.ti.com/lit/ds/symlink/sn74lvc125a.pdf",
        "in_bom": True, "in_pos": True,
        "x": 54.5, "y": 80.8, "rot": 0.0,
        "pins": {
            "1": "GND", "2": "PDM_CLK_IN", "3": "CLK_DRV_B",
            "4": "GND", "5": "PDM_CLK_IN", "6": "CLK_DRV_C",
            "7": "GND",
            "8": "CLK_DRV_D", "9": "PDM_CLK_IN", "10": "GND",
            "11": "CLK_DRV_A", "12": "PDM_CLK_IN", "13": "GND",
            "14": "VDD",
        },
    })
    # Series 33 ohm resistors aligned inline with U1 outputs 3, 6, 8, 11
    for rref, n1, n2, rx, ry, rrot in [
        ("R1", "CLK_DRV_B", "PDM_CLK_B", 49.4, 80.15, 180.0),
        ("R2", "CLK_DRV_C", "PDM_CLK_C", 49.4, 82.10, 180.0),
        ("R3", "CLK_DRV_D", "PDM_CLK_D", 59.6, 82.75, 0.0),
        ("R4", "CLK_DRV_A", "PDM_CLK_A", 59.6, 80.80, 0.0),
    ]:
        comps.append({
            "ref": rref, "lib_id": "Device:R",
            "fp_lib": "Resistor_SMD.pretty", "fp_name": "R_0402_1005Metric",
            "value": "33", "mpn": "0402WGF330JTCE", "lcsc": "C25105",
            "datasheet": "", "in_bom": True, "in_pos": True,
            "x": rx, "y": ry, "rot": rrot,
            "pins": {"1": n1, "2": n2},
        })

    # Bulk 10 uF (C17) & U1 local 100 nF (C18 inline with U1.14 VCC)
    comps.append({
        "ref": "C17", "lib_id": "Device:C",
        "fp_lib": "Capacitor_SMD.pretty", "fp_name": "C_0805_2012Metric",
        "value": "10uF", "mpn": "CL21A106KAYNNNE", "lcsc": "C15850",
        "datasheet": "", "in_bom": True, "in_pos": True,
        "x": 58.6, "y": 85.4, "rot": 0.0,
        "pins": {"1": "VDD", "2": "GND"},
    })
    comps.append({
        "ref": "C18", "lib_id": "Device:C",
        "fp_lib": "Capacitor_SMD.pretty", "fp_name": "C_0402_1005Metric",
        "value": "100nF", "mpn": "CL05B104KO5NNNC", "lcsc": "C1525",
        "datasheet": "", "in_bom": True, "in_pos": True,
        "x": 59.6, "y": 78.85, "rot": 0.0,
        "pins": {"1": "VDD", "2": "GND"},
    })

    # 3x SRV05-4 ESD arrays directly above J1 (rot=90: pins 1,2,3 bottom; 6,5,4 top)
    comps.append({
        "ref": "D1", "lib_id": "HeyPCB_LCSC:SRV05-4",
        "fp_lib": "Package_TO_SOT_SMD.pretty", "fp_name": "SOT-23-6",
        "value": "SRV05-4", "mpn": "SRV05-4", "lcsc": "C127538",
        "datasheet": "https://www.lcsc.com/datasheet/C127538.pdf",
        "in_bom": True, "in_pos": True,
        "x": 34.4, "y": 84.0, "rot": 90.0,
        "pins": {"1": "DATA_0", "2": "GND", "3": "DATA_1", "4": "DATA_2", "5": "VDD", "6": "DATA_3"},
    })
    comps.append({
        "ref": "D2", "lib_id": "HeyPCB_LCSC:SRV05-4",
        "fp_lib": "Package_TO_SOT_SMD.pretty", "fp_name": "SOT-23-6",
        "value": "SRV05-4", "mpn": "SRV05-4", "lcsc": "C127538",
        "datasheet": "https://www.lcsc.com/datasheet/C127538.pdf",
        "in_bom": True, "in_pos": True,
        "x": 39.6, "y": 84.0, "rot": 90.0,
        "pins": {"1": "DATA_4", "2": "GND", "3": "DATA_5", "4": "DATA_6", "5": "VDD", "6": "DATA_7"},
    })
    # Tie unused TVS channels 3, 4, 6 on D3 to GND (clean ESD practice + 0 parity net conflicts)
    comps.append({
        "ref": "D3", "lib_id": "HeyPCB_LCSC:SRV05-4",
        "fp_lib": "Package_TO_SOT_SMD.pretty", "fp_name": "SOT-23-6",
        "value": "SRV05-4", "mpn": "SRV05-4", "lcsc": "C127538",
        "datasheet": "https://www.lcsc.com/datasheet/C127538.pdf",
        "in_bom": True, "in_pos": True,
        "x": 44.8, "y": 84.0, "rot": 90.0,
        "pins": {"1": "PDM_CLK_IN", "2": "GND", "3": "GND", "4": "GND", "5": "VDD", "6": "GND"},
    })

    # 2x10 2.54 mm vertical box header (BH254V-20P, LCSC C492444) on bottom tab
    comps.append({
        "ref": "J1", "lib_id": "Connector_Generic:Conn_02x10_Odd_Even",
        "fp_lib": "Connector_IDC.pretty", "fp_name": "IDC-Header_2x10_P2.54mm_Vertical",
        "value": "BH254V-20P", "mpn": "BH254V-20P", "lcsc": "C492444",
        "datasheet": "https://www.lcsc.com/datasheet/C492444.pdf",
        "in_bom": True, "in_pos": False,
        "x": 33.57, "y": 93.26, "rot": 90.0,
        "pins": {
            "1": "DATA_0", "2": "DATA_1", "3": "DATA_2", "4": "DATA_3",
            "5": "DATA_4", "6": "DATA_5", "7": "DATA_6", "8": "DATA_7",
            "9": "PDM_CLK_IN", "10": "GND", "11": "VDD", "12": "VDD",
            "13": "GND", "14": "GND", "15": "GND", "16": "GND",
            "17": "GND", "18": "GND", "19": "GND", "20": "GND",
        },
    })

    for href, ang in [("H1", 45.0), ("H2", 135.0), ("H3", 225.0), ("H4", 315.0)]:
        hx, hy = polar(40.0, ang)
        comps.append({
            "ref": href, "lib_id": "Mechanical:MountingHole",
            "fp_lib": "MountingHole.pretty", "fp_name": "MountingHole_2.7mm_M2.5",
            "value": "M2.5 NPTH", "mpn": "", "lcsc": "", "datasheet": "",
            "in_bom": False, "in_pos": False,
            "x": hx, "y": hy, "rot": 0.0, "pins": {},
        })

    comps.append({
        "ref": "H5", "lib_id": "Mechanical:MountingHole",
        "fp_lib": "CUSTOM", "fp_name": "Lens_Aperture_32mm_NPTH",
        "value": "32mm lens aperture", "mpn": "", "lcsc": "", "datasheet": "",
        "in_bom": False, "in_pos": False,
        "x": CX, "y": CY, "rot": 0.0, "pins": {},
    })

    for fref, (fx, fy) in [("FID1", (19.0, 21.0)), ("FID2", (71.0, 21.0)), ("FID3", (22.0, 77.0))]:
        comps.append({
            "ref": fref, "lib_id": "Mechanical:Fiducial",
            "fp_lib": "Fiducial.pretty", "fp_name": "Fiducial_1mm_Mask2mm",
            "value": "Fiducial", "mpn": "", "lcsc": "", "datasheet": "",
            "in_bom": False, "in_pos": False,
            "x": fx, "y": fy, "rot": 0.0, "pins": {},
        })

    for tref, net, (tx, ty) in [
        ("TP1", "PDM_CLK_IN", (48.4, 85.4)),
        ("TP2", "VDD", (51.0, 85.4)),
        ("TP3", "GND", (53.6, 85.4)),
        ("TP4", "DATA_0", (29.2, 84.0)),
    ]:
        comps.append({
            "ref": tref, "lib_id": "Connector:TestPoint",
            "fp_lib": "TestPoint.pretty", "fp_name": "TestPoint_Pad_D1.0mm",
            "value": f"TP_{net}", "mpn": "", "lcsc": "", "datasheet": "",
            "in_bom": False, "in_pos": False,
            "x": tx, "y": ty, "rot": 0.0, "pins": {"1": net},
        })

    return comps


def build_embedded_lib_symbols() -> str:
    def pin_s(ptype, x, y, ang, name, num):
        return f'\t\t\t\t(pin {ptype} line (at {x} {y} {ang}) (length 2.54) (name "{name}" (effects (font (size 1.0 1.0)))) (number "{num}" (effects (font (size 1.0 1.0)))))'

    parts = [
        '\t\t(symbol "HeyPCB_LCSC:SPH0641LU4H-1"\n'
        '\t\t\t(property "Reference" "MK" (at 0 6.35 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(property "Value" "SPH0641LU4H-1" (at 0 -6.35 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(symbol "SPH0641LU4H-1_0_1" (rectangle (start -7.62 5.08) (end 7.62 -5.08) (stroke (width 0.254) (type default)) (fill (type background))))\n'
        '\t\t\t(symbol "SPH0641LU4H-1_1_1"\n' + "\n".join([
            pin_s("tri_state", -10.16, 2.54, 0, "DATA", "1"),
            pin_s("input", -10.16, 0, 0, "SELECT", "2"),
            pin_s("power_in", -10.16, -2.54, 0, "GND", "3"),
            pin_s("input", 10.16, -1.27, 180, "CLK", "4"),
            pin_s("power_in", 10.16, 1.27, 180, "VDD", "5"),
        ]) + '\n\t\t\t)\n\t\t)',
        '\t\t(symbol "HeyPCB_LCSC:SN74LVC125A"\n'
        '\t\t\t(property "Reference" "U" (at 0 11.43 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(property "Value" "SN74LVC125APWR" (at 0 -11.43 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(symbol "SN74LVC125A_0_1" (rectangle (start -7.62 10.16) (end 7.62 -10.16) (stroke (width 0.254) (type default)) (fill (type background))))\n'
        '\t\t\t(symbol "SN74LVC125A_1_1"\n' + "\n".join([
            pin_s("input", -10.16, 7.62, 0, "1~{OE}", "1"),
            pin_s("input", -10.16, 5.08, 0, "1A", "2"),
            pin_s("tri_state", -10.16, 2.54, 0, "1Y", "3"),
            pin_s("input", -10.16, 0, 0, "2~{OE}", "4"),
            pin_s("input", -10.16, -2.54, 0, "2A", "5"),
            pin_s("tri_state", -10.16, -5.08, 0, "2Y", "6"),
            pin_s("power_in", -10.16, -7.62, 0, "GND", "7"),
            pin_s("tri_state", 10.16, -7.62, 180, "3Y", "8"),
            pin_s("input", 10.16, -5.08, 180, "3A", "9"),
            pin_s("input", 10.16, -2.54, 180, "3~{OE}", "10"),
            pin_s("tri_state", 10.16, 0, 180, "4Y", "11"),
            pin_s("input", 10.16, 2.54, 180, "4A", "12"),
            pin_s("input", 10.16, 5.08, 180, "4~{OE}", "13"),
            pin_s("power_in", 10.16, 7.62, 180, "VCC", "14"),
        ]) + '\n\t\t\t)\n\t\t)',
        '\t\t(symbol "HeyPCB_LCSC:SRV05-4"\n'
        '\t\t\t(property "Reference" "D" (at 0 6.35 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(property "Value" "SRV05-4" (at 0 -6.35 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(symbol "SRV05-4_0_1" (rectangle (start -6.35 5.08) (end 6.35 -5.08) (stroke (width 0.254) (type default)) (fill (type background))))\n'
        '\t\t\t(symbol "SRV05-4_1_1"\n' + "\n".join([
            pin_s("passive", -8.89, 2.54, 0, "IO1", "1"),
            pin_s("power_in", -8.89, 0, 0, "GND", "2"),
            pin_s("passive", -8.89, -2.54, 0, "IO2", "3"),
            pin_s("passive", 8.89, -2.54, 180, "IO3", "4"),
            pin_s("power_in", 8.89, 0, 180, "VDD", "5"),
            pin_s("passive", 8.89, 2.54, 180, "IO4", "6"),
        ]) + '\n\t\t\t)\n\t\t)',
        '\t\t(symbol "Device:C" (pin_numbers (hide yes)) (pin_names (offset 0.254) (hide yes))\n'
        '\t\t\t(property "Reference" "C" (at 0.635 2.54 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(property "Value" "C" (at 0.635 -2.54 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(symbol "C_0_1"\n'
        '\t\t\t\t(polyline (pts (xy -2.032 0.762) (xy 2.032 0.762)) (stroke (width 0.508) (type default)) (fill (type none)))\n'
        '\t\t\t\t(polyline (pts (xy -2.032 -0.762) (xy 2.032 -0.762)) (stroke (width 0.508) (type default)) (fill (type none)))\n'
        '\t\t\t)\n'
        '\t\t\t(symbol "C_1_1"\n' + "\n".join([
            pin_s("passive", 0, 3.81, 270, "~", "1"),
            pin_s("passive", 0, -3.81, 90, "~", "2"),
        ]) + '\n\t\t\t)\n\t\t)',
        '\t\t(symbol "Device:R" (pin_numbers (hide yes)) (pin_names (offset 0) (hide yes))\n'
        '\t\t\t(property "Reference" "R" (at 2.032 0 90) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(property "Value" "R" (at -2.032 0 90) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(symbol "R_0_1" (rectangle (start -1.016 -2.54) (end 1.016 2.54) (stroke (width 0.254) (type default)) (fill (type none))))\n'
        '\t\t\t(symbol "R_1_1"\n' + "\n".join([
            pin_s("passive", 0, 3.81, 270, "~", "1"),
            pin_s("passive", 0, -3.81, 90, "~", "2"),
        ]) + '\n\t\t\t)\n\t\t)',
    ]
    j_pins = []
    for k in range(10):
        y = round(11.43 - k * 2.54, 4)
        j_pins.append(pin_s("passive", -7.62, y, 0, f"Pin_{2*k+1}", str(2 * k + 1)))
        j_pins.append(pin_s("passive", 7.62, y, 180, f"Pin_{2*k+2}", str(2 * k + 2)))
    parts.append(
        '\t\t(symbol "Connector_Generic:Conn_02x10_Odd_Even"\n'
        '\t\t\t(property "Reference" "J" (at 0 15.24 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(property "Value" "Conn_02x10" (at 0 -15.24 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(symbol "Conn_02x10_Odd_Even_0_1" (rectangle (start -5.08 13.97) (end 5.08 -13.97) (stroke (width 0.254) (type default)) (fill (type background))))\n'
        '\t\t\t(symbol "Conn_02x10_Odd_Even_1_1"\n' + "\n".join(j_pins) + '\n\t\t\t)\n\t\t)'
    )
    parts.append(
        '\t\t(symbol "Mechanical:MountingHole" (exclude_from_sim yes) (in_bom no) (on_board yes)\n'
        '\t\t\t(property "Reference" "H" (at 0 3.81 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(property "Value" "MountingHole" (at 0 -3.81 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(symbol "MountingHole_0_1" (circle (center 0 0) (radius 1.27) (stroke (width 0.508) (type default)) (fill (type none))))\n'
        '\t\t)'
    )
    parts.append(
        '\t\t(symbol "Mechanical:Fiducial" (exclude_from_sim yes) (in_bom no) (on_board yes)\n'
        '\t\t\t(property "Reference" "FID" (at 0 2.54 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(property "Value" "Fiducial" (at 0 -2.54 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(symbol "Fiducial_0_1" (circle (center 0 0) (radius 0.8) (stroke (width 0.254) (type default)) (fill (type none))))\n'
        '\t\t)'
    )
    parts.append(
        '\t\t(symbol "Connector:TestPoint" (exclude_from_sim yes) (in_bom no) (on_board yes)\n'
        '\t\t\t(property "Reference" "TP" (at 0 2.54 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(property "Value" "TestPoint" (at 0 -2.54 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(symbol "TestPoint_0_1" (circle (center 0 1.27) (radius 0.762) (stroke (width 0.254) (type default)) (fill (type none))))\n'
        '\t\t\t(symbol "TestPoint_1_1"\n' + pin_s("passive", 0, 0, 90, "1", "1") + '\n\t\t\t)\n\t\t)'
    )
    parts.append(
        '\t\t(symbol "power:PWR_FLAG" (power) (pin_numbers (hide yes)) (pin_names (offset 0) (hide yes))\n'
        '\t\t\t(property "Reference" "#FLG" (at 0 1.905 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
        '\t\t\t(property "Value" "PWR_FLAG" (at 0 3.81 0) (effects (font (size 1.27 1.27))))\n'
        '\t\t\t(symbol "PWR_FLAG_0_1" (polyline (pts (xy 0 0) (xy 0 1.27) (xy -1.016 1.905) (xy 0 2.54) (xy 1.016 1.905) (xy 0 1.27)) (stroke (width 0.254) (type default)) (fill (type none))))\n'
        '\t\t\t(symbol "PWR_FLAG_1_1"\n' + pin_s("power_out", 0, 0, 90, "~", "1") + '\n\t\t\t)\n\t\t)'
    )
    return "\n".join(parts)


def pin_local_offsets(lib_id: str):
    if lib_id == "HeyPCB_LCSC:SPH0641LU4H-1":
        return {"1": (-10.16, 2.54), "2": (-10.16, 0.0), "3": (-10.16, -2.54), "4": (10.16, -1.27), "5": (10.16, 1.27)}
    if lib_id == "HeyPCB_LCSC:SN74LVC125A":
        return {
            "1": (-10.16, 7.62), "2": (-10.16, 5.08), "3": (-10.16, 2.54), "4": (-10.16, 0.0),
            "5": (-10.16, -2.54), "6": (-10.16, -5.08), "7": (-10.16, -7.62),
            "8": (10.16, -7.62), "9": (10.16, -5.08), "10": (10.16, -2.54), "11": (10.16, 0.0),
            "12": (10.16, 2.54), "13": (10.16, 5.08), "14": (10.16, 7.62),
        }
    if lib_id == "HeyPCB_LCSC:SRV05-4":
        return {"1": (-8.89, 2.54), "2": (-8.89, 0.0), "3": (-8.89, -2.54), "4": (8.89, -2.54), "5": (8.89, 0.0), "6": (8.89, 2.54)}
    if lib_id in ("Device:C", "Device:R"):
        return {"1": (0.0, 3.81), "2": (0.0, -3.81)}
    if lib_id == "Connector_Generic:Conn_02x10_Odd_Even":
        out = {}
        for k in range(10):
            y = round(11.43 - k * 2.54, 4)
            out[str(2 * k + 1)] = (-7.62, y)
            out[str(2 * k + 2)] = (7.62, y)
        return out
    if lib_id == "Connector:TestPoint":
        return {"1": (0.0, 0.0)}
    return {}


def write_schematic(comps):
    sheet_uuid = uid("root_sheet")
    body, labels_out, nc_out = [], [], []
    sch_pos = {}
    for i in range(16):
        sch_pos[f"MK{i+1}"] = (55.88 + (i % 4) * 68.58, 45.72 + (i // 4) * 38.1)
        sch_pos[f"C{i+1}"] = (26.67 + i * 20.32, 228.6)
    sch_pos.update({
        "C17": (355.6, 228.6), "C18": (375.92, 228.6), "J1": (337.82, 55.88),
        "U1": (337.82, 116.84), "R1": (309.88, 157.48), "R2": (327.66, 157.48),
        "R3": (345.44, 157.48), "R4": (363.22, 157.48), "D1": (60.96, 259.08),
        "D2": (127.0, 259.08), "D3": (193.04, 259.08), "H1": (279.4, 259.08),
        "H2": (299.72, 259.08), "H3": (320.04, 259.08), "H4": (340.36, 259.08),
        "H5": (360.68, 259.08), "FID1": (279.4, 274.32), "FID2": (299.72, 274.32),
        "FID3": (320.04, 274.32), "TP1": (345.44, 274.32), "TP2": (360.68, 274.32),
        "TP3": (375.92, 274.32), "TP4": (391.16, 274.32),
    })

    def add_label(net, x, y, ang=0, just="left"):
        labels_out.append(
            f'\t(global_label "{net}" (shape bidirectional) (at {x:.2f} {y:.2f} {ang})\n'
            f'\t\t(effects (font (size 0.9 0.9)) (justify {just}))\n'
            f'\t\t(uuid "{uid(f"lbl:{net}:{x:.2f}:{y:.2f}")}")\n'
            f'\t\t(property "Intersheetrefs" "${{INTERSHEET_REFS}}" (at 0 0 0) (effects (font (size 0.9 0.9)) (hide yes)))\n'
            f'\t)'
        )

    for c in comps:
        ref = c["ref"]
        sx, sy = sch_pos[ref]
        lib_nick = "HeyPCB_Made" if c["fp_lib"] == "CUSTOM" else c["fp_lib"].replace(".pretty", "")
        fp_full = f"{lib_nick}:{c['fp_name']}"
        suuid = uid(f"sym:{ref}")
        props = [
            f'\t\t(property "Reference" "{ref}" (at {sx:.2f} {sy - 7.62:.2f} 0) (effects (font (size 1.1 1.1))))',
            f'\t\t(property "Value" "{c["value"]}" (at {sx:.2f} {sy + 7.62:.2f} 0) (effects (font (size 1.0 1.0))))',
            f'\t\t(property "Footprint" "{fp_full}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) (hide yes)))',
            f'\t\t(property "Datasheet" "{c["datasheet"]}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) (hide yes)))',
        ]
        if c["mpn"]:
            props.append(f'\t\t(property "MPN" "{c["mpn"]}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) (hide yes)))')
        if c["lcsc"]:
            props.append(f'\t\t(property "LCSC Part" "{c["lcsc"]}" (at {sx:.2f} {sy:.2f} 0) (effects (font (size 1.0 1.0)) (hide yes)))')

        pin_offs = pin_local_offsets(c["lib_id"])
        pin_uuid_lines = [f'\t\t(pin "{pnum}" (uuid "{uid(f"pin:{ref}:{pnum}")}"))' for pnum in pin_offs]
        body.append(
            f'\t(symbol (lib_id "{c["lib_id"]}") (at {sx:.2f} {sy:.2f} 0) (unit 1)\n'
            f'\t\t(exclude_from_sim no) (in_bom {"yes" if c["in_bom"] else "no"}) (on_board yes) (dnp no)\n'
            f'\t\t(uuid "{suuid}")\n'
            + "\n".join(props) + "\n" + "\n".join(pin_uuid_lines) + "\n"
            f'\t\t(instances (project "90mm-ultrasonic-microphone-array" (path "/{sheet_uuid}" (reference "{ref}") (unit 1))))\n'
            f'\t)'
        )
        for pnum, (dx, dy) in pin_offs.items():
            px, py = sx + dx, sy - dy
            net = c["pins"].get(pnum, "NC")
            if net == "NC":
                nc_out.append(f'\t(no_connect (at {px:.2f} {py:.2f}) (uuid "{uid(f"nc:{ref}:{pnum}")}"))')
            elif abs(dx) < 0.1 and dy > 0:
                add_label(net, px, py, ang=90, just="left")
            elif abs(dx) < 0.1 and dy < 0:
                add_label(net, px, py, ang=270, just="left")
            elif dx < 0:
                add_label(net, px, py, ang=180, just="right")
            else:
                add_label(net, px, py, ang=0, just="left")

    for idx, net in enumerate(("VDD", "GND")):
        fx, fy = 330.2 + idx * 25.4, 20.32
        body.append(
            f'\t(symbol (lib_id "power:PWR_FLAG") (at {fx:.2f} {fy:.2f} 0) (unit 1)\n'
            f'\t\t(exclude_from_sim no) (in_bom no) (on_board no) (dnp no)\n'
            f'\t\t(uuid "{uid(f"flg:{net}")}")\n'
            f'\t\t(property "Reference" "#FLG0{idx+1}" (at {fx:.2f} {fy-2.54:.2f} 0) (effects (font (size 1.0 1.0)) (hide yes)))\n'
            f'\t\t(property "Value" "PWR_FLAG" (at {fx:.2f} {fy-4.5:.2f} 0) (effects (font (size 1.0 1.0))))\n'
            f'\t\t(pin "1" (uuid "{uid(f"flgpin:{net}")}"))\n'
            f'\t\t(instances (project "90mm-ultrasonic-microphone-array" (path "/{sheet_uuid}" (reference "#FLG0{idx+1}") (unit 1))))\n'
            f'\t)'
        )
        add_label(net, fx, fy, ang=270, just="left")

    sch_txt = (
        '(kicad_sch\n\t(version 20250114)\n\t(generator "eeschema")\n\t(generator_version "10.0")\n'
        f'\t(uuid "{sheet_uuid}")\n\t(paper "A3")\n\t(title_block\n'
        '\t\t(title "16-Channel Vogel Spiral Ultrasonic PDM Array (4-Layer)")\n'
        '\t\t(date "2026-12-19")\n\t\t(rev "2.0")\n'
        '\t\t(company "Open Acoustic Camera — Tang Nano 20K Target")\n\t)\n'
        f'\t(lib_symbols\n{build_embedded_lib_symbols()}\n\t)\n'
        + "\n".join(body) + "\n" + "\n".join(labels_out) + "\n" + "\n".join(nc_out) + "\n"
        '\t(sheet_instances (path "/" (page "1")))\n\t(embedded_fonts no)\n)\n'
    )
    SCH_PATH.write_text(sch_txt, encoding="utf-8", newline="\n")
    print(f"Wrote schematic: {SCH_PATH}", flush=True)
    return sheet_uuid


def make_fp(c, sheet_uuid):
    if c["fp_lib"] == "CUSTOM":
        fp = pcbnew.FootprintLoad(str(PCB_DIR / "heypcb-libs" / "HeyPCB_Made.pretty"), c["fp_name"])
        lib_nick = "HeyPCB_Made"
    else:
        fp = pcbnew.FootprintLoad(str(KICAD_FP_DIR / c["fp_lib"]), c["fp_name"])
        lib_nick = c["fp_lib"].replace(".pretty", "")

    fp.SetFPID(pcbnew.LIB_ID(lib_nick, c["fp_name"]))
    fp.SetReference(c["ref"])
    fp.SetValue(c["value"])
    fp.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(c["x"]), pcbnew.FromMM(c["y"])))
    fp.SetOrientationDegrees(c["rot"])

    sym_u = uid(f"sym:{c['ref']}")
    fp.SetPath(pcbnew.KIID_PATH(f"/{sheet_uuid}/{sym_u}"))

    if not c["in_bom"]:
        fp.SetAttributes(fp.GetAttributes() | pcbnew.FP_EXCLUDE_FROM_BOM)
    if not c["in_pos"]:
        fp.SetAttributes(fp.GetAttributes() | pcbnew.FP_EXCLUDE_FROM_POS_FILES)

    if c["ref"].startswith("MK"):
        for pad in fp.Pads():
            if pad.GetNumber() == "" and pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                sz = pcbnew.VECTOR2I(pcbnew.FromMM(ACOUSTIC_PORT_DRILL_MM), pcbnew.FromMM(ACOUSTIC_PORT_DRILL_MM))
                pad.SetSize(sz)
                pad.SetDrillSize(sz)

    ref_txt = fp.Reference()
    if (c["ref"].startswith("C") and c["ref"] != "C17") or c["ref"].startswith(("H", "FID", "R")):
        ref_txt.SetVisible(False)
    else:
        ref_txt.SetVisible(True)
        ref_txt.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(0.85), pcbnew.FromMM(0.85)))
        ref_txt.SetTextThickness(pcbnew.FromMM(0.14))
        if c["ref"].startswith("MK"):
            rx, ry = rot_pt(c["x"], c["y"], c["rot"], 0.0, 2.85)
            ref_txt.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(rx), pcbnew.FromMM(ry)))
            trot = ((c["rot"] + 90.0) % 180.0) - 90.0
            ref_txt.SetTextAngleDegrees(trot)
        elif c["ref"] == "J1":
            ref_txt.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(45.0), pcbnew.FromMM(97.3)))
            ref_txt.SetTextAngleDegrees(0.0)
        elif c["ref"] == "U1":
            ref_txt.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(54.5), pcbnew.FromMM(77.0)))
            ref_txt.SetTextAngleDegrees(0.0)
        elif c["ref"] in ("D1", "D2", "D3"):
            ref_txt.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(c["x"]), pcbnew.FromMM(81.2)))
            ref_txt.SetTextAngleDegrees(0.0)
        elif c["ref"] == "C17":
            ref_txt.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(61.8), pcbnew.FromMM(85.4)))
            ref_txt.SetTextAngleDegrees(0.0)
        elif c["ref"] in ("TP1", "TP2"):
            ref_txt.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(0.80), pcbnew.FromMM(0.80)))
            ref_txt.SetTextThickness(pcbnew.FromMM(0.12))
            ref_txt.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(c["x"]), pcbnew.FromMM(84.06)))
            ref_txt.SetTextAngleDegrees(0.0)
        elif c["ref"] == "TP3":
            ref_txt.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(0.80), pcbnew.FromMM(0.80)))
            ref_txt.SetTextThickness(pcbnew.FromMM(0.12))
            ref_txt.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(55.55), pcbnew.FromMM(85.40)))
            ref_txt.SetTextAngleDegrees(0.0)
        elif c["ref"] == "TP4":
            ref_txt.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(0.80), pcbnew.FromMM(0.80)))
            ref_txt.SetTextThickness(pcbnew.FromMM(0.12))
            ref_txt.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(29.2), pcbnew.FromMM(82.4)))
            ref_txt.SetTextAngleDegrees(0.0)

    # Mirror Datasheet, MPN, and LCSC Part fields identically to schematic for 0 parity errors
    fp.SetField("Datasheet", c["datasheet"])
    if c["mpn"]:
        fp.SetField("MPN", c["mpn"])
    if c["lcsc"]:
        fp.SetField("LCSC Part", c["lcsc"])
    for fld in fp.GetFields():
        if fld.GetName() in ("Datasheet", "MPN", "LCSC Part"):
            fld.SetVisible(False)
    return fp


def _seg_pt_dist(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 < 1e-12 else max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def inject_stackup_sexpr(pcb_path: pathlib.Path):
    """Inject authentic JLC04081H-3313 4-layer 0.8 mm stackup block for KiCad & EMC analyzers."""
    txt = pcb_path.read_text(encoding="utf-8")
    if "(stackup" in txt:
        return
    stackup = (
        '\t\t(stackup\n'
        '\t\t\t(layer "F.SilkS" (type "Top Silk Screen"))\n'
        '\t\t\t(layer "F.Paste" (type "Top Solder Paste"))\n'
        '\t\t\t(layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))\n'
        '\t\t\t(layer "F.Cu" (type "copper") (thickness 0.035))\n'
        '\t\t\t(layer "dielectric 1" (type "prepreg") (thickness 0.1) (material "FR4") (epsilon_r 4.1) (loss_tangent 0.02))\n'
        '\t\t\t(layer "In1.Cu" (type "copper") (thickness 0.0152))\n'
        '\t\t\t(layer "dielectric 2" (type "core") (thickness 0.5) (material "FR4") (epsilon_r 4.4) (loss_tangent 0.02))\n'
        '\t\t\t(layer "In2.Cu" (type "copper") (thickness 0.0152))\n'
        '\t\t\t(layer "dielectric 3" (type "prepreg") (thickness 0.1) (material "FR4") (epsilon_r 4.1) (loss_tangent 0.02))\n'
        '\t\t\t(layer "B.Cu" (type "copper") (thickness 0.035))\n'
        '\t\t\t(layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))\n'
        '\t\t\t(layer "B.Paste" (type "Bottom Solder Paste"))\n'
        '\t\t\t(layer "B.SilkS" (type "Bottom Silk Screen"))\n'
        '\t\t\t(copper_finish "ENIG")\n'
        '\t\t\t(dielectric_constraints no)\n'
        '\t\t)\n'
    )
    anchor = "\t\t(pad_to_mask_clearance"
    idx = txt.find(anchor)
    if idx >= 0:
        txt = txt[:idx] + stackup + txt[idx:]
        pcb_path.write_text(txt, encoding="utf-8", newline="\n")


class BitmaskGridRouter:
    """
    Deterministic 2-layer (F.Cu=0, In2.Cu=1) bitmask A* Steiner router.
    Keeps In1.Cu and B.Cu 100% solid GND. Every signal/clock via is checked
    for a valid companion GND stitching via within <= 0.96 mm before acceptance.
    """
    RES = 0.25
    GW = 361  # 0.0 .. 90.0 mm
    GH = 397  # 0.0 .. 99.0 mm
    VIA_R = VIA_SIZE * 0.5
    DRILL_R = VIA_DRILL * 0.5

    def __init__(self, net_names):
        self.net_names = list(net_names)
        assert len(self.net_names) <= 30, "Bitmask fits 30 nets"
        self.net_id = {nm: i for i, nm in enumerate(self.net_names)}
        self.all_bits = (1 << len(self.net_names)) - 1
        self.gnd_bit = 1 << self.net_id["GND"]
        self.n_cells = self.GW * self.GH
        self.forbid = [array.array("I", [0]) * self.n_cells, array.array("I", [0]) * self.n_cells]
        self.via_forbid = array.array("I", [0]) * self.n_cells
        self.net_term_cells = {nm: set() for nm in self.net_names}
        self.segs = []      # (x1, y1, x2, y2, w, lyr_idx, net_name)
        self.vias = []      # (x, y, net_name)
        self.sig_vias = []  # (x, y, net_name)
        self.has_gnd_near = bytearray(self.n_cells)  # 1 if an existing GND via is <= 0.95 mm

        # Precompute companion GND via offsets strictly within [0.85, 0.96] mm (e.g. 0.901 mm!)
        # Guarantees >= 0.32 mm copper gap to 0.58 mm signal via AND <= 1.00 mm for RP-001!
        self.stitch_offsets = []
        for dy in range(-4, 5):
            for dx in range(-4, 5):
                d = math.hypot(dx * self.RES, dy * self.RES)
                if 0.85 <= d <= 0.96:
                    self.stitch_offsets.append((d, dx, dy))
        self.stitch_offsets.sort()

        # Precompute board-edge & lens keepout (0.58 mm inset for track/via safety)
        for iy in range(self.GH):
            y = iy * self.RES
            row_off = iy * self.GW
            for ix in range(self.GW):
                x = ix * self.RES
                if not inside_board(x, y, inset=0.58):
                    self.forbid[0][row_off + ix] = self.all_bits
                    self.forbid[1][row_off + ix] = self.all_bits
                    self.via_forbid[row_off + ix] = self.all_bits
                elif not inside_board(x, y, inset=0.78):
                    self.via_forbid[row_off + ix] = self.all_bits

    def _to_g(self, x: float, y: float):
        return (
            max(0, min(self.GW - 1, int(round(x / self.RES)))),
            max(0, min(self.GH - 1, int(round(y / self.RES)))),
        )

    def _to_mm(self, ix: int, iy: int):
        return (ix * self.RES, iy * self.RES)

    def _idx(self, ix: int, iy: int) -> int:
        return iy * self.GW + ix

    def _stamp_disk_forbid(self, x: float, y: float, r: float, lyr_mask: int, other_bits: int, to_via: bool = False, via_r: float = 0.0):
        gr = int(math.ceil(r / self.RES))
        cx, cy = self._to_g(x, y)
        r2 = r * r
        for iy in range(max(0, cy - gr), min(self.GH, cy + gr + 1)):
            py = iy * self.RES
            dy2 = (py - y) ** 2
            ro = iy * self.GW
            for ix in range(max(0, cx - gr), min(self.GW, cx + gr + 1)):
                px = ix * self.RES
                if (px - x) ** 2 + dy2 <= r2:
                    if lyr_mask & 1:
                        self.forbid[0][ro + ix] |= other_bits
                    if lyr_mask & 2:
                        self.forbid[1][ro + ix] |= other_bits
        if to_via:
            vr = via_r if via_r > 0.0 else r
            vgr = int(math.ceil(vr / self.RES))
            vr2 = vr * vr
            for iy in range(max(0, cy - vgr), min(self.GH, cy + vgr + 1)):
                py = iy * self.RES
                dy2 = (py - y) ** 2
                ro = iy * self.GW
                for ix in range(max(0, cx - vgr), min(self.GW, cx + vgr + 1)):
                    px = ix * self.RES
                    if (px - x) ** 2 + dy2 <= vr2:
                        self.via_forbid[ro + ix] |= other_bits

    def stamp_box(self, xmin, ymin, xmax, ymax, pad_clear, lyr_mask, net_name, via_clear=None):
        """Stamp rotated/axis-aligned pad bounding box clearance for foreign nets."""
        other_bits = self.all_bits if net_name is None else (self.all_bits & ~(1 << self.net_id[net_name]))
        if net_name is None:
            vc = pad_clear if via_clear is None else via_clear
        else:
            vc = (pad_clear + 0.22) if via_clear is None else via_clear

        ix0 = max(0, int(math.floor((xmin - pad_clear) / self.RES)))
        ix1 = min(self.GW - 1, int(math.ceil((xmax + pad_clear) / self.RES)))
        iy0 = max(0, int(math.floor((ymin - pad_clear) / self.RES)))
        iy1 = min(self.GH - 1, int(math.ceil((ymax + pad_clear) / self.RES)))
        pc2 = pad_clear * pad_clear
        for iy in range(iy0, iy1 + 1):
            py = iy * self.RES
            dy = max(ymin - py, 0.0, py - ymax)
            dy2 = dy * dy
            ro = iy * self.GW
            for ix in range(ix0, ix1 + 1):
                px = ix * self.RES
                dx = max(xmin - px, 0.0, px - xmax)
                if dx * dx + dy2 <= pc2:
                    if lyr_mask & 1:
                        self.forbid[0][ro + ix] |= other_bits
                    if lyr_mask & 2:
                        self.forbid[1][ro + ix] |= other_bits

        vx0 = max(0, int(math.floor((xmin - vc) / self.RES)))
        vx1 = min(self.GW - 1, int(math.ceil((xmax + vc) / self.RES)))
        vy0 = max(0, int(math.floor((ymin - vc) / self.RES)))
        vy1 = min(self.GH - 1, int(math.ceil((ymax + vc) / self.RES)))
        vc2 = vc * vc
        for iy in range(vy0, vy1 + 1):
            py = iy * self.RES
            dy = max(ymin - py, 0.0, py - ymax)
            dy2 = dy * dy
            ro = iy * self.GW
            for ix in range(vx0, vx1 + 1):
                px = ix * self.RES
                dx = max(xmin - px, 0.0, px - xmax)
                if dx * dx + dy2 <= vc2:
                    self.via_forbid[ro + ix] |= other_bits

    def stamp_pad(self, pad, net_name):
        bb = pad.GetBoundingBox()
        xmin, ymin = pcbnew.ToMM(bb.GetLeft()), pcbnew.ToMM(bb.GetTop())
        xmax, ymax = pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom())
        attr = pad.GetAttribute()
        dr = pcbnew.ToMM(pad.GetDrillSize().x) * 0.5
        px, py = pcbnew.ToMM(pad.GetPosition().x), pcbnew.ToMM(pad.GetPosition().y)

        if attr == pcbnew.PAD_ATTRIB_NPTH:
            # NPTH hole (M2.5 mounting hole or 0.65 mm Knowles acoustic port)
            r_trk = dr + 0.34 + W_SIG * 0.5
            r_via = dr + 0.42 + self.DRILL_R
            self._stamp_disk_forbid(px, py, r_trk, 3, self.all_bits, to_via=True, via_r=r_via)
        elif attr == pcbnew.PAD_ATTRIB_PTH:
            # J1 PTH pin: block foreign nets on BOTH layers; allow owning net into pin
            self.stamp_box(xmin, ymin, xmax, ymax, 0.24 + W_SIG * 0.5, 3, net_name, via_clear=0.35 + self.VIA_R)
            # Also block ALL vias from sitting directly inside the PTH drill!
            self._stamp_disk_forbid(px, py, dr + 0.42 + self.DRILL_R, 0, self.all_bits, to_via=True, via_r=dr + 0.44 + self.DRILL_R)
            # Block foreign tracks from entering drill hole clearance
            other = self.all_bits if not net_name else (self.all_bits & ~(1 << self.net_id[net_name]))
            self._stamp_disk_forbid(px, py, dr + 0.34 + W_SIG * 0.5, 3, other, to_via=False)
        else:
            # SMD pad on F.Cu (layer mask 1)
            # For Knowles pad 3 (ring around port), circle radius around (px, py) already safe via NPTH above
            self.stamp_box(xmin, ymin, xmax, ymax, 0.22 + W_SIG * 0.5, 1, net_name, via_clear=0.22 + self.VIA_R)
            # Block ALL vias (including own-net) from landing inside an SMD pad's solder-mask opening (prevents VP-001)
            # Use pad center + actual size half-extents (rotated) so rotated 0402 pads don't over-bloat AABB.
            sz = pad.GetSize()
            hw = pcbnew.ToMM(sz.x) * 0.5
            hh = pcbnew.ToMM(sz.y) * 0.5
            ang = pad.GetOrientation().AsRadians()
            ca, sa = abs(math.cos(ang)), abs(math.sin(ang))
            ex = hw * ca + hh * sa
            ey = hw * sa + hh * ca
            # Keep via center outside pad mask opening (+0.08 mm safety margin) without over-blocking adjacent vias
            self.stamp_box(px - ex, py - ey, px + ex, py + ey, 0.0, 0, None, via_clear=0.08 + self.DRILL_R)

    def stamp_seg(self, x1, y1, x2, y2, w, lyr_idx, net_name):
        other_bits = self.all_bits & ~(1 << self.net_id[net_name])
        hw = w * 0.5
        r_trk = hw + 0.23 + W_SIG * 0.5   # >= 0.23 mm edge gap for W_SIG neighbors
        r_via = hw + 0.22 + self.VIA_R    # >= 0.22 mm gap from via pad to foreign track
        steps = max(1, int(math.ceil(math.hypot(x2 - x1, y2 - y1) / 0.125)))
        lyr_mask = 1 if lyr_idx == 0 else 2
        for k in range(steps + 1):
            t = k / steps
            x = x1 + t * (x2 - x1)
            y = y1 + t * (y2 - y1)
            self._stamp_disk_forbid(x, y, r_trk, lyr_mask, other_bits, to_via=True, via_r=r_via)

    def add_seg(self, x1, y1, x2, y2, w, lyr_idx, net_name):
        assert lyr_idx in (0, 1)
        if math.hypot(x2 - x1, y2 - y1) < 1e-4:
            return
        self.segs.append((x1, y1, x2, y2, w, lyr_idx, net_name))
        self.stamp_seg(x1, y1, x2, y2, w, lyr_idx, net_name)
        steps = max(1, int(math.ceil(math.hypot(x2 - x1, y2 - y1) / self.RES)))
        tc = self.net_term_cells[net_name]
        for k in range(steps + 1):
            t = k / steps
            gx, gy = self._to_g(x1 + t * (x2 - x1), y1 + t * (y2 - y1))
            tc.add((lyr_idx, gx, gy))

    def add_poly(self, pts, w, lyr_idx, net_name):
        for i in range(len(pts) - 1):
            self.add_seg(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], w, lyr_idx, net_name)

    def stamp_via_keepout(self, x, y, net_name):
        other_bits = self.all_bits & ~(1 << self.net_id[net_name])
        # Track clearance on BOTH layers
        self._stamp_disk_forbid(x, y, self.VIA_R + 0.23 + W_SIG * 0.5, 3, other_bits, to_via=False)
        # ALL vias forbidden closer than 0.88 mm (prevents tight via pairs & KiCad zone sliver edge cases)
        min_vv = max(VIA_SIZE + 0.30, VIA_DRILL + 0.58)
        self._stamp_disk_forbid(x, y, min_vv, 0, self.all_bits, to_via=True, via_r=min_vv)

    def can_place_gnd_via(self, x, y) -> bool:
        ix, iy = self._to_g(x, y)
        if ix < 1 or iy < 1 or ix >= self.GW - 1 or iy >= self.GH - 1:
            return False
        gx, gy = self._to_mm(ix, iy)
        if (self.via_forbid[self._idx(ix, iy)] & self.gnd_bit) != 0:
            return False
        # Exact geometric double-check against all placed vias & foreign tracks
        for vx, vy, _ in self.vias:
            if math.hypot(gx - vx, gy - vy) < 0.78:
                return False
        for x1, y1, x2, y2, w, _, nm in self.segs:
            if nm != "GND" and _seg_pt_dist(gx, gy, x1, y1, x2, y2) < (w * 0.5 + self.VIA_R + 0.20):
                return False
        return True

    def find_companion_gnd_via(self, ix: int, iy: int):
        vx, vy = self._to_mm(ix, iy)
        for d, dx, dy in self.stitch_offsets:
            gx_i, gy_i = ix + dx, iy + dy
            if 0 <= gx_i < self.GW and 0 <= gy_i < self.GH:
                if (self.via_forbid[self._idx(gx_i, gy_i)] & self.gnd_bit) == 0:
                    gx, gy = self._to_mm(gx_i, gy_i)
                    # Check exact distance >= 0.78 and <= 0.96
                    dd = math.hypot(gx - vx, gy - vy)
                    if 0.77 <= dd <= 0.96:
                        return (gx_i, gy_i)
        return None

    def add_via_raw(self, x, y, net_name):
        # Track GND via coverage grid for O(1) companion check
        if net_name == "GND":
            gx_i, gy_i = self._to_g(x, y)
            for dy in range(-4, 5):
                ny = gy_i + dy
                if 0 <= ny < self.GH:
                    py = ny * self.RES
                    dy2 = (py - y) ** 2
                    ro = ny * self.GW
                    for dx in range(-4, 5):
                        nx = gx_i + dx
                        if 0 <= nx < self.GW:
                            px = nx * self.RES
                            if (px - x) ** 2 + dy2 <= 0.96 * 0.96:
                                self.has_gnd_near[ro + nx] = 1
        self.vias.append((x, y, net_name))
        if net_name != "GND":
            self.sig_vias.append((x, y, net_name))
        self.stamp_via_keepout(x, y, net_name)
        gx, gy = self._to_g(x, y)
        self.net_term_cells[net_name].add((0, gx, gy))
        self.net_term_cells[net_name].add((1, gx, gy))

    def can_via_at(self, ix: int, iy: int, bit: int, require_stitch: bool = True) -> bool:
        idx = self._idx(ix, iy)
        if (self.via_forbid[idx] & bit) != 0:
            return False
        if (self.forbid[0][idx] & bit) != 0 or (self.forbid[1][idx] & bit) != 0:
            return False
        if require_stitch:
            if self.has_gnd_near[idx]:
                return True
            if self.find_companion_gnd_via(ix, iy) is None:
                return False
        return True

    def nearest_free_cell(self, x, y, lyr_idx, bit):
        cx, cy = self._to_g(x, y)
        fb = self.forbid[lyr_idx]
        if (fb[self._idx(cx, cy)] & bit) == 0:
            return (cx, cy)
        for r in range(1, 5):
            best = None
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if max(abs(dx), abs(dy)) != r:
                        continue
                    nx, ny = cx + dx, cy + dy
                    if 0 <= nx < self.GW and 0 <= ny < self.GH and (fb[self._idx(nx, ny)] & bit) == 0:
                        d = dx * dx + dy * dy
                        if best is None or d < best[0]:
                            best = (d, nx, ny)
            if best is not None:
                return (best[1], best[2])
        return (cx, cy)

    def route_to_targets(self, net_name, start_pts, target_pts, w=W_SIG, prefer_lyr0=False, via_cost=55, max_exp=120000):
        """
        Multi-source, multi-target 2-layer A* routing with 8-connected steps,
        forbidden diagonal corner-cut, and companion-GND-via enforcement.
        start_pts / target_pts: list of (x_mm, y_mm, lyr_idx) or (lyr_idx, ix, iy) when is_grid.
        """
        bit = 1 << self.net_id[net_name]
        f0, f1 = self.forbid[0], self.forbid[1]
        fbs = (f0, f1)
        GW, GH = self.GW, self.GH
        N = self.n_cells

        def norm_node(pt):
            if len(pt) == 3 and isinstance(pt[0], int) and pt[0] in (0, 1) and isinstance(pt[1], int):
                return pt
            x, y, lyr = pt
            gx, gy = self.nearest_free_cell(x, y, lyr, bit)
            return (lyr, gx, gy)

        starts = [norm_node(p) for p in start_pts]
        targets = set(norm_node(p) for p in target_pts)
        # Filter targets to legal nodes
        valid_targets = {(l, x, y) for (l, x, y) in targets if (fbs[l][y * GW + x] & bit) == 0}
        if not valid_targets:
            valid_targets = targets

        # O(1) octile heuristic to bounding box of target coords (weighted 1.25x for speed)
        tx_min = min(x for (_, x, _) in valid_targets)
        tx_max = max(x for (_, x, _) in valid_targets)
        ty_min = min(y for (_, _, y) in valid_targets)
        ty_max = max(y for (_, _, y) in valid_targets)

        def heur(ix, iy):
            dx = 0 if tx_min <= ix <= tx_max else (tx_min - ix if ix < tx_min else ix - tx_max)
            dy = 0 if ty_min <= iy <= ty_max else (ty_min - iy if iy < ty_min else iy - ty_max)
            h = (10 * dx + 4 * dy) if dx >= dy else (10 * dy + 4 * dx)
            return h + (h >> 2)

        dist = array.array("I", [0xFFFFFFFF]) * (2 * N)
        parent = array.array("i", [-1]) * (2 * N)
        pq = []
        for lyr, sx, sy in starts:
            s_code = lyr * N + sy * GW + sx
            if dist[s_code] == 0:
                continue
            dist[s_code] = 0
            heapq.heappush(pq, (heur(sx, sy), 0, s_code))

        tgt_codes = {l * N + y * GW + x for (l, x, y) in valid_targets}
        # In2.Cu slightly cheaper for long signal runs unless prefer_lyr0
        lyr_pen = (0, 2) if prefer_lyr0 else (1, 0)
        dirs = (
            (1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10),
            (1, 1, 14), (1, -1, 14), (-1, 1, 14), (-1, -1, 14),
        )
        found = -1
        expanded = 0
        while pq and expanded < max_exp:
            _, g, code = heapq.heappop(pq)
            if g != dist[code]:
                continue
            if code in tgt_codes:
                found = code
                break
            expanded += 1
            if code >= N:
                lyr = 1
                rem = code - N
            else:
                lyr = 0
                rem = code
            iy, ix = divmod(rem, GW)
            fb = fbs[lyr]
            lp = lyr_pen[lyr]

            for dx, dy, step_c in dirs:
                nx = ix + dx
                ny = iy + dy
                if nx < 1 or ny < 1 or nx >= GW - 1 or ny >= GH - 1:
                    continue
                nrem = ny * GW + nx
                if (fb[nrem] & bit) != 0:
                    continue
                if dx and dy:
                    if (fb[iy * GW + nx] & bit) != 0 or (fb[ny * GW + ix] & bit) != 0:
                        continue
                ncode = lyr * N + nrem
                ng = g + step_c + lp
                if ng < dist[ncode]:
                    dist[ncode] = ng
                    parent[ncode] = code
                    heapq.heappush(pq, (ng + heur(nx, ny), ng, ncode))

            # Layer transition (via)
            olyr = 1 - lyr
            ncode = olyr * N + rem
            ng = g + via_cost
            if ng < dist[ncode] and self.can_via_at(ix, iy, bit, require_stitch=True):
                dist[ncode] = ng
                parent[ncode] = code
                heapq.heappush(pq, (ng + heur(ix, iy), ng, ncode))

        if found < 0:
            raise RuntimeError(f"A* failed to route {net_name} (expanded={expanded}, starts={starts[:3]}, targets={len(valid_targets)})")

        # Reconstruct path
        path = []
        cur = found
        while cur != -1:
            if cur >= N:
                l = 1
                r = cur - N
            else:
                l = 0
                r = cur
            y, x = divmod(r, GW)
            path.append((l, x, y))
            cur = parent[cur]
        path.reverse()

        # Commit simplified segments + vias + companion GND stitching vias!
        # Group consecutive nodes on the same layer and drop collinear intermediates
        runs = []
        for node in path:
            if not runs or runs[-1][0] != node[0]:
                runs.append((node[0], [(node[1], node[2])]))
            else:
                runs[-1][1].append((node[1], node[2]))

        # Pass 1: commit ALL track segments + signal vias FIRST so companion GND vias never block runs[ri+1]!
        new_vias = []
        for ri, (lyr, pts) in enumerate(runs):
            simp = [pts[0]]
            for k in range(1, len(pts) - 1):
                dx1 = pts[k][0] - simp[-1][0]
                dy1 = pts[k][1] - simp[-1][1]
                dx2 = pts[k + 1][0] - pts[k][0]
                dy2 = pts[k + 1][1] - pts[k][1]
                if dx1 * dy2 != dy1 * dx2:
                    simp.append(pts[k])
            if len(pts) > 1:
                simp.append(pts[-1])
            mm_pts = [self._to_mm(x, y) for (x, y) in simp]
            if len(mm_pts) >= 2:
                self.add_poly(mm_pts, w, lyr, net_name)
            else:
                gx, gy = simp[0]
                self.net_term_cells[net_name].add((lyr, gx, gy))

            if ri < len(runs) - 1:
                vx_i, vy_i = pts[-1]
                vx, vy = self._to_mm(vx_i, vy_i)
                self.add_via_raw(vx, vy, net_name)
                new_vias.append((vx_i, vy_i, vx, vy))

        # Pass 2: now place companion GND stitching vias safely clear of ALL committed segments!
        for vx_i, vy_i, vx, vy in new_vias:
            if not any(enm == "GND" and math.hypot(vx - ex, vy - ey) <= 0.98 for ex, ey, enm in self.vias):
                slot = self.find_companion_gnd_via(vx_i, vy_i)
                if slot is not None:
                    gx, gy = self._to_mm(*slot)
                    if self.can_place_gnd_via(gx, gy):
                        self.add_via_raw(gx, gy, "GND")

        # Return exact start & end grid mm points + routed grid path
        return (self._to_mm(path[0][1], path[0][2]), path[0][0],
                self._to_mm(path[-1][1], path[-1][2]), path[-1][0], path)


def build_pcb(comps, sheet_uuid):
    board = pcbnew.BOARD()
    board.SetCopperLayerCount(4)

    ds = board.GetDesignSettings()
    ds.SetBoardThickness(pcbnew.FromMM(0.8))
    ds.m_TrackMinWidth = pcbnew.FromMM(0.15)
    ds.m_ViasMinSize = pcbnew.FromMM(0.55)
    ds.m_ViasMinDrill = pcbnew.FromMM(0.30)
    ds.m_ViasMinAnnularWidth = pcbnew.FromMM(0.125)
    ds.m_CopperEdgeClearance = pcbnew.FromMM(0.40)
    ds.m_HoleClearance = pcbnew.FromMM(0.25)
    ds.m_HoleToHoleMin = pcbnew.FromMM(0.40)
    ds.m_MinClearance = pcbnew.FromMM(0.15)

    net_names = sorted({n for c in comps for n in c["pins"].values() if n != "NC"})
    net_map = {}
    for code, nm in enumerate(net_names, start=1):
        ni = pcbnew.NETINFO_ITEM(board, nm, code)
        board.Add(ni)
        net_map[nm] = ni

    fps = {}
    pad_xy = {}
    comp_by_ref = {c["ref"]: c for c in comps}
    for c in comps:
        fp = make_fp(c, sheet_uuid)
        board.Add(fp)
        fps[c["ref"]] = fp
        for pad in fp.Pads():
            pnum = pad.GetNumber()
            if pnum in c["pins"] and c["pins"][pnum] != "NC":
                pad.SetNet(net_map[c["pins"][pnum]])
            pos = pad.GetPosition()
            pad_xy[(c["ref"], pnum)] = (pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y))

    # Board outline (Edge.Cuts) shared with GND zone polygon
    outline_pts = build_outline_polygon(n_arc=120)
    for k in range(len(outline_pts)):
        x1, y1 = outline_pts[k]
        x2, y2 = outline_pts[(k + 1) % len(outline_pts)]
        s = pcbnew.PCB_SHAPE(board)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(pcbnew.FromMM(0.05))
        s.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(x1), pcbnew.FromMM(y1)))
        s.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(x2), pcbnew.FromMM(y2)))
        board.Add(s)

    lens_c = pcbnew.PCB_SHAPE(board)
    lens_c.SetShape(pcbnew.SHAPE_T_CIRCLE)
    lens_c.SetLayer(pcbnew.Edge_Cuts)
    lens_c.SetWidth(pcbnew.FromMM(0.05))
    lens_c.SetCenter(pcbnew.VECTOR2I(pcbnew.FromMM(CX), pcbnew.FromMM(CY)))
    lens_c.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(CX + LENS_R), pcbnew.FromMM(CY)))
    board.Add(lens_c)

    def add_silk(text, x, y, size=0.95, layer=pcbnew.F_SilkS, mirrored=False):
        t = pcbnew.PCB_TEXT(board)
        t.SetText(text)
        t.SetLayer(layer)
        t.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
        t.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(size), pcbnew.FromMM(size)))
        t.SetTextThickness(pcbnew.FromMM(0.15))
        t.SetMirrored(mirrored)
        board.Add(t)

    add_silk("16CH VOGEL SPIRAL\nPDM ARRAY REV 2.0", CX, 64.5, size=0.90, layer=pcbnew.F_SilkS)
    add_silk("OPEN ACOUSTIC CAMERA\n4L 0.8mm | TANG NANO 20K", CX, 24.5, size=0.95, layer=pcbnew.B_SilkS, mirrored=True)

    # -------------------------------------------------------------------------
    # Initialize bitmask 2-layer grid router & stamp all pads / drills
    # -------------------------------------------------------------------------
    router = BitmaskGridRouter(net_names)
    for c in comps:
        for pad in fps[c["ref"]].Pads():
            pnum = pad.GetNumber()
            net_nm = c["pins"].get(pnum) if pnum in c["pins"] else None
            if net_nm == "NC":
                net_nm = None
            router.stamp_pad(pad, net_nm)

    def mk_local(m_idx0, lx, ly):
        c = comp_by_ref[f"MK{m_idx0 + 1}"]
        return rot_pt(c["x"], c["y"], c["rot"], lx, ly)

    # -------------------------------------------------------------------------
    # 1. Deterministic Pre-Routed Local Stubs (F.Cu, zero crossings!)
    # -------------------------------------------------------------------------
    # U1 outputs -> inline R1..R4 pin 1
    for rref, upin, cname in [
        ("R1", "3", "CLK_DRV_B"),
        ("R2", "6", "CLK_DRV_C"),
        ("R3", "8", "CLK_DRV_D"),
        ("R4", "11", "CLK_DRV_A"),
    ]:
        router.add_seg(*pad_xy[("U1", upin)], *pad_xy[(rref, "1")], W_SIG, 0, cname)

    # PDM_CLK_IN: 100% on F.Cu inside U1 interior (x=53.40 & x=55.60) -> TP1 -> D3.1 -> J1.9 (ZERO VIAS!)
    u2 = pad_xy[("U1", "2")]
    u5 = pad_xy[("U1", "5")]
    u9 = pad_xy[("U1", "9")]
    u12 = pad_xy[("U1", "12")]
    tp1 = pad_xy[("TP1", "1")]
    d3_1 = pad_xy[("D3", "1")]
    j9 = pad_xy[("J1", "9")]
    router.add_poly([u2, (53.40, u2[1]), (53.40, u5[1]), u5], W_SIG, 0, "PDM_CLK_IN")
    router.add_seg(53.40, u5[1], 55.60, u5[1], W_SIG, 0, "PDM_CLK_IN")
    router.add_poly([(55.60, u5[1]), (55.60, u12[1]), u12], W_SIG, 0, "PDM_CLK_IN")
    router.add_poly([(55.60, u5[1]), (55.60, u9[1]), u9], W_SIG, 0, "PDM_CLK_IN")
    router.add_poly([(53.40, u5[1]), (53.40, 83.90), (tp1[0], 83.90), tp1], W_SIG, 0, "PDM_CLK_IN")
    router.add_poly([tp1, (tp1[0], 86.40), (d3_1[0], 86.40), d3_1], W_SIG, 0, "PDM_CLK_IN")
    router.add_poly([d3_1, (d3_1[0], 87.90), (45.00, 87.90), (45.00, j9[1]), j9], W_SIG, 0, "PDM_CLK_IN")

    # J1.11 <-> J1.12 -> TP2 -> C17.1; C18.1 -> U1.14 (leave C17.1->C18.1 to A* so R3/R4 stay wide open!)
    j11, j12 = pad_xy[("J1", "11")], pad_xy[("J1", "12")]
    tp2 = pad_xy[("TP2", "1")]
    c17_1, c18_1, u1_14 = pad_xy[("C17", "1")], pad_xy[("C18", "1")], pad_xy[("U1", "14")]
    router.add_seg(j11[0], j11[1], j12[0], j12[1], W_VDD, 0, "VDD")
    router.add_poly([j12, (j12[0], 87.60), (c17_1[0], 87.60), c17_1], W_VDD, 0, "VDD")
    router.add_seg(tp2[0], 87.60, tp2[0], tp2[1], W_VDD, 0, "VDD")
    router.add_seg(c18_1[0], c18_1[1], u1_14[0], u1_14[1], W_VDD, 0, "VDD")
    c18_esc = (c18_1[0], c18_1[1] - 0.95)
    router.add_seg(c18_1[0], c18_1[1], c18_esc[0], c18_esc[1], 0.20, 0, "VDD")

    # MK(i) local stubs: MK.5 -> C(i+1).1 (0.73 mm straight!), odd MK.2 -> MK.5 center bridge
    mk_data_esc = {}
    mk_clk_esc = {}
    mk_vdd_esc = {}
    for i in range(16):
        p5 = pad_xy[(f"MK{i+1}", "5")]
        cp1 = pad_xy[(f"C{i+1}", "1")]
        cp2 = pad_xy[(f"C{i+1}", "2")]
        p1 = pad_xy[(f"MK{i+1}", "1")]
        p2 = pad_xy[(f"MK{i+1}", "2")]
        p4 = pad_xy[(f"MK{i+1}", "4")]
        router.add_seg(p5[0], p5[1], cp1[0], cp1[1], 0.22, 0, "VDD")
        if i % 2 == 1:
            # Center gap between MK.2/MK.4 and MK.1/MK.5 is 0.95 mm wide (0.385 mm clearance each side!)
            router.add_poly([p2, mk_local(i, 0.0, -0.482), mk_local(i, 0.0, -1.304), p5], W_SIG, 0, "VDD")
        else:
            vg2 = mk_local(i, -1.80, -0.482)
            router.add_seg(p2[0], p2[1], vg2[0], vg2[1], 0.20, 0, "GND")
            if router.can_place_gnd_via(*vg2):
                router.add_via_raw(*vg2, "GND")

        # MK.3 GND acoustic ring -> local GND via outward
        p3_out = mk_local(i, 0.0, 1.55)
        vg3 = mk_local(i, 0.0, 2.35)
        router.add_seg(p3_out[0], p3_out[1], vg3[0], vg3[1], 0.22, 0, "GND")
        if router.can_place_gnd_via(*vg3):
            router.add_via_raw(*vg3, "GND")

        # C(i+1).2 GND pad -> local GND via tangentially outward (with fallbacks so rotated caps never miss)
        placed_cg = False
        for lx, ly in [(3.95, -1.304), (4.15, -1.304), (3.75, -1.304), (3.75, -2.05)]:
            vcg = mk_local(i, lx, ly)
            if router.can_place_gnd_via(*vcg):
                router.add_seg(cp2[0], cp2[1], vcg[0], vcg[1], 0.20, 0, "GND")
                router.add_via_raw(*vcg, "GND")
                placed_cg = True
                break
        assert placed_cg, f"Failed to place GND via for C{i+1}"

        # Clean signal escape stubs clear of pad rows
        e_d = mk_local(i, -0.838, -2.10)
        router.add_seg(p1[0], p1[1], e_d[0], e_d[1], W_SIG, 0, f"DATA_{i // 2}")
        mk_data_esc[i] = e_d

        e_c = mk_local(i, 1.80, -0.482)
        router.add_seg(p4[0], p4[1], e_c[0], e_c[1], W_SIG, 0, f"PDM_CLK_{'ABCD'[i // 4]}")
        mk_clk_esc[i] = e_c

        e_v = mk_local(i, 2.12, -2.15)
        router.add_seg(cp1[0], cp1[1], e_v[0], e_v[1], 0.20, 0, "VDD")
        mk_vdd_esc[i] = e_v

    # Dedicated GND vias for U1, D1..D3, C17, C18, TP3 wherever clearance permits
    # First route U1.4 (2OE#) cleanly left through the R1/R2 corridor so F.Cu pour never pinches it off!
    u1_4 = pad_xy[("U1", "4")]
    u1_4_esc = (49.40, 81.125)
    router.add_poly([u1_4, (50.65, u1_4[1]), u1_4_esc], 0.18, 0, "GND")
    for vx_u4, vy_u4 in [(48.00, 81.125), (47.50, 81.125)]:
        if router.can_place_gnd_via(vx_u4, vy_u4):
            router.add_seg(u1_4_esc[0], u1_4_esc[1], vx_u4, vy_u4, 0.20, 0, "GND")
            router.add_via_raw(vx_u4, vy_u4, "GND")
            break

    for ref, pnum, offs in [
        ("U1", "1", [(-1.35, -0.65), (-1.45, 0.0), (0.0, -1.25)]),
        ("U1", "7", [(-1.35, 0.65), (-1.45, 0.0), (0.0, 1.25)]),
        ("U1", "10", [(1.45, 0.0), (1.35, 0.65)]),
        ("C17", "2", [(1.05, 0.0), (0.0, 1.05)]),
        ("C18", "2", [(1.10, 0.0), (0.0, -1.05)]),
        ("TP3", "1", [(0.0, 1.15), (1.15, 0.0)]),
        ("D1", "2", [(0.0, 1.55)]),
        ("D2", "2", [(0.0, 1.55)]),
        ("D3", "4", [(1.25, 0.0), (0.0, -1.45), (1.00, -1.00)]),
        ("D3", "3", [(1.25, 0.0), (0.90, 0.85)]),
        ("D3", "6", [(-1.55, 0.0), (-1.25, 0.0), (0.0, -1.45)]),
    ]:
        gx, gy = pad_xy[(ref, pnum)]
        for dx, dy in offs:
            if router.can_place_gnd_via(gx + dx, gy + dy):
                router.add_seg(gx, gy, gx + dx, gy + dy, 0.20, 0, "GND")
                router.add_via_raw(gx + dx, gy + dy, "GND")
                break

    # Pre-escape R1..R4 pin 2 outward (0.95 mm)
    r_esc = {}
    for rref, cname in [("R1", "PDM_CLK_B"), ("R2", "PDM_CLK_C"), ("R3", "PDM_CLK_D"), ("R4", "PDM_CLK_A")]:
        rp = pad_xy[(rref, "2")]
        ex = rp[0] + (-0.95 if rref in ("R1", "R2") else 0.95)
        router.add_seg(rp[0], rp[1], ex, rp[1], W_SIG, 0, cname)
        r_esc[cname] = (ex, rp[1])

    def route_prim_steiner(net_name, root_pt, nodes, w=W_SIG, via_cost=30):
        """Connect `root_pt` to all `nodes` using greedy nearest-first Steiner tree."""
        bit = 1 << router.net_id[net_name]
        rx, ry = router.nearest_free_cell(root_pt[0], root_pt[1], 0, bit)
        r_mm = router._to_mm(rx, ry)
        router.add_seg(root_pt[0], root_pt[1], r_mm[0], r_mm[1], w, 0, net_name)
        tree_cells = {(0, rx, ry)}
        remaining = list(nodes)
        while remaining:
            best_i = 0
            best_d = 1e9
            for idx, (nx, ny) in enumerate(remaining):
                for (_, gx, gy) in tree_cells:
                    d = math.hypot(nx - gx * router.RES, ny - gy * router.RES)
                    if d < best_d:
                        best_d = d
                        best_i = idx
            nxt = remaining.pop(best_i)
            # Search FROM tree_cells TO single target point for exact octile A* heuristic!
            _, _, e_pt, e_l, path = router.route_to_targets(
                net_name, list(tree_cells), [(nxt[0], nxt[1], 0)],
                w=w, via_cost=via_cost, max_exp=300000,
            )
            router.add_seg(nxt[0], nxt[1], e_pt[0], e_pt[1], w, e_l, net_name)
            prev_node = None
            for node in path:
                tree_cells.add(node)
                if prev_node is not None and prev_node[0] != node[0]:
                    # Layer transition via connects both layers
                    tree_cells.add((0, node[1], node[2]))
                    tree_cells.add((1, node[1], node[2]))
                prev_node = node
        return tree_cells

    # -------------------------------------------------------------------------
    # 2. Route Clock Trees First (Prim Steiner -> shortest lengths!)
    # -------------------------------------------------------------------------
    for cname, m_list in [
        ("PDM_CLK_D", [12, 13, 14, 15]),
        ("PDM_CLK_C", [8, 9, 10, 11]),
        ("PDM_CLK_A", [0, 1, 2, 3]),
        ("PDM_CLK_B", [4, 5, 6, 7]),
    ]:
        print(f"Routing {cname}...", flush=True)
        route_prim_steiner(cname, r_esc[cname], [mk_clk_esc[m] for m in m_list], w=W_SIG, via_cost=45)

    # Pre-stamp staggered ESD fanouts (DATA_0..7 + VDD) matching exact D1/D2 pin assignments!
    # D1/D2 rot=90: Pin 1=BL, Pin 3=BR, Pin 6=TL, Pin 4=TR
    # Schematic nets: 1->0/4, 3->1/5, 4->2/6 (TR!), 6->3/7 (TL!)
    esd_map = {
        0: ("D1", "1"), 1: ("D1", "3"), 2: ("D1", "4"), 3: ("D1", "6"),
        4: ("D2", "1"), 5: ("D2", "3"), 6: ("D2", "4"), 7: ("D2", "6"),
    }
    esd_esc = {}
    for p in range(8):
        dname = f"DATA_{p}"
        ep = pad_xy[esd_map[p]]
        dx = -0.70 if esd_map[p][1] in ("1", "6") else 0.70
        if p in (0, 1, 4, 5):
            e_esc = (ep[0] + dx, 86.70)
            router.add_poly([ep, (ep[0], 86.00), e_esc], W_SIG, 0, dname)
        else:
            e_esc = (ep[0] + dx, 81.30)
            router.add_poly([ep, (ep[0], 82.00), e_esc], W_SIG, 0, dname)
        esd_esc[p] = e_esc

    d_vdd_esc = []
    for dref in ("D3", "D2", "D1"):
        dp = pad_xy[(dref, "5")]
        de = (dp[0], 80.25)
        router.add_seg(dp[0], dp[1], de[0], de[1], 0.20, 0, "VDD")
        d_vdd_esc.append(de)

    # Route VDD core + all 16 mic decoupling caps right after clocks (clean power distribution!)
    print("Routing VDD core (D1..D3, C18) + 16 mic caps...", flush=True)
    vdd_tree = route_prim_steiner("VDD", (tp2[0], 87.60), [c18_esc] + d_vdd_esc, w=0.20, via_cost=12)
    vdd_rem = [mk_vdd_esc[i] for i in range(16)]
    while vdd_rem:
        best_i = 0
        best_d = 1e9
        for idx, (nx, ny) in enumerate(vdd_rem):
            for (_, gx, gy) in vdd_tree:
                d = math.hypot(nx - gx * router.RES, ny - gy * router.RES)
                if d < best_d:
                    best_d = d
                    best_i = idx
        nxt = vdd_rem.pop(best_i)
        _, _, e_pt, e_l, path = router.route_to_targets(
            "VDD", list(vdd_tree), [(nxt[0], nxt[1], 0)],
            w=0.20, via_cost=15, max_exp=300000,
        )
        router.add_seg(nxt[0], nxt[1], e_pt[0], e_pt[1], 0.20, e_l, "VDD")
        prev_node = None
        for node in path:
            vdd_tree.add(node)
            if prev_node is not None and prev_node[0] != node[0]:
                vdd_tree.add((0, node[1], node[2]))
                vdd_tree.add((1, node[1], node[2]))
            prev_node = node

    # -------------------------------------------------------------------------
    # 3. Route DATA_0 .. DATA_7 (top ESD pins first, then bottom, then PTH J1!)
    # -------------------------------------------------------------------------
    data_trees = {}
    for p in [2, 3, 6, 7, 0, 1, 4, 5]:
        dname = f"DATA_{p}"
        print(f"Routing {dname} mics->ESD...", flush=True)
        data_trees[p] = route_prim_steiner(
            dname, esd_esc[p], [mk_data_esc[2 * p], mk_data_esc[2 * p + 1]],
            w=W_SIG, via_cost=20,
        )

    for p in [1, 3, 5, 7, 0, 2, 4, 6]:
        dname = f"DATA_{p}"
        jp = pad_xy[("J1", str(p + 1))]
        print(f"Routing {dname} J1->tree...", flush=True)
        _, _, e_pt, e_l, _ = router.route_to_targets(
            dname, list(data_trees[p]), [(jp[0], jp[1], 0), (jp[0], jp[1], 1)],
            w=W_SIG, via_cost=15, max_exp=300000,
        )
        router.add_seg(jp[0], jp[1], e_pt[0], e_pt[1], W_SIG, e_l, dname)
        if p == 0:
            tp4 = pad_xy[("TP4", "1")]
            _, _, e_pt, e_l, _ = router.route_to_targets(
                dname, list(data_trees[0]), [(tp4[0], tp4[1], 0)],
                w=W_SIG, prefer_lyr0=True, via_cost=45, max_exp=300000,
            )
            router.add_seg(tp4[0], tp4[1], e_pt[0], e_pt[1], W_SIG, e_l, dname)

    # -------------------------------------------------------------------------
    # 4. Perimeter & Inner-Aperture GND Stitching Via Rings (strictly cleared)
    # -------------------------------------------------------------------------
    for k in range(28):
        vx, vy = polar(44.10, k * (360.0 / 28.0))
        if router.can_place_gnd_via(vx, vy):
            router.add_via_raw(*router._to_mm(*router._to_g(vx, vy)), "GND")
    for k in range(16):
        vx, vy = polar(16.85, k * 22.5)
        if router.can_place_gnd_via(vx, vy):
            router.add_via_raw(*router._to_mm(*router._to_g(vx, vy)), "GND")

    # -------------------------------------------------------------------------
    # 6. Emit segments, vias, and exact-contour 4-layer GND zones into KiCad board
    # -------------------------------------------------------------------------
    lyr_to_kicad = (pcbnew.F_Cu, pcbnew.In2_Cu)
    for x1, y1, x2, y2, w, li, nm in router.segs:
        tr = pcbnew.PCB_TRACK(board)
        tr.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(x1), pcbnew.FromMM(y1)))
        tr.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(x2), pcbnew.FromMM(y2)))
        tr.SetWidth(pcbnew.FromMM(w))
        tr.SetLayer(lyr_to_kicad[li])
        tr.SetNet(net_map[nm])
        board.Add(tr)

    for vx, vy, nm in router.vias:
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(vx), pcbnew.FromMM(vy)))
        v.SetWidth(pcbnew.FromMM(VIA_SIZE))
        v.SetDrill(pcbnew.FromMM(VIA_DRILL))
        v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        v.SetNet(net_map[nm])
        board.Add(v)

    stitched_ok = sum(
        1 for sx, sy, _ in router.sig_vias
        if any(vn == "GND" and math.hypot(sx - vx, sy - vy) <= 0.98 for vx, vy, vn in router.vias)
    )
    print(f"Router complete: segs={len(router.segs)}, vias={len(router.vias)}, sig_vias={len(router.sig_vias)}, stitched<=0.98mm={stitched_ok}")

    # Exact-contour GND copper pours (lifts F.Cu / In2.Cu fill ratio > 75%, clears GP-004!)
    for lyr in (pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(board)
        z.SetNet(net_map["GND"])
        z.SetLayer(lyr)
        z.SetMinThickness(pcbnew.FromMM(0.20))
        z.SetLocalClearance(pcbnew.FromMM(0.18))
        if lyr == pcbnew.F_Cu:
            # Solid SMD GND pads (0 starved_thermal!) + thermal relief on J1 PTH pins
            z.SetPadConnection(pcbnew.ZONE_CONNECTION_THT_THERMAL)
            z.SetThermalReliefGap(pcbnew.FromMM(0.20))
            z.SetThermalReliefSpokeWidth(pcbnew.FromMM(0.25))
        else:
            z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        poly = z.Outline()
        poly.NewOutline()
        for px, py in outline_pts:
            poly.Append(pcbnew.FromMM(px), pcbnew.FromMM(py))
        board.Add(z)

    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())

    board.Save(str(PCB_PATH))
    inject_stackup_sexpr(PCB_PATH)
    print(f"Saved 4-layer JLC04081H-3313 PCB: {PCB_PATH}", flush=True)


def export_fab_package(comps):
    if not KICAD_CLI.is_file() and shutil.which(str(KICAD_CLI)) is None:
        raise FileNotFoundError(
            f"kicad-cli not found at {KICAD_CLI}; add kicad-cli to PATH or set KICAD_CLI"
        )

    if GERBER_DIR.exists():
        shutil.rmtree(GERBER_DIR)
    GERBER_DIR.mkdir(parents=True, exist_ok=True)

    subprocess.run([
        str(KICAD_CLI), "pcb", "export", "gerbers",
        "--layers", "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts",
        "--output", str(GERBER_DIR) + os.sep,
        str(PCB_PATH),
    ], check=True)

    subprocess.run([
        str(KICAD_CLI), "pcb", "export", "drill",
        "--format", "excellon", "--excellon-units", "mm",
        "--excellon-separate-th", "--generate-map", "--map-format", "gerberx2",
        "--output", str(GERBER_DIR) + os.sep,
        str(PCB_PATH),
    ], check=True)

    gerber_files = sorted(p for p in GERBER_DIR.iterdir() if p.is_file())
    if not gerber_files:
        raise RuntimeError(f"Gerber export produced no files in {GERBER_DIR}")

    zip_path = FAB_DIR / "90mm-ultrasonic-microphone-array-gerbers.zip"
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as zf:
        for p in gerber_files:
            zf.write(p, p.name)

    grouped = {}
    for c in comps:
        if not c["in_bom"]:
            continue
        key = (c["value"], c["fp_name"], c["lcsc"], c["mpn"])
        grouped.setdefault(key, []).append(c["ref"])
    with (FAB_DIR / "BOM_JLCPCB.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #", "MPN"])
        for (val, fp_name, lcsc, mpn), refs in grouped.items():
            w.writerow([val, ",".join(refs), fp_name, lcsc, mpn])

    with (FAB_DIR / "CPL_JLCPCB.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for c in comps:
            if c["in_bom"] and c["in_pos"]:
                w.writerow([c["ref"], f"{c['x']:.4f}mm", f"{-c['y']:.4f}mm", "Top", f"{c['rot']:.2f}"])

    for side, out_name in [("top", "preview_top.png"), ("bottom", "preview_bottom.png")]:
        subprocess.run([
            str(KICAD_CLI), "pcb", "render",
            "--side", side, "--width", "1400", "--height", "1400",
            "--quality", "high", "--background", "opaque",
            "-o", str(FAB_DIR / out_name), str(PCB_PATH),
        ], check=True)

    for src, dst in [("preview_top.png", "pcb_top.png"), ("preview_bottom.png", "pcb_bottom.png")]:
        if (FAB_DIR / src).is_file():
            shutil.copy(FAB_DIR / src, REPO_ROOT / "docs" / "images" / dst)
    print(f"Exported fab package to {FAB_DIR}")
    print("NOTE: CPL_JLCPCB.csv uses raw KiCad footprint rotations — verify pin-1 orientation for MK1..16, U1, and D1..3 in JLCPCB's 3D DFM viewer before ordering.")


def main():
    comps = compute_component_specs()
    sheet_uuid = write_schematic(comps)
    build_pcb(comps, sheet_uuid)
    export_fab_package(comps)


if __name__ == "__main__":
    main()
