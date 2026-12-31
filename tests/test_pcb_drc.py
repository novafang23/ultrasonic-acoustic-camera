"""Tests for Rev 2.0 4-layer JLCPCB PCB geometry, BOM, fab package, KiCad ERC/DRC, and EMC."""

import csv
import json
import math
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
import zipfile

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "dsp"))
import beamformer_model  # noqa: E402

PCB_DIR = REPO_ROOT / "pcb"
PCB_PATH = PCB_DIR / "90mm-ultrasonic-microphone-array.kicad_pcb"
SCH_PATH = PCB_DIR / "90mm-ultrasonic-microphone-array.kicad_sch"
LENS_MOD_PATH = PCB_DIR / "heypcb-libs" / "HeyPCB_Made.pretty" / "Lens_Aperture_32mm_NPTH.kicad_mod"
FAB_DIR = PCB_DIR / "fab"

KICAD_DEFAULT_WIN = pathlib.Path(r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe")


def _find_skill_script(skill_name: str, script_name: str):
    env_dir = os.environ.get(f"{skill_name.upper()}_SKILL_DIR")
    candidates = []
    if env_dir:
        candidates.append(pathlib.Path(env_dir) / "scripts" / script_name)
    home = pathlib.Path.home()
    candidates.extend([
        home / ".gemini" / "config" / "skills" / skill_name / "scripts" / script_name,
        home / ".agents" / "skills" / skill_name / "scripts" / script_name,
    ])
    for cand in candidates:
        if cand.is_file():
            return cand
    return None


ANALYZE_PCB_SCRIPT = _find_skill_script("kicad", "analyze_pcb.py")
ANALYZE_SCH_SCRIPT = _find_skill_script("kicad", "analyze_schematic.py")
ANALYZE_EMC_SCRIPT = _find_skill_script("emc", "analyze_emc.py")

# Known KiCad sandbox library-table warnings (never real electrical/copper issues)
SANDBOX_LIB_WARNINGS = {"lib_symbol_issues", "footprint_link_issues", "lib_footprint_issues"}


def _find_kicad_cli():
    exe = shutil.which("kicad-cli")
    if exe:
        return exe
    if KICAD_DEFAULT_WIN.is_file():
        return str(KICAD_DEFAULT_WIN)
    return None


def _extract_blocks(text: str, prefix: str):
    blocks = []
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
                        blocks.append(text[start : i + 1])
                        pos = i + 1
                        break
            i += 1
    return blocks


def _rot_pt(fx: float, fy: float, rot_deg: float, lx: float, ly: float):
    a = math.radians(rot_deg)
    return (
        fx + lx * math.cos(a) + ly * math.sin(a),
        fy - lx * math.sin(a) + ly * math.cos(a),
    )


def _fp_info(blk: str):
    m_ref = re.search(r'\(property "Reference" "([^"]+)"', blk)
    m_val = re.search(r'\(property "Value" "([^"]+)"', blk)
    m_at = re.search(r"\n\t\t\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)", blk)
    if not m_ref or not m_at:
        return None
    return {
        "ref": m_ref.group(1),
        "value": m_val.group(1) if m_val else "",
        "x": float(m_at.group(1)),
        "y": float(m_at.group(2)),
        "rot": float(m_at.group(3)) if m_at.group(3) else 0.0,
        "blk": blk,
    }


class TestPcbGeometryAndDrc(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pcb_text = PCB_PATH.read_text(encoding="utf-8")
        cls.footprints = _extract_blocks(cls.pcb_text, "footprint")
        cls.fp_map = {}
        for blk in cls.footprints:
            info = _fp_info(blk)
            if info:
                cls.fp_map[info["ref"]] = info
        cls.edge_circles = []
        for c in _extract_blocks(cls.pcb_text, "gr_circle"):
            if '(layer "Edge.Cuts")' not in c:
                continue
            mc = re.search(r"\(center\s+([-\d.]+)\s+([-\d.]+)\)", c)
            me = re.search(r"\(end\s+([-\d.]+)\s+([-\d.]+)\)", c)
            if mc and me:
                cx, cy = float(mc.group(1)), float(mc.group(2))
                ex, ey = float(me.group(1)), float(me.group(2))
                cls.edge_circles.append((cx, cy, math.hypot(ex - cx, ey - cy)))
        if len(cls.edge_circles) == 1:
            cls.cx, cls.cy, cls.lens_r = cls.edge_circles[0]
        else:
            cls.cx, cls.cy, cls.lens_r = 45.0, 45.0, 16.0

    def test_four_layer_stackup_and_thickness(self):
        self.assertIn('"In1.Cu" signal)', self.pcb_text)
        self.assertIn('"In2.Cu" signal)', self.pcb_text)
        self.assertIn('"B.Cu" signal)', self.pcb_text)
        self.assertIn("(thickness 0.8", self.pcb_text)
        self.assertIn("(stackup", self.pcb_text)
        self.assertIn('(copper_finish "ENIG")', self.pcb_text)
        self.assertRegex(self.pcb_text, r'\(layer\s+"In1\.Cu"\s+\(type\s+"copper"\)')
        self.assertRegex(self.pcb_text, r'\(layer\s+"In2\.Cu"\s+\(type\s+"copper"\)')

    def test_board_bounds_and_lens_cutout(self):
        # Verify board outline segments fit within 100 x 100 mm JLCPCB promo tier
        xs, ys = [], []
        for blk in _extract_blocks(self.pcb_text, "gr_line"):
            if '(layer "Edge.Cuts")' not in blk:
                continue
            ms = re.search(r"\(start\s+([-\d.]+)\s+([-\d.]+)\)", blk)
            me = re.search(r"\(end\s+([-\d.]+)\s+([-\d.]+)\)", blk)
            if ms and me:
                xs.extend([float(ms.group(1)), float(me.group(1))])
                ys.extend([float(ms.group(2)), float(me.group(2))])
        self.assertGreater(len(xs), 10, "Expected arc + tab outline segments on Edge.Cuts")
        self.assertLessEqual(max(xs) - min(xs), 100.0)
        self.assertLessEqual(max(ys) - min(ys), 100.0)

        self.assertEqual(len(self.edge_circles), 1, "Expected exactly 1 Ø32 mm lens cutout circle on Edge.Cuts")
        cx, cy, radius = self.edge_circles[0]
        self.assertAlmostEqual(radius, 16.0, places=3)
        self.assertLess(abs(cx - 0.5 * (min(xs) + max(xs))), 0.05)
        self.assertLess(abs(cy - (min(ys) + 45.0)), 0.05)

    def test_no_invalid_32mm_drill_pad(self):
        self.assertIsNone(re.search(r"\(drill\s+32(?:\.0+)?\)", self.pcb_text))
        lens_mod = LENS_MOD_PATH.read_text(encoding="utf-8")
        self.assertIsNone(re.search(r"\(drill\s+32(?:\.0+)?\)", lens_mod))
        self.assertIn("fp_circle", lens_mod)

    def test_vogel_spiral_matches_beamformer_geometry(self):
        expected_xyz = beamformer_model.get_vogel_spiral_positions(16) * 1000.0
        mics = {}
        for ref, info in self.fp_map.items():
            if ref.startswith("MK"):
                npth_m = re.search(
                    r'\(pad "" np_thru_hole circle\s+\(at\s+([-\d.]+)\s+([-\d.]+)', info["blk"]
                )
                self.assertIsNotNone(npth_m, f"Missing NPTH acoustic port on {ref}")
                lx, ly = float(npth_m.group(1)), float(npth_m.group(2))
                mics[int(ref[2:])] = _rot_pt(info["x"], info["y"], info["rot"], lx, ly)

        self.assertEqual(set(mics.keys()), set(range(1, 17)))
        for idx in range(16):
            wx, wy = mics[idx + 1]
            dx = wx - self.cx
            dy_up = -(wy - self.cy)
            self.assertAlmostEqual(dx, float(expected_xyz[idx, 0]), delta=0.01, msg=f"MK{idx+1} X mismatch")
            self.assertAlmostEqual(dy_up, float(expected_xyz[idx, 1]), delta=0.01, msg=f"MK{idx+1} Y mismatch")

    def test_rotated_footprints_have_matching_pad_rotations(self):
        for ref, info in self.fp_map.items():
            frot = info["rot"] % 360.0
            if frot > 180.0:
                frot -= 360.0
            for pm in re.finditer(r"\(pad\s+[^\n]+\n\s+\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)", info["blk"]):
                prot = (float(pm.group(3)) if pm.group(3) else 0.0) % 360.0
                if prot > 180.0:
                    prot -= 360.0
                diff = abs(((prot - frot + 180.0) % 360.0) - 180.0)
                self.assertLess(diff, 0.05, msg=f"Pad rotation mismatch inside {ref}: pad={prot}, fp={frot}")

    def test_key_parts_decoupling_and_j1_clearance(self):
        self.assertIn("U1", self.fp_map)
        self.assertEqual(self.fp_map["U1"]["value"], "SN74LVC125APWR")
        for dref in ("D1", "D2", "D3"):
            self.assertIn(dref, self.fp_map)
            self.assertEqual(self.fp_map[dref]["value"], "SRV05-4")
        fids = [r for r in self.fp_map if r.startswith("FID")]
        tps = [r for r in self.fp_map if r.startswith("TP")]
        self.assertGreaterEqual(len(fids), 3)
        self.assertGreaterEqual(len(tps), 4)

        # Every C1..C16 decoupling capacitor center must sit <= 3.0 mm from its paired MK1..MK16
        for i in range(1, 17):
            mk = self.fp_map[f"MK{i}"]
            cap = self.fp_map[f"C{i}"]
            dist = math.hypot(cap["x"] - mk["x"], cap["y"] - mk["y"])
            self.assertLessEqual(dist, 3.0, f"C{i} too far from MK{i}: {dist:.3f} mm")

        # J1 header pins must sit >= 20 mm clear of the Ø32 mm lens hole edge (R=16 mm)
        j1 = self.fp_map["J1"]
        pin_dists = []
        for pm in re.finditer(r'\(pad "\d+" thru_hole[^\n]+\n\s+\(at\s+([-\d.]+)\s+([-\d.]+)', j1["blk"]):
            px, py = _rot_pt(j1["x"], j1["y"], j1["rot"], float(pm.group(1)), float(pm.group(2)))
            pin_dists.append(math.hypot(px - self.cx, py - self.cy) - self.lens_r)
        self.assertGreater(len(pin_dists), 0)
        self.assertGreaterEqual(min(pin_dists), 20.0, f"J1 pin too close to lens hole: {min(pin_dists):.2f} mm")

    def test_fab_package_and_bom_complete(self):
        for name in (
            "90mm-ultrasonic-microphone-array-gerbers.zip",
            "BOM_JLCPCB.csv",
            "CPL_JLCPCB.csv",
            "preview_top.png",
            "preview_bottom.png",
        ):
            p = FAB_DIR / name
            self.assertTrue(p.is_file(), msg=f"Missing fabrication artifact: {p}")
            self.assertGreater(p.stat().st_size, 100, msg=f"Empty fabrication artifact: {p}")

        # Verify 4-layer Gerbers + drills inside ZIP
        with zipfile.ZipFile(FAB_DIR / "90mm-ultrasonic-microphone-array-gerbers.zip") as zf:
            names = zf.namelist()
        for token in ("F_Cu", "In1_Cu", "In2_Cu", "B_Cu", "Edge_Cuts", "PTH.drl", "NPTH.drl"):
            self.assertTrue(any(token in n for n in names), f"Missing {token} in Gerbers ZIP: {names}")

        # 100% populated LCSC Part # and MPN in BOM
        with (FAB_DIR / "BOM_JLCPCB.csv").open(encoding="utf-8") as fh:
            rows = list(csv.DictReader(fh))
        self.assertGreaterEqual(len(rows), 6)
        for row in rows:
            self.assertTrue(row["LCSC Part #"].strip().startswith("C"), f"Missing LCSC part: {row}")
            self.assertTrue(len(row["MPN"].strip()) > 0, f"Missing MPN: {row}")

        # Verify CPL_JLCPCB.csv matches .kicad_pcb footprint coordinates (no stale fab drift)
        with (FAB_DIR / "CPL_JLCPCB.csv").open(encoding="utf-8") as fh:
            cpl_rows = list(csv.DictReader(fh))
        self.assertEqual(len(cpl_rows), 42, f"Expected 42 SMT components in CPL, got {len(cpl_rows)}")
        for row in cpl_rows:
            ref = row["Designator"].strip()
            self.assertIn(ref, self.fp_map, f"CPL ref {ref} missing from PCB")
            fp = self.fp_map[ref]
            cx = float(row["Mid X"].replace("mm", "").strip())
            cy = float(row["Mid Y"].replace("mm", "").strip())
            self.assertAlmostEqual(cx, fp["x"], delta=0.02, msg=f"CPL X drift on {ref}")
            self.assertAlmostEqual(cy, -fp["y"], delta=0.02, msg=f"CPL Y drift on {ref}")

    def test_kicad_erc_drc_and_emc_clean(self):
        kicad_cli = _find_kicad_cli()
        if kicad_cli is None:
            self.skipTest("kicad-cli not found")

        with tempfile.TemporaryDirectory() as tmpdir:
            erc_json = os.path.join(tmpdir, "erc.json")
            drc_json = os.path.join(tmpdir, "drc.json")

            erc_res = subprocess.run(
                [kicad_cli, "sch", "erc", "--severity-all", "--format", "json", "-o", erc_json, str(SCH_PATH)],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(erc_res.returncode, 0, msg=f"KiCad ERC failed:\n{erc_res.stdout}\n{erc_res.stderr}")
            erc_data = json.loads(pathlib.Path(erc_json).read_text(encoding="utf-8"))
            erc_errors = [
                v for s in erc_data.get("sheets", []) for v in s.get("violations", [])
                if v.get("severity") == "error" and v.get("type") not in SANDBOX_LIB_WARNINGS
            ]
            self.assertEqual(erc_errors, [], msg=f"ERC errors: {erc_errors}")

            drc_res = subprocess.run(
                [
                    kicad_cli, "pcb", "drc", "--schematic-parity", "--severity-all",
                    "--format", "json", "-o", drc_json, str(PCB_PATH),
                ],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(drc_res.returncode, 0, msg=f"KiCad DRC failed:\n{drc_res.stdout}\n{drc_res.stderr}")
            drc_data = json.loads(pathlib.Path(drc_json).read_text(encoding="utf-8"))
            real_violations = [
                v for v in drc_data.get("violations", [])
                if v.get("type") not in SANDBOX_LIB_WARNINGS and v.get("type") != "lib_footprint_mismatch"
            ]
            self.assertEqual(real_violations, [], msg=f"DRC violations: {real_violations}")
            self.assertEqual(drc_data.get("unconnected_items", []), [])
            self.assertEqual(drc_data.get("schematic_parity", []), [])

            if ANALYZE_PCB_SCRIPT and ANALYZE_SCH_SCRIPT and ANALYZE_EMC_SCRIPT:
                sch_json = os.path.join(tmpdir, "schematic.json")
                pcb_json = os.path.join(tmpdir, "pcb.json")
                emc_json = os.path.join(tmpdir, "emc.json")
                for cmd in (
                    [sys.executable, str(ANALYZE_SCH_SCRIPT), str(SCH_PATH), "-o", sch_json],
                    [sys.executable, str(ANALYZE_PCB_SCRIPT), str(PCB_PATH), "--full", "--proximity", "-o", pcb_json],
                    [sys.executable, str(ANALYZE_EMC_SCRIPT), "--pcb", pcb_json, "--schematic", sch_json, "--standard", "fcc-class-b", "-o", emc_json],
                ):
                    r = subprocess.run(cmd, capture_output=True, text=True, check=False)
                    self.assertEqual(r.returncode, 0, f"Analyzer failed: {cmd}\n{r.stderr}")
                pcb_data = json.loads(pathlib.Path(pcb_json).read_text(encoding="utf-8"))
                vip = [f for f in pcb_data.get("findings", []) if f.get("rule_id") == "VP-001"]
                self.assertEqual(vip, [], f"Via-in-pad warnings: {vip}")
                rt_err = [f for f in pcb_data.get("findings", []) if f.get("rule_id") == "RT-001"]
                self.assertEqual(rt_err, [], f"Routing connectivity errors: {rt_err}")
                emc_data = json.loads(pathlib.Path(emc_json).read_text(encoding="utf-8"))
                summary = emc_data.get("summary", {})
                self.assertEqual(summary.get("by_severity", {}).get("error", 0), 0, f"EMC errors: {emc_data.get('findings')}")
                self.assertGreaterEqual(summary.get("emc_risk_score", 0.0), 85.0)

    def test_rebuild_pcb_script_hygiene(self):
        src = (PCB_DIR / "rebuild_pcb.py").read_text(encoding="utf-8")
        self.assertNotIn("check=False", src, "kicad-cli invocations in rebuild_pcb.py must use check=True")
        for dead_sym in ("route_pair_and_stitch", "route_p2p", "_seg_bbox_dist", "self.net_cells"):
            self.assertNotIn(dead_sym, src, f"Dead helper {dead_sym} should be removed from rebuild_pcb.py")
        self.assertIn('shutil.which("kicad-cli")', src)


if __name__ == "__main__":
    unittest.main()
