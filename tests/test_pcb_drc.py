"""Tests for PCB mechanical/electrical geometry, manufacturing outputs, and KiCad ERC/DRC."""

import math
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "files"))
import beamformer_model  # noqa: E402

PCB_DIR = REPO_ROOT / "pcb"
PCB_PATH = PCB_DIR / "90mm-ultrasonic-microphone-array.kicad_pcb"
SCH_PATH = PCB_DIR / "90mm-ultrasonic-microphone-array.kicad_sch"
LENS_MOD_PATH = PCB_DIR / "heypcb-libs" / "HeyPCB_Made.pretty" / "Lens_Aperture_32mm_NPTH.kicad_mod"
FAB_DIR = PCB_DIR / "fab"

KICAD_DEFAULT_WIN = pathlib.Path(r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe")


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


class TestPcbGeometryAndDrc(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pcb_text = PCB_PATH.read_text(encoding="utf-8")
        cls.footprints = _extract_blocks(cls.pcb_text, "footprint")

    def test_board_outline_and_lens_cutout(self):
        circles = _extract_blocks(self.pcb_text, "gr_circle")
        edge_radii = []
        for c in circles:
            if '(layer "Edge.Cuts")' not in c:
                continue
            mc = re.search(r"\(center\s+([-\d.]+)\s+([-\d.]+)\)", c)
            me = re.search(r"\(end\s+([-\d.]+)\s+([-\d.]+)\)", c)
            self.assertIsNotNone(mc)
            self.assertIsNotNone(me)
            cx, cy = float(mc.group(1)), float(mc.group(2))
            ex, ey = float(me.group(1)), float(me.group(2))
            self.assertAlmostEqual(cx, 45.0, places=3)
            self.assertAlmostEqual(cy, 45.0, places=3)
            edge_radii.append(math.hypot(ex - cx, ey - cy))

        edge_radii.sort()
        self.assertEqual(len(edge_radii), 2, "Expected 1 outer outline circle + 1 inner lens cutout circle on Edge.Cuts")
        self.assertAlmostEqual(edge_radii[0], 16.0, places=3)
        self.assertAlmostEqual(edge_radii[1], 45.0, places=3)

    def test_no_invalid_32mm_drill_pad(self):
        self.assertIsNone(re.search(r"\(drill\s+32(?:\.0+)?\)", self.pcb_text))
        lens_mod = LENS_MOD_PATH.read_text(encoding="utf-8")
        self.assertIsNone(re.search(r"\(drill\s+32(?:\.0+)?\)", lens_mod))
        self.assertIn("fp_circle", lens_mod)

    def test_microphone_ring_matches_beamformer_geometry(self):
        expected_xyz = beamformer_model.get_mic_positions(num_mics=16, radius=beamformer_model.RADIUS) * 1000.0
        mics = {}
        for blk in self.footprints:
            m_ref = re.search(r'\(property "Reference" "([^"]+)"', blk)
            if m_ref and m_ref.group(1).startswith("MK"):
                m_at = re.search(r"\n\t\t\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)", blk)
                self.assertIsNotNone(m_at)
                fx, fy = float(m_at.group(1)), float(m_at.group(2))
                frot = float(m_at.group(3)) if m_at.group(3) else 0.0
                npth_m = re.search(r'\(pad "" np_thru_hole circle\s+\(at\s+([-\d.]+)\s+([-\d.]+)', blk)
                self.assertIsNotNone(npth_m)
                lx, ly = float(npth_m.group(1)), float(npth_m.group(2))
                mics[int(m_ref.group(1)[2:])] = _rot_pt(fx, fy, frot, lx, ly)

        self.assertEqual(set(mics.keys()), set(range(1, 17)))
        for idx in range(16):
            wx, wy = mics[idx + 1]
            dx = wx - 45.0
            dy_up = -(wy - 45.0)
            radius = math.hypot(dx, dy_up)
            angle = math.degrees(math.atan2(dy_up, dx)) % 360.0
            exp_angle = 22.5 * idx
            ang_diff = abs(((angle - exp_angle + 180.0) % 360.0) - 180.0)

            self.assertAlmostEqual(radius, 35.0, delta=0.01, msg=f"MK{idx+1} radius mismatch")
            self.assertLess(ang_diff, 0.05, msg=f"MK{idx+1} angle {angle} != {exp_angle}")
            self.assertAlmostEqual(dx, float(expected_xyz[idx, 0]), delta=0.01)
            self.assertAlmostEqual(dy_up, float(expected_xyz[idx, 1]), delta=0.01)

    def test_rotated_footprints_have_matching_pad_rotations(self):
        for blk in self.footprints:
            m_ref = re.search(r'\(property "Reference" "([^"]+)"', blk)
            ref = m_ref.group(1) if m_ref else "?"
            m_at = re.search(r"\n\t\t\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)", blk)
            self.assertIsNotNone(m_at, msg=f"Missing footprint (at ...) for {ref}")
            frot = (float(m_at.group(3)) if m_at.group(3) else 0.0) % 360.0
            if frot > 180.0:
                frot -= 360.0
            for pm in re.finditer(r"\(pad\s+[^\n]+\n\s+\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)", blk):
                prot = (float(pm.group(3)) if pm.group(3) else 0.0) % 360.0
                if prot > 180.0:
                    prot -= 360.0
                diff = abs(((prot - frot + 180.0) % 360.0) - 180.0)
                self.assertLess(diff, 0.05, msg=f"Pad rotation mismatch inside {ref}: pad={prot}, fp={frot}")

    def test_fab_package_present(self):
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

    def test_kicad_erc_and_drc_clean(self):
        kicad_cli = _find_kicad_cli()
        if kicad_cli is None:
            self.skipTest("kicad-cli not found")

        with tempfile.TemporaryDirectory() as tmpdir:
            erc_json = os.path.join(tmpdir, "erc.json")
            drc_json = os.path.join(tmpdir, "drc.json")

            erc_res = subprocess.run(
                [kicad_cli, "sch", "erc", "--severity-all", "--exit-code-violations", "--format", "json", "-o", erc_json, str(SCH_PATH)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(erc_res.returncode, 0, msg=f"KiCad ERC failed:\n{erc_res.stdout}\n{erc_res.stderr}")
            erc_data = json.loads(pathlib.Path(erc_json).read_text(encoding="utf-8"))
            erc_violations = [v for s in erc_data.get("sheets", []) for v in s.get("violations", [])]
            self.assertEqual(erc_violations, [])

            drc_res = subprocess.run(
                [
                    kicad_cli,
                    "pcb",
                    "drc",
                    "--schematic-parity",
                    "--severity-all",
                    "--exit-code-violations",
                    "--format",
                    "json",
                    "-o",
                    drc_json,
                    str(PCB_PATH),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(drc_res.returncode, 0, msg=f"KiCad DRC failed:\n{drc_res.stdout}\n{drc_res.stderr}")
            drc_data = json.loads(pathlib.Path(drc_json).read_text(encoding="utf-8"))
            self.assertEqual(drc_data.get("violations", []), [])
            self.assertEqual(drc_data.get("unconnected_items", []), [])
            self.assertEqual(drc_data.get("schematic_parity", []), [])


if __name__ == "__main__":
    unittest.main()
