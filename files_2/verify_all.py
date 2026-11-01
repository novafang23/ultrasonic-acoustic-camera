import os, subprocess, sys

def test_full_pipeline():
    base = os.path.dirname(os.path.abspath(__file__))
    res = subprocess.run([sys.executable, "gen_vectors.py"], capture_output=True, text=True, cwd=base)
    assert res.returncode == 0, f"gen_vectors failed: {res.stderr}\n{res.stdout}"
    sim = subprocess.run(["iverilog", "-g2012", "-o", "sim.vvp", "tb.v", "pdm_chain_frontend.v", "biquad_state_ram.v", "cic_compensator.v"], capture_output=True, text=True, cwd=base)
    assert sim.returncode == 0, f"iverilog failed: {sim.stderr}\n{sim.stdout}"
    vvp = subprocess.run(["vvp", "sim.vvp"], capture_output=True, text=True, cwd=base)
    if os.path.exists(os.path.join(base, "sim.vvp")):
        try:
            os.remove(os.path.join(base, "sim.vvp"))
        except OSError:
            pass
    assert "RESULT: PASS (bit-exact)" in vvp.stdout, f"vvp failed: {vvp.stdout}"

if __name__ == "__main__":
    test_full_pipeline()
    print("ALL TESTS PASSED")
