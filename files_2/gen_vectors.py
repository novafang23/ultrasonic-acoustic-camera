import os, sys, numpy as np
base_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(base_dir, "..", "files"))
sys.path.insert(0, os.path.join(base_dir, ".."))
import pdm_chain_sim as S

NB = 24000                       # 5 ms
qb = S.quantize_sos(S.design(("butter", 2)))
bits, cic, pcm = [], [], []
for m in range(16):
    b, _ = S.sigma_delta_2nd(S.make_input(NB, S.TONES, seed=100 + m))
    c = S.cic_decimate(b, 4)
    y, sats = S.biquad_fixed(c, qb)
    assert sats == 0
    bits.append(b); cic.append(c); pcm.append(y)
bits = np.array(bits); cic = np.array(cic); pcm = np.array(pcm)

with open("pdm16.hex", "w") as f:                      # bit m of each word = channel m
    for n in range(NB):
        w = sum((1 if bits[m, n] > 0 else 0) << m for m in range(16))
        f.write(f"{w:04x}\n")
with open("exp_cic0.hex", "w") as f:
    f.writelines(f"{int(v) & 0x3FFF:04x}\n" for v in cic[0])
with open("exp_pcm.hex", "w") as f:                    # index = k*16 + ch
    for k in range(pcm.shape[1]):
        for m in range(16):
            f.write(f"{int(pcm[m, k]) & 0x3FFFF:05x}\n")
print("PCM samples/channel:", pcm.shape[1], " max |pcm| =", np.abs(pcm).max())
