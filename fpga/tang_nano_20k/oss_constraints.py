"""nextpnr-himbaechel pre-pack clock constraints mirroring acoustic_camera.sdc.

nextpnr-himbaechel (Gowin) does not natively parse .sdc files; this script registers
the primary 27 MHz crystal and rPLL 96 MHz system clock nets when present.
"""
for net_name, freq_mhz in (("clk_27m", 27.0), ("clk_96m", 96.0)):
    if net_name in ctx.nets:
        ctx.addClock(net_name, freq_mhz)
