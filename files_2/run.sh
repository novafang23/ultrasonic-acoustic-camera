#!/bin/sh
# Bit-exact check of pdm_chain_frontend.v against the Python model (16 channels, 5 ms).
# Needs: python3 + numpy/scipy, iverilog.   Run from this folder; pdm_chain_sim.py must be in ../
set -e
python3 gen_vectors.py
iverilog -g2012 -o sim tb.v pdm_chain_frontend.v
vvp sim | grep -E "CIC|PCM|RESULT|mismatch"
