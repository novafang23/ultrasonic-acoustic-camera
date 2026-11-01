#!/bin/sh
# Bit-exact check of pdm_chain_frontend.v against the Python model (16 channels, 5 ms).
set -e
python3 verify_all.py
