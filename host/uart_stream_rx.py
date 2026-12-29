"""Protocol v2 binary framing, CRC-16/CCITT-FALSE, and sliding-window UART receiver.

Wire format (252 bytes @ 921,600 baud 8N1):
  [0..3]    Sync header: 0xAA 0x55 0xAA 0x55
  [4]       Format byte: 0x2B (v2, 11x11 Mitchell log2-dB)
  [5]       Flags byte : {5'b0, bist_mode, swap_lr, cic_comp_en}
  [6..7]    frame_id   : uint16 LE
  [8..249]  Payload    : 121 x uint16 LE Mitchell log2 energies (row-major 11x11)
  [250..251] CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF) over bytes [4..249] (uint16 LE)
"""
import os
import struct
import sys
import numpy as np

_HOST_DIR = os.path.dirname(os.path.abspath(__file__))
_DSP_DIR = os.path.abspath(os.path.join(_HOST_DIR, "..", "dsp"))
if _DSP_DIR not in sys.path:
    sys.path.insert(0, _DSP_DIR)

from beamformer_model import decode_log2_u16_db

FRAME_HEADER = b"\xAA\x55\xAA\x55"
FORMAT_V2 = 0x2B
GRID_ROWS = 11
GRID_COLS = 11
GRID_SIZE = GRID_ROWS * GRID_COLS  # 121
PAYLOAD_BYTES = GRID_SIZE * 2      # 242
FRAME_SIZE = 4 + 4 + PAYLOAD_BYTES + 2  # 252


def crc16_ccitt(data: bytes) -> int:
    """Compute CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF) matching rtl/uart_frame_tx.v."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_acoustic_frame(frame_id: int, grid_121: np.ndarray, flags: int = 0x01) -> bytes:
    """Encode an 11x11 (121-element) uint16 Mitchell log2 frame into Protocol v2 bytes."""
    flat = np.asarray(grid_121, dtype="<u2").ravel()
    assert len(flat) == GRID_SIZE, f"Expected {GRID_SIZE} pixels, got {len(flat)}"
    body = struct.pack("<BBH", FORMAT_V2, flags & 0xFF, frame_id & 0xFFFF) + flat.tobytes()
    crc = crc16_ccitt(body)
    return FRAME_HEADER + body + struct.pack("<H", crc)


class AcousticFrameParser:
    """Sliding-window streaming parser with instant header resync and CRC-16 verification."""

    def __init__(self):
        self.buf = bytearray()
        self.valid_frames = 0
        self.crc_errors = 0
        self.resync_bytes = 0

    def feed_bytes(self, data: bytes) -> list:
        """Append incoming bytes and return all valid decoded v2 frames."""
        if data:
            self.buf.extend(data)
        frames = []
        while True:
            idx = self.buf.find(FRAME_HEADER)
            if idx < 0:
                # Keep at most 3 trailing bytes in case header straddles chunk boundary
                if len(self.buf) > 3:
                    drop = len(self.buf) - 3
                    self.resync_bytes += drop
                    del self.buf[:drop]
                break

            if idx > 0:
                self.resync_bytes += idx
                del self.buf[:idx]

            if len(self.buf) < FRAME_SIZE:
                break

            candidate = bytes(self.buf[:FRAME_SIZE])
            fmt = candidate[4]
            if fmt != FORMAT_V2:
                # False header sync inside noise: advance 1 byte and keep searching
                self.resync_bytes += 1
                del self.buf[:1]
                continue

            body = candidate[4 : 4 + 4 + PAYLOAD_BYTES]
            (rx_crc,) = struct.unpack("<H", candidate[FRAME_SIZE - 2 : FRAME_SIZE])
            calc_crc = crc16_ccitt(body)
            if rx_crc != calc_crc:
                # Corrupted frame: advance 1 byte so any embedded real header is never dropped!
                self.crc_errors += 1
                self.resync_bytes += 1
                del self.buf[:1]
                continue

            _, flags, frame_id = struct.unpack("<BBH", body[:4])
            energy_u16 = np.frombuffer(body[4:], dtype="<u2").copy()
            del self.buf[:FRAME_SIZE]
            self.valid_frames += 1
            frames.append(
                {
                    "frame_id": int(frame_id),
                    "flags": {
                        "raw": int(flags),
                        "cic_comp": bool(flags & 0x01),
                        "swap_lr": bool(flags & 0x02),
                        "bist": bool(flags & 0x04),
                    },
                    "energy": energy_u16,
                    "db": decode_log2_u16_db(energy_u16),
                }
            )
        return frames

    def feed_byte(self, byte_val: int):
        """Convenience single-byte wrapper returning a decoded frame or None."""
        out = self.feed_bytes(bytes([byte_val & 0xFF]))
        return out[0] if out else None
