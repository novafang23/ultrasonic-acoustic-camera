import struct
import numpy as np

FRAME_HEADER = b"\xAA\x55\xAA\x55"
GRID_SIZE = 64  # 8x8 pixels


def pack_acoustic_frame(frame_id: int, grid_64: np.ndarray) -> bytes:
    """Encodes an 8x8 (64-element) uint16 energy frame into a robust binary packet."""
    assert len(grid_64) == GRID_SIZE, "grid_64 must have exactly 64 elements"
    raw_payload = grid_64.astype("<u2").tobytes()
    checksum = sum(raw_payload) & 0xFFFF
    header = struct.pack("<4sHH", FRAME_HEADER, frame_id & 0xFFFF, checksum)
    return header + raw_payload


class AcousticFrameParser:
    """State-machine parser for streaming binary serial data."""

    def __init__(self):
        self.state = "SEARCH_HEADER"
        self.header_buf = bytearray()
        self.meta_buf = bytearray()
        self.payload_buf = bytearray()
        self.frame_id = 0
        self.expected_checksum = 0
        self.payload_len = GRID_SIZE * 2  # 128 bytes

    def feed_byte(self, byte_val: int):
        if self.state == "SEARCH_HEADER":
            self.header_buf.append(byte_val)
            if len(self.header_buf) > 4:
                self.header_buf.pop(0)
            if bytes(self.header_buf) == FRAME_HEADER:
                self.state = "READ_META"
                self.meta_buf = bytearray()
            return None

        if self.state == "READ_META":
            self.meta_buf.append(byte_val)
            if len(self.meta_buf) == 4:
                self.frame_id, self.expected_checksum = struct.unpack("<HH", self.meta_buf)
                self.state = "READ_PAYLOAD"
                self.payload_buf = bytearray()
            return None

        if self.state == "READ_PAYLOAD":
            self.payload_buf.append(byte_val)
            if len(self.payload_buf) == self.payload_len:
                actual_checksum = sum(self.payload_buf) & 0xFFFF
                self.state = "SEARCH_HEADER"
                self.header_buf.clear()
                if actual_checksum == self.expected_checksum:
                    grid = np.frombuffer(self.payload_buf, dtype="<u2").copy()
                    return {"frame_id": self.frame_id, "energy": grid}
                return None  # Checksum mismatch
            return None

        return None

    def feed_bytes(self, data: bytes) -> list:
        """Feeds an entire byte chunk and returns all valid decoded frames."""
        frames = []
        for b in data:
            frame = self.feed_byte(b)
            if frame is not None:
                frames.append(frame)
        return frames
