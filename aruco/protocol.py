"""Proposed UDP payload codec v1; FPGA Ethernet endpoint is not implemented yet."""
from __future__ import annotations

import math
import struct
import zlib
from dataclasses import dataclass

WIDTH = HEIGHT = 124
FRAME_BYTES = WIDTH * HEIGHT
CHUNK_BYTES = 1024
CHUNKS = (FRAME_BYTES + CHUNK_BYTES - 1) // CHUNK_BYTES
MAX_MARKERS = 8
MAGIC, VERSION = b"A7AR", 1
IMAGE, RESULT = 1, 2
OK, CANDIDATE_OVERFLOW, OUTPUT_OVERFLOW = 0, 1, 2
HEADER = struct.Struct("!4sBBHIIHHII")
RESULT_HEADER = struct.Struct("!HHI")
MARKER = struct.Struct("!H8H")


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def encode(kind: int, session: int, frame_id: int, index: int,
           count: int, frame_crc: int, payload: bytes) -> bytes:
    if not 1 <= session <= 0xFFFFFFFF or not 0 <= frame_id <= 0xFFFFFFFF:
        raise ValueError("Invalid session/frame ID")
    header = HEADER.pack(MAGIC, VERSION, kind, 0, session, frame_id, index, count, frame_crc, 0)
    checksum = crc32(header[:-4] + payload)
    return header[:-4] + struct.pack("!I", checksum) + payload


def decode(packet: bytes):
    if len(packet) < HEADER.size:
        raise ValueError("Short packet")
    magic, version, kind, flags, session, frame_id, index, count, frame_crc, checksum = HEADER.unpack_from(packet)
    payload = packet[HEADER.size:]
    if magic != MAGIC or version != VERSION or kind not in (IMAGE, RESULT) or flags or not session:
        raise ValueError("Unsupported header")
    if crc32(packet[:HEADER.size-4] + payload) != checksum:
        raise ValueError("Packet CRC mismatch")
    if kind == IMAGE:
        length = min(CHUNK_BYTES, FRAME_BYTES - index * CHUNK_BYTES)
        if count != CHUNKS or not 0 <= index < CHUNKS or len(payload) != length:
            raise ValueError("Invalid image chunk")
    elif index != 0 or count != 1:
        raise ValueError("Results must use a single packet")
    return kind, session, frame_id, index, count, frame_crc, payload


def image_packets(frame: bytes, session: int, frame_id: int) -> list[bytes]:
    if len(frame) != FRAME_BYTES:
        raise ValueError("Image must be exactly 15376 bytes")
    checksum = crc32(frame)
    return [encode(IMAGE, session, frame_id, i, CHUNKS, checksum,
                   frame[i*CHUNK_BYTES:(i+1)*CHUNK_BYTES]) for i in range(CHUNKS)]


@dataclass(frozen=True)
class Frame:
    session: int
    frame_id: int
    crc: int
    pixels: bytes


class Reassembler:
    """Bounded two-frame receiver for one configured session.

    Frame IDs must increase within a session, without wrapping. Only the latest
    two IDs are eligible. A timed-out/completed ID cannot restart. 'now' is a
    monotonic timestamp supplied by caller, not a wall clock or sender timestamp.
    """
    def __init__(self, session: int, timeout: float = 0.1):
        if not 1 <= session <= 0xFFFFFFFF or timeout <= 0:
            raise ValueError("Invalid session or timeout")
        self.session, self.timeout = session, timeout
        self.highest = -1
        self.slots = {}
        self.closed = set()

    def push(self, packet: bytes, now: float) -> Frame | None:
        kind, session, frame_id, index, _, checksum, payload = decode(packet)
        if kind != IMAGE or session != self.session:
            raise ValueError("Unexpected packet type/session")
        for old_id, slot in list(self.slots.items()):
            if now - slot["started"] >= self.timeout:
                del self.slots[old_id]
                self.closed.add(old_id)
        if frame_id > self.highest:
            self.highest = frame_id
            self.slots = {k: v for k, v in self.slots.items() if k >= frame_id - 1}
            self.closed = {k for k in self.closed if k >= frame_id - 1}
        if frame_id < self.highest - 1 or frame_id in self.closed:
            return None
        slot = self.slots.setdefault(frame_id, {"started": now, "crc": checksum, "chunks": {}})
        if slot["crc"] != checksum or (index in slot["chunks"] and slot["chunks"][index] != payload):
            del self.slots[frame_id]
            self.closed.add(frame_id)
            raise ValueError("Conflicting chunks; frame discarded")
        slot["chunks"][index] = payload
        if len(slot["chunks"]) < CHUNKS:
            return None
        pixels = b"".join(slot["chunks"][i] for i in range(CHUNKS))
        del self.slots[frame_id]
        self.closed.add(frame_id)
        if crc32(pixels) != checksum:
            raise ValueError("Full image CRC mismatch")
        return Frame(session, frame_id, checksum, pixels)


def result_packet(frame: Frame, markers: list[dict], processing_cycles: int = 0,
                  status: int = OK) -> bytes:
    if status not in (OK, CANDIDATE_OVERFLOW, OUTPUT_OVERFLOW):
        raise ValueError("Unknown result status")
    if not 0 <= processing_cycles <= 0xFFFFFFFF:
        raise ValueError("Invalid cycle count")
    if len(markers) > MAX_MARKERS:
        raise ValueError("Report OUTPUT_OVERFLOW explicitly, do not truncate silently")
    payload = RESULT_HEADER.pack(status, len(markers), processing_cycles)
    for marker in markers:
        if not 0 <= marker["id"] < 50:
            raise ValueError("ID is outside DICT_4X4_50")
        corners = marker["corners"]
        if len(corners) != 4 or any(len(point) != 2 for point in corners):
            raise ValueError("Four xy pairs required")
        coords = []
        for point in corners:
            for value in point:
                if not math.isfinite(value) or not 0 <= value <= SIZE_LIMIT:
                    raise ValueError("Corner outside image")
                coords.append(math.floor(value * 256 + 0.5))
        payload += MARKER.pack(marker["id"], *coords)
    return encode(RESULT, frame.session, frame.frame_id, 0, 1, frame.crc, payload)


SIZE_LIMIT = WIDTH - 1


def parse_result(packet: bytes) -> dict:
    kind, session, frame_id, _, _, checksum, payload = decode(packet)
    if kind != RESULT or len(payload) < RESULT_HEADER.size:
        raise ValueError("Expected result packet")
    status, count, cycles = RESULT_HEADER.unpack_from(payload)
    if status not in (OK, CANDIDATE_OVERFLOW, OUTPUT_OVERFLOW) or count > MAX_MARKERS:
        raise ValueError("Invalid result status/count")
    if len(payload) != RESULT_HEADER.size + count * MARKER.size:
        raise ValueError("Invalid result length")
    markers = []
    for i in range(count):
        marker_id, *coords = MARKER.unpack_from(payload, RESULT_HEADER.size + i * MARKER.size)
        if marker_id >= 50 or any(v > SIZE_LIMIT * 256 for v in coords):
            raise ValueError("Invalid marker ID/coordinates")
        markers.append({"id": marker_id, "corners": [[coords[j]/256, coords[j+1]/256] for j in range(0, 8, 2)]})
    return {"session": session, "frame_id": frame_id, "frame_crc": checksum,
            "status": status, "processing_cycles": cycles, "markers": markers}
