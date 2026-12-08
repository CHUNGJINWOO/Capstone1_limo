"""Pure helpers (numpy + PIL, no ROS, no adapter import) that decide whether two occupancy grids are THE SAME MAP by cell content.

Canonical encoding (the encoding the Robot Agent uploads): free 255, occupied 0, unknown 128, row 0 = top (+y).
A saved PGM (free 254, occupied 0, unknown 205) is converted to it. The identity of a map is the SHA-256 of the canonical bytes
plus its shape, so a map with the same size/origin/resolution but different content has a different identity."""
import hashlib
import io
import json
import re

import numpy as np


def read_pgm(path):
    data = open(path, 'rb').read()
    m = re.match(rb'P5\s+(\d+)\s+(\d+)\s+(\d+)\s', data)
    if not m:
        raise ValueError('not a binary PGM (P5)')
    w, h = int(m.group(1)), int(m.group(2))
    return np.frombuffer(data[m.end():m.end() + w * h], dtype=np.uint8).reshape(h, w)


def canonical_from_pgm_array(img):
    """saved map_server PGM (trinary): occupied 0 -> 0, free >= 250 -> 255, everything else (205 unknown) -> 128"""
    out = np.full(img.shape, 128, np.uint8)
    out[img == 0] = 0
    out[img >= 250] = 255
    return out


def canonical_from_png_bytes(png):
    from PIL import Image
    a = np.array(Image.open(io.BytesIO(png)).convert('L'))
    out = np.full(a.shape, 128, np.uint8)
    out[a < 50] = 0
    out[a >= 200] = 255
    return out


def content_sha256(canon):
    h = hashlib.sha256()
    h.update(f'{canon.shape[0]}x{canon.shape[1]}:'.encode())
    h.update(canon.tobytes())
    return h.hexdigest()


def diff_cells(a, b):
    if a.shape != b.shape:
        return None
    return int((a != b).sum())


def map_id(label, content_hash):
    """human-readable map version id, e.g. 'map_002@run_010#1a2b3c4d5e6f'"""
    return f'{label}#{content_hash[:12]}'


def signature_from_pgm(path, label):
    canon = canonical_from_pgm_array(read_pgm(path))
    h = content_sha256(canon)
    return {'content_sha256': h, 'map_id': map_id(label, h), 'shape': list(canon.shape)}, canon


def canonical_to_png_bytes(canon):
    """Inverse of canonical_from_png_bytes (used by tests / synthetic fixtures)."""
    from PIL import Image
    buf = io.BytesIO()
    Image.fromarray(canon).save(buf, format='PNG')
    return buf.getvalue()
