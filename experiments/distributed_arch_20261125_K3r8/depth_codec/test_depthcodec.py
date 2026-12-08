"""Unit tests: bit-exact round trip, metadata/layout preservation, malformed-input rejection.

Run:  python3 -s -m unittest -v test_depthcodec   (from this directory; -s keeps the system numpy
      so OpenCV PNG is testable - see docs/PHASE0_SURVEY.md, laptop numpy ABI issue)
"""
import os
import random
import struct
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import depthcodec as dc  # noqa: E402
from synth_depth import make_frame  # noqa: E402


def img16(px, step=None, big=0, enc="16UC1"):
    h, w = px.shape
    row = w * 2
    step = step or row
    dt = ">u2" if big else "<u2"
    b = np.zeros((h, step), np.uint8)
    b[:, :row] = px.astype(dt).view(np.uint8).reshape(h, row)
    return dc.DepthImage(enc, w, h, step, big, b.tobytes())


def img32(px, step=None, big=0):
    h, w = px.shape
    row = w * 4
    step = step or row
    dt = ">f4" if big else "<f4"
    b = np.zeros((h, step), np.uint8)
    b[:, :row] = px.astype(dt).view(np.uint8).reshape(h, row)
    return dc.DepthImage("32FC1", w, h, step, big, b.tobytes())


class RoundTrip(unittest.TestCase):
    def check(self, im):
        for codec in dc.available_codecs(im.encoding):
            with self.subTest(codec=codec, w=im.width, h=im.height, step=im.step, big=im.is_bigendian):
                out = dc.decode(dc.encode(im, codec))
                self.assertTrue(dc.pixels_equal(im, out))
                self.assertEqual((out.width, out.height, out.step, out.encoding, out.is_bigendian),
                                 (im.width, im.height, im.step, im.encoding, im.is_bigendian))

    def test_synthetic_scene(self):
        for seed in range(5):
            self.check(img16(make_frame(seed)))

    def test_edge_patterns(self):
        rng = np.random.default_rng(7)
        pats = [
            np.zeros((4, 5), np.uint16),                       # all invalid
            np.full((3, 7), 65535, np.uint16),                 # max value
            np.ones((1, 1), np.uint16),
            np.tile(np.array([0, 65535], np.uint16), (5, 9)),   # alternating worst case
            rng.integers(0, 65536, (37, 53)).astype(np.uint16),  # random (incompressible)
            np.arange(1, 1 + 31 * 17, dtype=np.uint16).reshape(31, 17),
        ]
        for p in pats:
            self.check(img16(p))

    def test_step_padding_and_endianness(self):
        p = make_frame(3, width=101, height=33)
        self.check(img16(p, step=101 * 2 + 6))
        self.check(img16(p, big=1))
        self.check(img16(p, enc="mono16"))

    def test_float_depth_nan_inf_bits(self):
        rng = np.random.default_rng(1)
        f = rng.uniform(0.3, 8.0, (40, 60)).astype(np.float32)
        f[0, :5] = np.nan
        f[1, :3] = np.inf
        f[2, :3] = -np.inf
        f[3, :3] = 0.0
        f[4, 0] = -0.0
        raw = f.view(np.uint32).copy()
        raw[5, 0] = 0x7FC12345  # NaN with payload: must survive bit-exactly
        im = img32(raw.view(np.float32))
        self.check(im)
        self.check(img32(raw.view(np.float32), step=60 * 4 + 8, big=1))
        with self.assertRaises(dc.CodecError):
            dc.encode(im, "rvl")


class Malformed(unittest.TestCase):
    def setUp(self):
        self.im = img16(make_frame(11, width=64, height=40))

    def test_rejects_corruption(self):
        rnd = random.Random(5)
        for codec in dc.available_codecs("16UC1"):
            blob = bytearray(dc.encode(self.im, codec))
            for _ in range(200):
                b = bytearray(blob)
                mode = rnd.randrange(3)
                if mode == 0:
                    i = rnd.randrange(dc.HDR.size, len(b))
                    b[i] ^= 1 << rnd.randrange(8)
                elif mode == 1:
                    b = b[: rnd.randrange(0, len(b))]
                else:
                    i = rnd.randrange(0, dc.HDR.size)
                    b[i] ^= 0xFF
                try:
                    out = dc.decode(bytes(b))
                except (dc.CodecError, Exception):
                    continue
                # Anything that decodes must be the exact original (CRC protects payload).
                self.assertTrue(dc.pixels_equal(self.im, out), codec)

    def test_rvl_bounds(self):
        # A huge zero-run claim must be rejected, not overflow the output.
        bogus = struct.pack("<I", 0x7777_7770)
        with self.assertRaises(dc.CodecError):
            dc.rvl_decode(bogus, 10)
        with self.assertRaises(dc.CodecError):
            dc.rvl_decode(b"", 10)

    def test_geometry_limits(self):
        blob = bytearray(dc.encode(self.im, "raw"))
        struct.pack_into("<I", blob, 8, 1 << 30)  # width
        with self.assertRaises(dc.CodecError):
            dc.decode(bytes(blob))


if __name__ == "__main__":
    unittest.main()
