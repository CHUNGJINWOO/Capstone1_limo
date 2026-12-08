"""Depth 영상 무손실 코덱 모음과 자기 기술형(self-describing) 컨테이너.

목적과 위치
  LIMO(Edge)에서 Depth 영상을 압축해 보내고 노트북(Central)에서 복원하는 Sensor Plane(P2)의 데이터 형식 계층이다
  (docs/PHASE1_DESIGN.md §6). ROS 메시지(sensor_msgs/Image)의 픽셀 부분만 다루며, timestamp·frame_id·CameraInfo는
  ROS 헤더와 별도 토픽에 그대로 남긴다 — 센서 원본 시각을 수신 시각으로 덮어쓰지 않기 위함이다.
  현재 검증 수준: 단위 시험 + 합성 데이터 벤치마크(노트북 x86). ROS 노드·실차 연결은 아직 없다.

코덱 (모두 픽셀 값을 비트 단위로 그대로 복원 = lossless)
  raw         압축 없음. 비교 기준선(baseline).
  rvl         RVL, C 구현(rvl.c)을 ctypes로 호출. 16-bit 정수 Depth(16UC1/mono16) 전용.
  png1/png3   OpenCV 16-bit PNG(deflate). 숫자는 압축 레벨. 시스템 numpy 1.x용 OpenCV라 `python3 -s` 필요.
  lz4         LZ4 block. 출력 크기를 헤더 값으로 제한해 압축 폭탄(decompression bomb)을 막는다.
  zstd1/zstd3 Zstandard(시스템 libzstd를 ctypes로 호출).
  shuf_zstd1  byte-plane shuffle + zstd. 32FC1(float) Depth용: 같은 자리 byte끼리 모으면(지수부끼리, 가수부끼리)
              반복 패턴이 길어져 압축이 잘 된다. NaN/Inf의 bit 패턴까지 보존한다.

컨테이너 (little endian, 헤더 40 byte)
  magic 'LDC1' | ver u8 | codec u8 | enc u8 | flags u8 | width u32 | height u32
  | orig_step u32 | raw_len u32 | payload_len u32 | crc32(raw pixels) u32 | reserved u32 (0)
  | crc32(header bytes 0..35) u32
  - 픽셀은 행 사이 여백 없이(step = width × bytes_per_pixel) little-endian으로 실어 보낸다.
    원래 step(행 길이 [byte])과 endianness는 복원 시 되살린다(행 끝 padding byte는 영상 내용이 아니므로 0으로 복원).
  - CRC 두 개: 헤더 CRC는 크기·endianness 플래그 등 메타데이터 손상을, 픽셀 CRC는 복원 결과 손상을 잡는다.
    퍼징 시험에서 헤더 CRC가 없으면 endianness 플래그 1 bit 손상이 "정상 복원"처럼 보이는 결함이 발견되어 추가했다.
  - CRC32는 우연한 손상 검출용이며 위조 방지(인증)가 아니다. 인증은 전송 계층(Tailscale/WireGuard)이 담당한다.
"""
from __future__ import annotations

import ctypes
import ctypes.util
import os
import struct
import subprocess
import zlib
from dataclasses import dataclass

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MAGIC = b"LDC1"
VERSION = 1
HDR = struct.Struct("<4sBBBBIIIIIIII")
assert HDR.size == 40

ENCODINGS = {"16UC1": (1, np.dtype("<u2")), "mono16": (2, np.dtype("<u2")), "32FC1": (3, np.dtype("<f4"))}
ENC_BY_ID = {v[0]: (k, v[1]) for k, v in ENCODINGS.items()}
CODECS = ["raw", "rvl", "png1", "png3", "lz4", "zstd1", "zstd3", "shuf_zstd1"]
CODEC_ID = {name: i for i, name in enumerate(CODECS)}
FLAG_BIGENDIAN = 0x1


class CodecError(ValueError):
    pass


# ---------------------------------------------------------------- RVL (C)
def _load_rvl():
    # 정식 패키지 배치: rvl.c는 ../src/rvl.c (C++ 라이브러리와 같은 원본 1개만 유지 — 중복 사본을 두지 않음).
    # 공유 라이브러리는 소스 트리가 아니라 LDC_BUILD_DIR(기본: 임시 디렉터리)에 빌드한다(생성물이 소스에 섞이지 않게).
    src = next(p for p in (os.path.join(HERE, "rvl.c"), os.path.join(HERE, "..", "src", "rvl.c")) if os.path.exists(p))
    import tempfile
    bdir = os.environ.get("LDC_BUILD_DIR") or os.path.join(tempfile.gettempdir(), f"limo_depth_codec_{os.getuid()}")
    so = os.path.join(bdir, "librvl.so")
    if not os.path.exists(so) or os.path.getmtime(so) < os.path.getmtime(src):
        os.makedirs(os.path.dirname(so), exist_ok=True)
        subprocess.check_call(["gcc", "-O2", "-Wall", "-Wextra", "-fPIC", "-shared", "-o", so, src])
    lib = ctypes.CDLL(so)
    lib.rvl_max_compressed_size.argtypes = [ctypes.c_size_t]
    lib.rvl_max_compressed_size.restype = ctypes.c_size_t
    lib.rvl_encode.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t]
    lib.rvl_encode.restype = ctypes.c_long
    lib.rvl_decode.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t]
    lib.rvl_decode.restype = ctypes.c_int
    return lib


_RVL = _load_rvl()


def rvl_encode(px: np.ndarray) -> bytes:
    px = np.ascontiguousarray(px, dtype="<u2")
    n = px.size
    cap = _RVL.rvl_max_compressed_size(n)
    out = ctypes.create_string_buffer(cap)
    k = _RVL.rvl_encode(px.ctypes.data, n, out, cap)
    if k < 0:
        raise CodecError("rvl: output buffer overflow")
    return out.raw[:k]


def rvl_decode(buf: bytes, n: int) -> np.ndarray:
    out = np.empty(n, dtype="<u2")
    rc = _RVL.rvl_decode(buf, len(buf), out.ctypes.data, n)
    if rc != 0:
        raise CodecError(f"rvl: decode error {rc}")
    return out


# ---------------------------------------------------------------- zstd (system lib)
def _load_zstd():
    name = ctypes.util.find_library("zstd")
    if not name:
        return None
    lib = ctypes.CDLL(name)
    lib.ZSTD_compressBound.argtypes = [ctypes.c_size_t]
    lib.ZSTD_compressBound.restype = ctypes.c_size_t
    lib.ZSTD_compress.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int]
    lib.ZSTD_compress.restype = ctypes.c_size_t
    lib.ZSTD_decompress.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t]
    lib.ZSTD_decompress.restype = ctypes.c_size_t
    lib.ZSTD_isError.argtypes = [ctypes.c_size_t]
    lib.ZSTD_isError.restype = ctypes.c_uint
    return lib


_ZSTD = _load_zstd()


def zstd_compress(data: bytes, level: int) -> bytes:
    if _ZSTD is None:
        raise CodecError("zstd: libzstd not available")
    cap = _ZSTD.ZSTD_compressBound(len(data))
    out = ctypes.create_string_buffer(cap)
    k = _ZSTD.ZSTD_compress(out, cap, data, len(data), level)
    if _ZSTD.ZSTD_isError(k):
        raise CodecError("zstd: compress error")
    return out.raw[:k]


def zstd_decompress(data: bytes, raw_len: int) -> bytes:
    out = ctypes.create_string_buffer(raw_len)
    k = _ZSTD.ZSTD_decompress(out, raw_len, data, len(data))
    if _ZSTD.ZSTD_isError(k) or k != raw_len:
        raise CodecError("zstd: decompress error / size mismatch")
    return out.raw


# ---------------------------------------------------------------- optional backends
try:
    import lz4.block as _lz4
except Exception:  # pragma: no cover - environment dependent
    _lz4 = None

try:
    import cv2 as _cv2  # needs a numpy ABI-compatible OpenCV
except Exception:  # pragma: no cover - environment dependent
    _cv2 = None


def available_codecs(encoding: str) -> list[str]:
    out = ["raw"]
    is16 = ENCODINGS[encoding][1].itemsize == 2
    if is16:
        out.append("rvl")
        if _cv2 is not None:
            out += ["png1", "png3"]
    if _lz4 is not None:
        out.append("lz4")
    if _ZSTD is not None:
        out += ["zstd1", "zstd3"]
        if not is16:
            out.append("shuf_zstd1")
    return out


def _shuffle(b: bytes, itemsize: int) -> bytes:
    a = np.frombuffer(b, dtype=np.uint8).reshape(-1, itemsize)
    return a.T.copy().tobytes()


def _unshuffle(b: bytes, itemsize: int) -> bytes:
    a = np.frombuffer(b, dtype=np.uint8).reshape(itemsize, -1)
    return a.T.copy().tobytes()


@dataclass
class DepthImage:
    encoding: str
    width: int
    height: int
    step: int
    is_bigendian: int
    data: bytes  # exactly as in sensor_msgs/Image.data


def _packed_pixels(img: DepthImage) -> np.ndarray:
    if img.encoding not in ENCODINGS:
        raise CodecError(f"unsupported encoding {img.encoding}")
    dt = ENCODINGS[img.encoding][1]
    row = img.width * dt.itemsize
    if img.step < row or len(img.data) < img.step * img.height:
        raise CodecError("inconsistent step/data length")
    buf = np.frombuffer(img.data, dtype=np.uint8)[: img.step * img.height].reshape(img.height, img.step)[:, :row]
    src_dt = dt.newbyteorder(">") if img.is_bigendian else dt
    px = np.ascontiguousarray(buf).view(src_dt).reshape(img.height, img.width)
    return px.astype(dt, copy=False)  # little-endian packed


def encode(img: DepthImage, codec: str) -> bytes:
    """DepthImage를 컨테이너 바이트열로 압축한다.

    입력: sensor_msgs/Image와 같은 필드(encoding, width, height, step, is_bigendian, data).
    반환: 헤더(40 byte) + 압축 payload. 지원하지 않는 encoding/코덱 조합이면 CodecError.
    처리 흐름: 행 padding 제거·little-endian 정렬(_packed_pixels) → 원본 CRC 계산 → 코덱 압축 → 헤더 CRC.
    메모리: numpy 변환과 tobytes()에서 프레임당 1~2회 복사가 생긴다(640×400×2 byte ≈ 0.5 MB, 노트북에서 1 ms 미만).
    """
    enc_id, dt = ENCODINGS[img.encoding]
    px = _packed_pixels(img)
    raw = px.tobytes()
    if codec == "raw":
        payload = raw
    elif codec == "rvl":
        if dt.itemsize != 2:
            raise CodecError("rvl supports 16-bit depth only")
        payload = rvl_encode(px)
    elif codec in ("png1", "png3"):
        if dt.itemsize != 2 or _cv2 is None:
            raise CodecError("png unavailable for this input/environment")
        ok, b = _cv2.imencode(".png", px, [_cv2.IMWRITE_PNG_COMPRESSION, int(codec[-1])])
        if not ok:
            raise CodecError("png encode failed")
        payload = b.tobytes()
    elif codec == "lz4":
        payload = _lz4.compress(raw, store_size=False)
    elif codec in ("zstd1", "zstd3"):
        payload = zstd_compress(raw, int(codec[-1]))
    elif codec == "shuf_zstd1":
        payload = zstd_compress(_shuffle(raw, dt.itemsize), 1)
    else:
        raise CodecError(f"unknown codec {codec}")
    flags = FLAG_BIGENDIAN if img.is_bigendian else 0
    fields = [MAGIC, VERSION, CODEC_ID[codec], enc_id, flags, img.width, img.height, img.step,
              len(raw), len(payload), zlib.crc32(raw) & 0xFFFFFFFF, 0, 0]
    hdr = bytearray(HDR.pack(*fields))
    struct.pack_into("<I", hdr, 36, zlib.crc32(bytes(hdr[:36])) & 0xFFFFFFFF)
    return bytes(hdr) + payload


def decode(blob: bytes) -> DepthImage:
    """컨테이너를 원래 DepthImage로 복원한다. 네트워크 입력은 신뢰하지 않는다는 전제로 작성했다.

    검사 순서: 헤더 길이 → magic/version → 헤더 CRC → 플래그·코덱·encoding 값 → 크기 일관성(최대 64 MB)
    → payload 길이 → 코덱별 복원(출력 크기 제한) → 픽셀 CRC. 하나라도 어긋나면 CodecError를 던지고
    부분 결과를 돌려주지 않는다. 호출자(향후 ROS 노드)는 오류 프레임을 버리고 Data Age로 신선도를 판단해야 한다.
    """
    if len(blob) < HDR.size:
        raise CodecError("truncated header")
    magic, ver, cid, enc_id, flags, w, h, step, raw_len, plen, crc, reserved, hcrc = HDR.unpack_from(blob)
    if magic != MAGIC or ver != VERSION:
        raise CodecError("bad magic/version")
    if zlib.crc32(blob[:36]) & 0xFFFFFFFF != hcrc or reserved != 0:
        raise CodecError("header integrity check failed")
    if flags & ~FLAG_BIGENDIAN:
        raise CodecError("unknown flags")
    if cid >= len(CODECS) or enc_id not in ENC_BY_ID:
        raise CodecError("unknown codec/encoding id")
    encoding, dt = ENC_BY_ID[enc_id]
    if w == 0 or h == 0 or raw_len != w * h * dt.itemsize or step < w * dt.itemsize or step > (1 << 20):
        raise CodecError("inconsistent geometry")
    if raw_len > (64 << 20):
        raise CodecError("image too large")
    payload = blob[HDR.size:]
    if len(payload) != plen:
        raise CodecError("payload length mismatch")
    codec = CODECS[cid]
    if codec == "raw":
        raw = bytes(payload)
    elif codec == "rvl":
        raw = rvl_decode(payload, w * h).tobytes()
    elif codec in ("png1", "png3"):
        if _cv2 is None:
            raise CodecError("png decoder unavailable")
        px = _cv2.imdecode(np.frombuffer(payload, np.uint8), _cv2.IMREAD_UNCHANGED)
        if px is None or px.dtype != np.uint16 or px.shape != (h, w):
            raise CodecError("png decode mismatch")
        raw = px.astype("<u2").tobytes()
    elif codec == "lz4":
        raw = _lz4.decompress(payload, uncompressed_size=raw_len)  # bounded output
    elif codec in ("zstd1", "zstd3"):
        raw = zstd_decompress(payload, raw_len)
    else:  # shuf_zstd1
        raw = _unshuffle(zstd_decompress(payload, raw_len), dt.itemsize)
    if len(raw) != raw_len or (zlib.crc32(raw) & 0xFFFFFFFF) != crc:
        raise CodecError("integrity check failed (crc32)")
    px = np.frombuffer(raw, dtype=dt).reshape(h, w)
    if flags & FLAG_BIGENDIAN:
        px = px.astype(dt.newbyteorder(">"))
    rowb = px.view(np.uint8).reshape(h, w * dt.itemsize)
    if step != w * dt.itemsize:
        full = np.zeros((h, step), dtype=np.uint8)
        full[:, : w * dt.itemsize] = rowb
        rowb = full
    return DepthImage(encoding, w, h, step, 1 if flags & FLAG_BIGENDIAN else 0, rowb.tobytes())


def pixels_equal(a: DepthImage, b: DepthImage) -> bool:
    """Bit-exact pixel comparison (NaN payloads compared bitwise, padding ignored)."""
    if (a.encoding, a.width, a.height, a.step, a.is_bigendian) != (b.encoding, b.width, b.height, b.step, b.is_bigendian):
        return False
    pa, pb = _packed_pixels(a), _packed_pixels(b)
    return pa.view(np.uint8).tobytes() == pb.view(np.uint8).tobytes()
