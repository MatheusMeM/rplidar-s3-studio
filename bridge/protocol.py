"""Protocolo Slamtec RPLIDAR S-series (LR001 v1.0) — camada pura, sem I/O.

Referências:
- docs-oficiais/LR001_SLAMTEC_rplidar_S-series_protocol_v1.0_en.pdf
- rplidar_sdk-master/sdk/include/sl_lidar_cmd.h (structs)
- rplidar_sdk-master/sdk/src/dataunpacker/unpacker/handler_capsules.cpp
  (algoritmo Ultra Dense, linhas 951-1047 — portado fielmente)
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

SYNC_BYTE = 0xA5

CMD_STOP = 0x25
CMD_RESET = 0x40
CMD_SCAN = 0x20
CMD_EXPRESS_SCAN = 0x82
CMD_GET_INFO = 0x50
CMD_GET_HEALTH = 0x52
CMD_GET_SAMPLERATE = 0x59
CMD_GET_LIDAR_CONF = 0x84
CMD_MOTOR_SPEED_CTRL = 0xA8

ANS_LEGACY = 0x81
ANS_CAPSULE = 0x82
ANS_ULTRA_CAPSULE = 0x83
ANS_DENSE = 0x85
ANS_ULTRA_DENSE = 0x86
ANS_DEVINFO = 0x04
ANS_HEALTH = 0x06
ANS_SAMPLERATE = 0x15
ANS_LIDAR_CONF = 0x20

CONF_SCAN_MODE_COUNT = 0x70
CONF_SCAN_MODE_US_PER_SAMPLE = 0x71
CONF_SCAN_MODE_MAX_DISTANCE = 0x74
CONF_SCAN_MODE_ANS_TYPE = 0x75
CONF_SCAN_MODE_TYPICAL = 0x7C
CONF_SCAN_MODE_NAME = 0x7F

DENSE_CAPSULE_SIZE = 84
ULTRA_DENSE_CAPSULE_SIZE = 170


# ---------------------------------------------------------------- requests

def build_request(cmd: int, payload: bytes | None = None) -> bytes:
    if not payload:
        return bytes([SYNC_BYTE, cmd])
    req = bytes([SYNC_BYTE, cmd, len(payload)]) + payload
    chk = 0
    for b in req:
        chk ^= b
    return req + bytes([chk])


def build_express_scan(working_mode: int = 0) -> bytes:
    return build_request(CMD_EXPRESS_SCAN,
                         bytes([working_mode, 0, 0, 0, 0]))


def build_motor_speed(rpm: int) -> bytes:
    return build_request(CMD_MOTOR_SPEED_CTRL, struct.pack("<H", rpm))


def build_get_lidar_conf(conf_type: int, payload: bytes = b"") -> bytes:
    return build_request(CMD_GET_LIDAR_CONF,
                         struct.pack("<I", conf_type) + payload)


# ------------------------------------------------------------- descriptors

@dataclass
class Descriptor:
    length: int
    send_mode: int
    data_type: int


def parse_descriptor(raw: bytes) -> Descriptor | None:
    if len(raw) < 7 or raw[0] != 0xA5 or raw[1] != 0x5A:
        return None
    v = struct.unpack("<I", raw[2:6])[0]
    return Descriptor(length=v & 0x3FFFFFFF, send_mode=v >> 30,
                      data_type=raw[6])


# ------------------------------------------------------------------- nodes

@dataclass
class Node:
    angle_deg: float
    dist_mm: float
    quality: int  # -1 quando o formato não fornece
    sync: bool


def parse_legacy_node(raw: bytes) -> Node | None:
    if len(raw) < 5:
        return None
    b0, b1 = raw[0], raw[1]
    s = b0 & 0x01
    s_inv = (b0 >> 1) & 0x01
    if s == s_inv or not (b1 & 0x01):
        return None
    angle_q6 = (b1 >> 1) | (raw[2] << 7)
    dist_q2 = struct.unpack("<H", raw[3:5])[0]
    return Node(angle_deg=angle_q6 / 64.0, dist_mm=dist_q2 / 4.0,
                quality=b0 >> 2, sync=bool(s))


# ------------------------------------------------------- info / health

@dataclass
class DeviceInfo:
    model_raw: int
    model_major: int
    model_sub: int
    firmware: str
    hardware: int
    serial: str


def parse_device_info(raw: bytes) -> DeviceInfo:
    model, fw_minor, fw_major, hw = raw[0], raw[1], raw[2], raw[3]
    return DeviceInfo(model_raw=model, model_major=model >> 4,
                      model_sub=model & 0x0F,
                      firmware=f"{fw_major}.{fw_minor:02d}",
                      hardware=hw, serial=raw[4:20].hex().upper())


@dataclass
class Health:
    status: int  # 0 Good / 1 Warning / 2 Error
    error_code: int


def parse_health(raw: bytes) -> Health:
    return Health(status=raw[0],
                  error_code=struct.unpack("<H", raw[1:3])[0])


# ---------------------------------------------------------------- capsules

def validate_capsule(raw: bytes) -> bool:
    """Valida sync nibbles (0xA/0x5) e checksum XOR do corpo (bytes 2..fim)."""
    if len(raw) < 4 or (raw[0] >> 4) != 0xA or (raw[1] >> 4) != 0x5:
        return False
    chk = 0
    for b in raw[2:]:
        chk ^= b
    recv = (raw[0] & 0x0F) | ((raw[1] & 0x0F) << 4)
    return chk == recv


def _angle_diff_q8(prev_q8: int, cur_q8: int) -> int:
    diff = cur_q8 - prev_q8
    if prev_q8 > cur_q8:
        diff += 360 << 8
    return diff


class _CapsuleDecoderBase:
    """Interpolação angular entre capsules consecutivas (buffer de 1)."""

    def __init__(self) -> None:
        self._prev: bytes | None = None
        self._last_angle_deg: float | None = None

    def reset(self) -> None:
        self._prev = None
        self._last_angle_deg = None

    def _sync_from_wrap(self, angle_deg: float) -> bool:
        wrapped = (self._last_angle_deg is not None
                   and angle_deg < self._last_angle_deg - 180.0)
        self._last_angle_deg = angle_deg
        return wrapped


class DenseDecoder(_CapsuleDecoderBase):
    """EXPRESS_SCAN resposta Dense Capsule 0x85 (84 bytes, 40 cabins u16).

    Sem campo de qualidade (quality = -1). Ângulo do i-ésimo ponto:
    theta_i = theta_a + AngleDiff(theta_a, theta_b)/40 * i  (PDF Fig. 4-16)
    """

    def feed(self, raw: bytes) -> list[Node]:
        if len(raw) != DENSE_CAPSULE_SIZE or not validate_capsule(raw):
            return []
        nodes: list[Node] = []
        if self._prev is not None:
            prev_q6 = struct.unpack("<H", self._prev[2:4])[0] & 0x7FFF
            cur_q6 = struct.unpack("<H", raw[2:4])[0] & 0x7FFF
            diff_q8 = _angle_diff_q8(prev_q6 << 2, cur_q6 << 2)
            for i in range(40):
                angle_q8 = (prev_q6 << 2) + (diff_q8 * i) // 40
                angle = (angle_q8 / 256.0) % 360.0
                dist = struct.unpack("<H",
                                     self._prev[4 + 2 * i:6 + 2 * i])[0]
                nodes.append(Node(angle_deg=angle, dist_mm=float(dist),
                                  quality=-1,
                                  sync=self._sync_from_wrap(angle)))
        self._prev = raw
        return nodes


_UD_THRESHOLD_1 = 2046   # (2^10-1)*2 mm
_UD_THRESHOLD_2 = 8187   # (2^11-1)*3 + 2046 mm
_UD_THRESHOLD_3 = 24567  # (2^12-1)*4 + 8187 mm


class UltraDenseDecoder(_CapsuleDecoderBase):
    """EXPRESS_SCAN resposta Ultra Dense Capsule 0x86 (170 bytes,
    32 cabins x 5 bytes = 64 amostras com qualidade).

    Porta fiel de UnpackerHandler_UltraDenseCapsuleNode
    (handler_capsules.cpp:951-1047).
    """

    def __init__(self, sample_duration_us: float = 31.25) -> None:
        super().__init__()
        self.sample_duration_us = sample_duration_us
        self._last_dist_q2 = 0
        self._last_node_sync_bit = 0

    def reset(self) -> None:
        super().reset()
        self._last_dist_q2 = 0
        self._last_node_sync_bit = 0

    def _decode_sample(self, qds: int) -> tuple[int, int]:
        scale = qds & 0x3
        if scale == 0:
            quality = qds >> 12
            dist_q2 = (qds & 0xFFC) * 2
            if self._last_dist_q2 and abs(dist_q2 - self._last_dist_q2) <= 8:
                dist_q2 = (dist_q2 + self._last_dist_q2) >> 1
        elif scale == 1:
            quality = ((qds >> 13) << 1) & 0xFF
            dist_q2 = (qds & 0x1FFC) * 3 + (_UD_THRESHOLD_1 << 2)
        elif scale == 2:
            quality = ((qds >> 14) << 2) & 0xFF
            dist_q2 = (qds & 0x3FFC) * 4 + (_UD_THRESHOLD_2 << 2)
        else:
            quality = ((qds >> 15) << 3) & 0xFF
            dist_q2 = (qds & 0x7FFC) * 5 + (_UD_THRESHOLD_3 << 2)
        self._last_dist_q2 = dist_q2
        return quality, dist_q2

    def feed(self, raw: bytes) -> list[Node]:
        if len(raw) != ULTRA_DENSE_CAPSULE_SIZE or not validate_capsule(raw):
            return []
        nodes: list[Node] = []
        if self._prev is not None:
            prev = self._prev
            prev_start_q8 = (struct.unpack("<H", prev[8:10])[0] & 0x7FFF) << 2
            cur_start_q8 = (struct.unpack("<H", raw[8:10])[0] & 0x7FFF) << 2
            diff_q8 = _angle_diff_q8(prev_start_q8, cur_start_q8)

            # descarte por salto angular implausível (linha 968 do SDK)
            sps = 1_000_000 / self.sample_duration_us
            max_diff_q8 = int(360 * 100 * 32 / sps) << 8
            if diff_q8 > max_diff_q8:
                self._prev = raw
                return []

            angle_inc_q16 = (diff_q8 << 8) // 64
            angle_raw_q16 = prev_start_q8 << 8
            for pos in range(64):
                cab = 10 + 5 * (pos >> 1)
                lo0, lo1, qh = struct.unpack("<HHB", prev[cab:cab + 5])
                if pos & 1:
                    qds = lo1 | ((qh >> 4) << 16)
                else:
                    qds = lo0 | ((qh & 0x0F) << 16)
                quality, dist_q2 = self._decode_sample(qds)

                angle_q6 = angle_raw_q16 >> 10
                sync = 1 if ((angle_raw_q16 + angle_inc_q16)
                             % (360 << 16)) < (angle_inc_q16 << 1) else 0
                sync = (sync ^ self._last_node_sync_bit) & sync
                angle_raw_q16 += angle_inc_q16

                angle_q6 %= 360 << 6
                nodes.append(Node(angle_deg=angle_q6 / 64.0,
                                  dist_mm=dist_q2 / 4.0,
                                  quality=quality, sync=bool(sync)))
                self._last_node_sync_bit = sync
        self._prev = raw
        return nodes
