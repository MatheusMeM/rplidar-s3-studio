"""Testes do protocolo Slamtec S-series (LR001 v1.0) — requests, descriptors,
legacy nodes, Dense Capsule 0x85 e Ultra Dense Capsule 0x86."""
import struct

import protocol as p


# ---------------------------------------------------------------- requests

def test_requests_sem_payload():
    assert p.build_request(p.CMD_STOP) == bytes([0xA5, 0x25])
    assert p.build_request(p.CMD_RESET) == bytes([0xA5, 0x40])
    assert p.build_request(p.CMD_SCAN) == bytes([0xA5, 0x20])
    assert p.build_request(p.CMD_GET_INFO) == bytes([0xA5, 0x50])
    assert p.build_request(p.CMD_GET_HEALTH) == bytes([0xA5, 0x52])


def test_express_scan_payload_e_checksum():
    req = p.build_express_scan(0)
    assert req[:3] == bytes([0xA5, 0x82, 0x05])
    assert req[3:8] == bytes([0, 0, 0, 0, 0])
    chk = 0
    for b in req[:-1]:
        chk ^= b
    assert req[-1] == chk


def test_motor_speed_ctrl():
    req = p.build_motor_speed(600)
    assert req[:3] == bytes([0xA5, 0xA8, 0x02])
    assert struct.unpack("<H", req[3:5])[0] == 600
    chk = 0
    for b in req[:-1]:
        chk ^= b
    assert req[-1] == chk


def test_get_lidar_conf():
    req = p.build_get_lidar_conf(p.CONF_SCAN_MODE_TYPICAL)
    # A5 84 04 7C 00 00 00 chk
    assert req[:3] == bytes([0xA5, 0x84, 0x04])
    assert struct.unpack("<I", req[3:7])[0] == 0x7C
    req2 = p.build_get_lidar_conf(p.CONF_SCAN_MODE_NAME, struct.pack("<H", 1))
    assert req2[2] == 0x06  # 4 bytes type + 2 payload


# ------------------------------------------------------------- descriptors

def test_parse_descriptor_scan():
    d = p.parse_descriptor(bytes([0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81]))
    assert (d.length, d.send_mode, d.data_type) == (5, 1, 0x81)


def test_parse_descriptor_dense():
    d = p.parse_descriptor(bytes([0xA5, 0x5A, 0x54, 0x00, 0x00, 0x40, 0x85]))
    assert (d.length, d.send_mode, d.data_type) == (84, 1, 0x85)


def test_parse_descriptor_get_info():
    d = p.parse_descriptor(bytes([0xA5, 0x5A, 0x14, 0x00, 0x00, 0x00, 0x04]))
    assert (d.length, d.send_mode, d.data_type) == (20, 0, 0x04)


def test_parse_descriptor_invalido():
    assert p.parse_descriptor(bytes([0xA5, 0x00, 0, 0, 0, 0, 0])) is None


# ------------------------------------------------------------ legacy nodes

def _legacy_node(angle_deg, dist_mm, quality, s):
    angle_q6 = int(angle_deg * 64)
    dist_q2 = int(dist_mm * 4)
    b0 = (quality << 2) | ((0 if s else 1) << 1) | (1 if s else 0)
    b1 = ((angle_q6 & 0x7F) << 1) | 1
    b2 = (angle_q6 >> 7) & 0xFF
    return bytes([b0, b1, b2]) + struct.pack("<H", dist_q2)


def test_parse_legacy_node():
    n = p.parse_legacy_node(_legacy_node(90.0, 1234.0, 47, s=True))
    assert n is not None
    assert abs(n.angle_deg - 90.0) < 1 / 64
    assert abs(n.dist_mm - 1234.0) < 0.25
    assert n.quality == 47
    assert n.sync is True


def test_parse_legacy_node_checkbits_invalidos():
    raw = bytearray(_legacy_node(10.0, 100.0, 1, s=False))
    raw[0] |= 0x03  # S e S-barra iguais -> inválido
    assert p.parse_legacy_node(bytes(raw)) is None
    raw2 = bytearray(_legacy_node(10.0, 100.0, 1, s=False))
    raw2[1] &= 0xFE  # C bit zerado -> inválido
    assert p.parse_legacy_node(bytes(raw2)) is None


# ------------------------------------------------------- info / health

def test_parse_device_info():
    raw = bytes([0x81, 0x02, 0x01, 0x07]) + bytes(range(16))
    info = p.parse_device_info(raw)
    assert info.model_major == 8  # S3
    assert info.model_sub == 1
    assert info.firmware == "1.02"
    assert info.hardware == 7
    assert len(info.serial) == 32  # hex


def test_parse_health():
    h = p.parse_health(bytes([0, 0, 0]))
    assert h.status == 0 and h.error_code == 0
    h2 = p.parse_health(bytes([2, 0x34, 0x12]))
    assert h2.status == 2 and h2.error_code == 0x1234


# ------------------------------------------------------ dense capsule 0x85

def _dense_capsule(start_angle_deg, dists_mm, s_flag=False):
    angle_q6 = int(start_angle_deg * 64) & 0x7FFF
    if s_flag:
        angle_q6 |= 0x8000
    body = struct.pack("<H", angle_q6)
    for d in dists_mm:
        body += struct.pack("<H", int(d))
    chk = 0
    for b in body:
        chk ^= b
    hdr = bytes([0xA0 | (chk & 0x0F), 0x50 | (chk >> 4)])
    return hdr + body


def test_dense_capsule_valida():
    c = _dense_capsule(10.0, [1000] * 40)
    assert len(c) == 84
    assert p.validate_capsule(c) is True
    bad = bytearray(c)
    bad[10] ^= 0xFF
    assert p.validate_capsule(bytes(bad)) is False


def test_dense_decoder_interpola_angulo():
    dec = p.DenseDecoder()
    assert dec.feed(_dense_capsule(10.0, [1000] * 40)) == []
    nodes = dec.feed(_dense_capsule(20.0, [2000] * 40))
    assert len(nodes) == 40
    assert abs(nodes[0].angle_deg - 10.0) < 0.02
    assert abs(nodes[1].angle_deg - 10.25) < 0.02
    assert abs(nodes[39].angle_deg - 19.75) < 0.02
    assert all(n.dist_mm == 1000 for n in nodes)  # dists do capsule anterior
    assert all(n.quality == -1 for n in nodes)  # 0x85 não tem qualidade


def test_dense_decoder_wrap_360():
    dec = p.DenseDecoder()
    dec.feed(_dense_capsule(355.0, [1000] * 40))
    nodes = dec.feed(_dense_capsule(5.0, [1000] * 40))
    # AngleDiff = 10 graus com wrap; algum node cruza 0
    assert abs(nodes[0].angle_deg - 355.0) < 0.02
    assert any(n.sync for n in nodes)
    angles = [n.angle_deg for n in nodes]
    assert max(angles) < 360.0 and min(angles) >= 0.0


def test_dense_decoder_dist_zero_invalida():
    dec = p.DenseDecoder()
    dec.feed(_dense_capsule(0.0, [0] * 40))
    nodes = dec.feed(_dense_capsule(10.0, [0] * 40))
    assert all(n.dist_mm == 0 for n in nodes)


# ------------------------------------------------- ultra dense capsule 0x86

def _ud_pack_sample(quality, dist_mm, scale):
    """Codifica (quality, dist) num qds de 20 bits conforme handler_capsules.cpp."""
    dist_q2 = int(dist_mm * 4)
    if scale == 0:
        assert quality % 1 == 0 and quality <= 0xFF
        field = (dist_q2 // 2) & 0xFFC
        qds = (quality << 12) | field | 0
    elif scale == 1:
        base = 2046 * 4
        field = ((dist_q2 - base) // 3) & 0x1FFC
        qds = ((quality >> 1) << 13) | field | 1
    elif scale == 2:
        base = 8187 * 4
        field = ((dist_q2 - base) // 4) & 0x3FFC
        qds = ((quality >> 2) << 14) | field | 2
    else:
        base = 24567 * 4
        field = ((dist_q2 - base) // 5) & 0x7FFC
        qds = ((quality >> 3) << 15) | field | 3
    return qds


def _ud_capsule(start_angle_deg, samples, ts=1000, dev_status=0):
    """samples: lista de 64 tuplas (quality, dist_mm, scale)."""
    assert len(samples) == 64
    body = struct.pack("<IHH", ts, dev_status,
                       int(start_angle_deg * 64) & 0x7FFF)
    for i in range(32):
        qds0 = _ud_pack_sample(*samples[2 * i])
        qds1 = _ud_pack_sample(*samples[2 * i + 1])
        qh = ((qds1 >> 16) << 4) | (qds0 >> 16)
        body += struct.pack("<HHB", qds0 & 0xFFFF, qds1 & 0xFFFF, qh)
    chk = 0
    for b in body:
        chk ^= b
    hdr = bytes([0xA0 | (chk & 0x0F), 0x50 | (chk >> 4)])
    return hdr + body


def test_ud_capsule_tamanho_e_checksum():
    c = _ud_capsule(0.0, [(10, 1000, 0)] * 64)
    assert len(c) == 170
    assert p.validate_capsule(c) is True


def test_ud_decoder_scale0():
    dec = p.UltraDenseDecoder(sample_duration_us=31.25)
    dec.feed(_ud_capsule(10.0, [(10, 1000, 0)] * 64))
    nodes = dec.feed(_ud_capsule(20.0, [(10, 1000, 0)] * 64))
    assert len(nodes) == 64
    assert abs(nodes[0].angle_deg - 10.0) < 0.02
    assert abs(nodes[1].angle_deg - 10.15625) < 0.02
    assert all(abs(n.dist_mm - 1000.0) < 2.5 for n in nodes)
    assert all(n.quality == 10 for n in nodes)


def test_ud_decoder_todos_scales():
    dec = p.UltraDenseDecoder(sample_duration_us=31.25)
    samples = [(64, 1500, 0), (64, 6000, 1), (64, 20000, 2), (64, 35000, 3)] * 16
    dec.feed(_ud_capsule(0.0, samples))
    nodes = dec.feed(_ud_capsule(10.0, samples))
    # tolerância = passo de quantização de cada scale (2,3,4,5 mm * q2)
    for n, (q, d, s) in zip(nodes, samples):
        tol = {0: 2.5, 1: 3.5, 2: 4.5, 3: 5.5}[s]
        assert abs(n.dist_mm - d) <= tol, (n.dist_mm, d, s)
        assert abs(n.quality - q) <= {0: 0, 1: 1, 2: 3, 3: 7}[s]


def test_ud_decoder_wrap_gera_sync():
    dec = p.UltraDenseDecoder(sample_duration_us=31.25)
    dec.feed(_ud_capsule(357.0, [(10, 1000, 0)] * 64))
    nodes = dec.feed(_ud_capsule(3.0, [(10, 1000, 0)] * 64))
    assert any(n.sync for n in nodes)
