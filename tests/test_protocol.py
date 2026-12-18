import pytest

from racelab.hardware import protocol as p


def test_template_is_instructor_packet_and_self_consistent():
    assert p.TEMPLATE.hex() == "ca47d500000000006680808000008099"
    assert p.checksum(p.TEMPLATE) == p.TEMPLATE[p.IDX_CHECKSUM] == 0x80


@pytest.mark.parametrize("steer,thr,expected", [
    (100, 128, 0x64), (100, 138, 0x6E), (128, 138, 0x8A),  # golden vectors (HARDWARE_FACTS §4)
])
def test_golden_checksums(steer, thr, expected):
    pkt = p.encode(p.RawControl(steer, thr))
    assert pkt[p.IDX_CHECKSUM] == expected
    assert pkt[p.IDX_STEER] == steer and pkt[p.IDX_THROTTLE] == thr
    assert len(pkt) == 16 and pkt[:9] == p.TEMPLATE[:9] and pkt[15] == 0x99


def test_roundtrip_all_bytes():
    for s in range(0, 256, 17):
        for t in range(0, 256, 13):
            raw = p.RawControl(s, t)
            assert p.decode(p.encode(raw)) == raw


def test_checksum_modes_agree_with_zero_flags_and_differ_otherwise():
    raw = p.RawControl(120, 140)
    assert p.encode(raw, p.ChecksumMode.INSTRUCTOR) == p.encode(raw, p.ChecksumMode.WITH_FLAGS)
    raw = p.RawControl(120, 140, flag1=0x01)
    assert p.encode(raw, p.ChecksumMode.INSTRUCTOR) != p.encode(raw, p.ChecksumMode.WITH_FLAGS)


@pytest.mark.parametrize("bad", [-1, 256, 1.5, None])
def test_encode_rejects_out_of_range(bad):
    with pytest.raises(p.ProtocolError):
        p.encode(p.RawControl(bad, 128))


def test_decode_rejects_corruption():
    pkt = bytearray(p.encode(p.RawControl(100, 138)))
    with pytest.raises(p.ProtocolError):
        p.decode(bytes(pkt[:15]))
    bad = bytearray(pkt)
    bad[p.IDX_CHECKSUM] ^= 0xFF
    with pytest.raises(p.ProtocolError, match="checksum"):
        p.decode(bytes(bad))
    bad = bytearray(pkt)
    bad[0] = 0
    with pytest.raises(p.ProtocolError, match="marker"):
        p.decode(bytes(bad))
