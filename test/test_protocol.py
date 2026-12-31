"""
Created by OpenAI GPT-6 (Codex) on 2026-12-31. This code was generated
by AI and likely has not been reviewed by a human.

Verify receiver configuration, serial framing and ROS navigation messages.

From ~/gps_ws with the built workspace sourced, run

    colcon test --packages-select ublox_f10n_node --event-handlers console_direct+

Expect passing tests without hardware. Assertion failures identify incorrect
packet fields, framing or unit conversions.
"""
import math
import struct

from std_msgs.msg import Header

from ublox_f10n_node import messages as msg
from ublox_f10n_node.protocol import configure, frames, packet


def test_config():
    cls, mid, data = next(frames(bytearray(configure(5))))
    assert (cls, mid, data[:4]) == (6, 138, bytes([0, 1, 0, 0]))
    assert struct.unpack_from('<IHIH', data, 4) == (0x30210001, 200, 0x30210002, 1)
    values = dict(struct.iter_unpack('<IB', data[16:]))
    assert all(values[k] == 1 for k in (0x10310004, 0x10310009, 0x10310028, 0x20910007))
    assert values[0x20910016] == 5
    assert values[0x20910346] == 5
    assert values[0x20910084] == 1


def test_stream():
    poll = bytes.fromhex('b562010700000819')
    assert packet(1, 7, b'') == poll
    buf = bytearray(b'$GNGGA\r\n' + poll[:-1] + b'X' + poll[:1])
    assert not list(frames(buf))
    buf.extend(poll[1:] + poll)
    assert list(frames(buf)) == [(1, 7, b'')] * 2


def test_fix():
    data = bytearray(92)
    assert math.isnan(msg.fix(msg.pvt(data, Header())).latitude)
    struct.pack_into('<BBxxiiiiII', data, 20, 3, 1, -1200000000, 350000000,
                     12500, 9000, 500, 2000)
    f = msg.fix(msg.pvt(data, Header()))
    assert (f.longitude, f.latitude, f.altitude) == (-120., 35., 12.5)
    assert f.position_covariance_type == 1
    assert list(f.position_covariance) == [0.125, 0, 0, 0, 0.125, 0, 0, 0, 4]
    data[78] = 1
    assert msg.fix(msg.pvt(data, Header())).status.status == -1


def test_auxiliary():
    assert msg.dop(bytes(18), Header()).itow == 0
    assert msg.status(bytes(16), Header()).ttff == 0
    data = struct.pack('<IBBxxBBBbhhI', 0, 1, 1, 2, 10, 42, -2, 77, -4, 8)
    assert msg.sat(data, Header()).sv_info[0].flags.sv_used


def test_ram_readback():
    from ublox_f10n_node.protocol import read_ram, ram_matches
    cls, mid, query = next(frames(bytearray(read_ram(5))))
    assert (cls, mid, query[:4]) == (6, 139, bytes(4))
    assert len(query) == 4 + 21 * 4
    response = bytes([1, 0, 0, 0]) + configure(5)[10:-2]
    assert ram_matches(response, 5)
    assert not ram_matches(response, 4)
    assert not ram_matches(response[:-1], 5)
    assert not ram_matches(response[:4], 5)
    assert not ram_matches(response.replace(bytes.fromhex('0400311001'),
                                            bytes.fromhex('0400311000')), 5)


def test_sig_tracking_and_usage():
    import pytest
    data = struct.pack('<IBBxx', 1234, 0, 4)
    for gnss, code, quality, flags in [(0, 0, 5, 0x109), (0, 6, 4, 32),
                                       (2, 3, 7, 16), (3, 7, 2, 0)]:
        data += struct.pack('<4Bh4BH4x', gnss, 11, code, 0, -12, 39, quality, 0, 8, flags)
    m = msg.sig(data, Header())
    assert m.sig_data[0].pr_res == -12
    assert m.sig_data[0].sig_flags.do_corr_used
    assert m.sig_data[1].sig_flags.do_used
    summary = msg.signal_summary(m)
    assert 'L1 tracked(1) [GPS-11/L1CA] range-used(1) [GPS-11/L1CA]' in summary
    assert 'L5 tracked(2) [GPS-11/L5I, Galileo-11/E5aI] range-used(1) [Galileo-11/E5aI]' in summary
    assert 'BeiDou' not in summary
    with pytest.raises(ValueError):
        msg.sig(data[:-1], Header())


def test_gps_l5_health_override():
    from ublox_f10n_node.protocol import read_ram, ram_matches
    key = bytes.fromhex('01003210')
    assert key in read_ram(5)
    for enabled in (True, False):
        command = configure(5, enabled)
        assert command[6:10] == bytes([0, 1, 0, 0])
        assert key + bytes([enabled]) in command[10:-2]
        reply = bytes([1, 0, 0, 0]) + command[10:-2]
        assert ram_matches(reply, 5, enabled)
        assert not ram_matches(reply, 5, not enabled)
    assert configure(5) == configure(5, True)


def test_covariance():
    import pytest
    data = struct.pack('<IBBB9x12f', 200, 0, 1, 0, 4, 1, -2, 9, 3, 16, *range(6))
    c = msg.cov(data, Header())
    assert c.pos_cor_valid and not c.vel_cor_valid and c.vel_cov_dd == 5
    p = msg.pvt(bytes(92), Header())
    p.itow = 200
    p.h_acc = 3000
    p.gps_fix.fix_type = 3
    p.gnss_fix_ok = True
    for first, second in [(p, c), (c, p)]:
        buf = msg.FixBuffer()
        buf.add(first, 0)
        assert not list(buf.ready(0))
        buf.add(second, 0.1)
        f, = buf.ready(0.1)
        assert f.position_covariance_type == 3
        assert list(f.position_covariance) == [9, 1, -3, 1, 4, 2, -3, 2, 16]
        assert not list(buf.ready(1))
    c.pos_cor_valid = False
    assert msg.fix(p, c).position_covariance_type == 1
    assert msg.fix(p, c).position_covariance[0] == 4.5
    c.pos_cor_valid = True
    c.itow = 400
    buf.add(p, 1)
    buf.add(c, 1.1)
    assert not list(buf.ready(1.2))
    f, = buf.ready(1.5)
    assert f.position_covariance[0] == f.position_covariance[4] == 4.5
    assert f.position_covariance_type == 1
    p.itow = 400
    buf.add(p, 1.6)
    f, = buf.ready(1.6)
    assert f.position_covariance_type == 3
    p.gnss_fix_ok = False
    assert msg.fix(p, c).position_covariance_type == 0
    with pytest.raises(ValueError):
        msg.cov(data[:-1], Header())
