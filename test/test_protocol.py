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


def test_horizontal_covariance():
    import pytest
    p = msg.pvt(bytes(92), Header())
    p.gps_fix.fix_type = 3
    p.gnss_fix_ok = True
    # Horizontal eigenvalues 1 and 5, with nonzero Up cross-covariances.
    c = msg.cov(struct.pack('<IBBB9x12f', 0, 0, 1, 1, 3, 2, -1, 3, 1, 9,
                            *range(6)), Header())
    original = [3, 2, -1, 2, 3, 1, -1, 1, 9]
    for policy in (msg.HorizontalCovariance(), msg.HorizontalCovariance(floor=0.5)):
        f = msg.fix(p, c)
        policy.apply(f)
        assert list(f.position_covariance) == original
        assert f.position_covariance_type == 3
    for multiplier, floor, diag, cross in [(1, 3, 4, 1), (2, 0, 6, 4),
                                           (2, 3, 6.5, 3.5), (1, 6, 6, 0)]:
        f = msg.fix(p, c)
        msg.HorizontalCovariance(multiplier, floor).apply(f)
        assert list(f.position_covariance) == pytest.approx(
            [diag, cross, -1, cross, diag, 1, -1, 1, 9])
        assert f.position_covariance_type == 1
        assert msg.position_enu(c) == original


def test_horizontal_fallback_and_unknown():
    p = msg.pvt(bytes(92), Header())
    policy = msg.HorizontalCovariance(2.0, 3.0)
    for valid, kind in [(False, 3), (True, 2)]:
        p.gnss_fix_ok = valid
        p.gps_fix.fix_type = kind
        f = msg.fix(p)
        policy.apply(f)
        assert f.position_covariance_type == 0
        assert not any(f.position_covariance)
    p.gps_fix.fix_type = 3
    p.v_acc = 5000
    for p.h_acc, expected in [(1000, 3), (3000, 9)]:
        f = msg.fix(p)
        policy.apply(f)
        assert list(f.position_covariance) == [expected, 0, 0, 0, expected, 0, 0, 0, 25]
        assert f.position_covariance_type == 1


def test_invalid_horizontal_settings():
    import pytest
    for value in (math.nan, math.inf, -1.0):
        with pytest.raises(ValueError):
            msg.HorizontalCovariance(floor=value)
    for value in (math.nan, math.inf, 0.5, 0.0, -1.0):
        with pytest.raises(ValueError):
            msg.HorizontalCovariance(multiplier=value)


def test_node_covariance_publication():
    """Exercise parameter declaration, NAV-COV and timeout fallback without hardware."""
    from unittest.mock import Mock, patch
    import rclpy
    from ublox_f10n_node.f10n import F10N

    for extra, expected in [
            ([], [(3, [2, 1, 8]), (1, [0.5, 0.5, 25])]),
            (['-p', 'horizontal_covariance_floor:=3.0'], [(1, [3, 3, 8]), (1, [3, 3, 25])]),
            (['-p', 'horizontal_covariance_multiplier:=2.0'], [(1, [4, 2, 8]), (1, [1, 1, 25])])]:
        rclpy.init(args=['--ros-args', '-r', '__ns:=/f10n_test', *extra])
        try:
            node = F10N()
            try:
                node.fix_pub = Mock()
                raw = Mock()
                node.outputs[0x36] = (msg.cov, raw)
                stream = packet(5, 1, bytes([6, 138]))
                for epoch in (0, 200):
                    data = bytearray(92)
                    struct.pack_into('<I16xBB18xII', data, 0, epoch, 3, 1, 1000, 5000)
                    stream += packet(1, 7, data)
                stream += packet(1, 54, struct.pack(
                    '<IBBB9x12f', 0, 0, 1, 1, 1, 0, 0, 2, 0, 8, *range(6)))
                with patch('ublox_f10n_node.f10n.Serial') as serial, \
                        patch('ublox_f10n_node.f10n.monotonic', side_effect=[0, 0.5]):
                    serial.return_value.read.side_effect = [stream, b'']
                    node.tick()
                    node.tick()
                fixes = [call.args[0] for call in node.fix_pub.publish.call_args_list]
                assert [(f.position_covariance_type, list(f.position_covariance[::4]))
                        for f in fixes] == expected
                cov = raw.publish.call_args.args[0]
                assert (cov.pos_cov_ee, cov.pos_cov_nn) == (2, 1)
            finally:
                node.close()
                node.destroy_node()
        finally:
            rclpy.shutdown()
