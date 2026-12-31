"""
Created by OpenAI GPT-6 (Codex) on 2026-12-31. This code was generated
by AI and likely has not been reviewed by a human.

Decode F10 UBX navigation payloads into ROS messages.
"""
from dataclasses import dataclass
from math import isfinite, nan
from struct import unpack_from, iter_unpack

import numpy as np
from sensor_msgs.msg import NavSatFix, NavSatStatus
from ublox_ubx_msgs.msg import UBXNavCov, UBXNavSig, SigData
from ublox_ubx_msgs.msg import UBXNavPVT, UBXNavDOP, UBXNavStatus, UBXNavSat, SatInfo


def bits(obj, value, names, offset=0):
    for i, name in enumerate(names.split(), offset):
        if name != '-':
            setattr(obj, name, bool(value & (1 << i)))


def pvt(data, header):
    m = UBXNavPVT(header=header)
    (m.itow, m.year, m.month, m.day, m.hour, m.min, m.sec, valid, m.t_acc,
     m.nano, m.gps_fix.fix_type, flags, flags2, m.num_sv, m.lon, m.lat,
     m.height, m.hmsl, m.h_acc, m.v_acc, m.vel_n, m.vel_e, m.vel_d, m.g_speed,
     m.head_mot, m.s_acc, m.head_acc, m.p_dop, flags3, m.head_veh,
     m.mag_dec, m.mag_acc) = unpack_from('<IH6BIi4B4i2I5i2IHB5xihH', data)
    bits(m, valid, 'valid_date valid_time fully_resolved valid_mag')
    bits(m, flags, 'gnss_fix_ok diff_soln - - - head_veh_valid')
    bits(m, flags2, 'confirmed_avail confirmed_date confirmed_time', 5)
    m.psm.state = (flags >> 2) & 7
    m.carr_soln.status = flags >> 6
    m.invalid_llh = bool(flags3 & 1)
    return m


def cov(data, header):
    if len(data) != 64 or data[4] != 0:
        raise ValueError('Invalid NAV-COV layout')
    c = UBXNavCov(header=header)
    (c.itow, c.version, c.pos_cor_valid, c.vel_cor_valid,
     c.pos_cov_nn, c.pos_cov_ne, c.pos_cov_nd, c.pos_cov_ee, c.pos_cov_ed, c.pos_cov_dd,
     c.vel_cov_nn, c.vel_cov_ne, c.vel_cov_nd, c.vel_cov_ee, c.vel_cov_ed,
     c.vel_cov_dd) = unpack_from('<IB??9x12f', data)
    return c


def position_enu(c):
    # C_enu = R C_ned R^T, where R swaps N/E and negates Down.
    matrix = [c.pos_cov_ee, c.pos_cov_ne, -c.pos_cov_ed,
              c.pos_cov_ne, c.pos_cov_nn, -c.pos_cov_nd,
              -c.pos_cov_ed, -c.pos_cov_nd, c.pos_cov_dd]
    if c.pos_cor_valid and all(map(isfinite, matrix)) and min(matrix[::4]) > 0:
        return matrix
    return None


def fix(m, covariance=None):
    f = NavSatFix(header=m.header)
    f.status.service = (NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GALILEO |
                        NavSatStatus.SERVICE_COMPASS)
    if not m.gnss_fix_ok or m.invalid_llh or m.gps_fix.fix_type not in (2, 3, 4):
        f.status.status = NavSatStatus.STATUS_NO_FIX
        f.latitude = f.longitude = f.altitude = nan
        return f
    f.status.status = NavSatStatus.STATUS_FIX
    f.latitude, f.longitude = m.lat * 1e-7, m.lon * 1e-7
    f.altitude = nan if m.gps_fix.fix_type == 2 else m.height * 0.001
    if covariance is not None and covariance.itow == m.itow:
        matrix = position_enu(covariance)
        if matrix is not None:
            f.position_covariance = matrix
            f.position_covariance_type = NavSatFix.COVARIANCE_TYPE_KNOWN
            return f
    if m.gps_fix.fix_type != 2:
        # Assume equal East and North variances whose sum is hAcc squared.
        f.position_covariance[0] = f.position_covariance[4] = (m.h_acc * 0.001)**2 / 2.0
        f.position_covariance[8] = (m.v_acc * 0.001)**2
        f.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
    return f


@dataclass(frozen=True)
class HorizontalCovariance:
    """Inflate the horizontal block of a completed NavSatFix in place."""

    multiplier: float = 1.0
    floor: float = 0.0

    def __post_init__(self):
        if not isfinite(self.multiplier) or self.multiplier < 1.0:
            raise ValueError('horizontal_covariance_multiplier must be finite and >= 1')
        if not isfinite(self.floor) or self.floor < 0.0:
            raise ValueError('horizontal_covariance_floor must be finite and >= 0')

    def apply(self, fix):
        if (fix.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN or
                (self.multiplier == 1.0 and self.floor == 0.0)):
            return
        c = fix.position_covariance
        horizontal = np.array([[c[0], c[1]], [c[3], c[4]]]) * self.multiplier
        if self.floor > 0:
            # Adding variance along the principal axes preserves cross-covariances
            # with Up and avoids shrinking the larger horizontal variance.
            values, axes = np.linalg.eigh(horizontal)
            if values[0] < self.floor:
                if values[1] <= self.floor:
                    horizontal = np.eye(2) * self.floor
                else:
                    horizontal += (self.floor - values[0]) * np.outer(axes[:, 0], axes[:, 0])
            elif self.multiplier == 1.0:
                return
        c[0], c[4] = float(horizontal[0, 0]), float(horizontal[1, 1])
        c[1] = c[3] = float(horizontal[0, 1])
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED


def dop(data, header):
    m = UBXNavDOP(header=header)
    (m.itow, m.g_dop, m.p_dop, m.t_dop, m.v_dop, m.h_dop,
     m.n_dop, m.e_dop) = unpack_from('<I7H', data)
    return m


def status(data, header):
    m = UBXNavStatus(header=header)
    (m.itow, m.gps_fix.fix_type, flags, stat, flags2,
     m.ttff, m.msss) = unpack_from('<I4BII', data)
    bits(m, flags, 'gps_fix_ok diff_soln wkn_set tow_set')
    bits(m, stat, 'diff_corr carr_soln_valid')
    m.map_matching.status = stat >> 6
    m.psm.state = flags2 & 3
    m.spoof_det.state = (flags2 >> 3) & 3
    m.carr_soln.status = flags2 >> 6
    return m


def sat(data, header):
    m = UBXNavSat(header=header)
    m.itow, m.version, m.num_svs = unpack_from('<IBB', data)
    if len(data) != 8 + 12 * m.num_svs or m.version != 1:
        raise ValueError('Invalid NAV-SAT layout')
    for row in iter_unpack('<BBBbhhI', data[8:]):
        s = SatInfo()
        s.gnss_id, s.sv_id, s.cno, s.elev, s.azim, s.pr_res, flags = row
        s.flags.quality_ind = flags & 7
        s.flags.health = (flags >> 4) & 3
        s.flags.orbit_source = (flags >> 8) & 7
        bits(s.flags, flags, 'sv_used - - diff_corr smoothed', 3)
        bits(s.flags, flags, 'eph_avail alm_avail ano_avail aop_avail - '
             'sbas_corr_used rtcm_corr_used slas_corr_used spartn_corr_used '
             'pr_corr_used cr_corr_used do_corr_used', 11)
        m.sv_info.append(s)
    return m


def sig(data, header):
    m = UBXNavSig(header=header)
    m.itow, m.version, m.num_sigs = unpack_from('<IBB', data)
    if len(data) != 8 + 16 * m.num_sigs or m.version != 0:
        raise ValueError('Invalid NAV-SIG layout')
    m.reserved_0 = list(data[6:8])
    for row in iter_unpack('<4Bh4BH4x', data[8:]):
        s = SigData()
        (s.gnss_id, s.sv_id, s.sig_id, s.freq_id, s.pr_res, s.cno,
         s.quality_ind, s.corr_source, s.iono_model, flags) = row
        s.sig_flags.health = flags & 3
        bits(s.sig_flags, flags, 'pr_smoothed pr_used cr_used do_used '
             'pr_corr_used cr_corr_used do_corr_used', 2)
        m.sig_data.append(s)
    return m


# UBX-23002975, Signal Identifiers. Group by carrier frequency.
SIGNALS = {
    0: ('GPS', {0: 'L1CA', 6: 'L5I', 7: 'L5Q'}),
    1: ('SBAS', {0: 'L1CA'}),
    2: ('Galileo', {0: 'E1C', 1: 'E1B', 3: 'E5aI', 4: 'E5aQ'}),
    3: ('BeiDou', {5: 'B1Cp', 6: 'B1Cd', 7: 'B2ap', 8: 'B2ad'}),
    5: ('QZSS', {0: 'L1CA', 1: 'L1S', 8: 'L5I', 9: 'L5Q'}),
}


def signal_summary(m):
    groups = {'L1': [], 'L5': [], 'Other': []}
    for s in m.sig_data:
        system, codes = SIGNALS.get(s.gnss_id, (f'GNSS{s.gnss_id}', {}))
        code = codes.get(s.sig_id, f'SIG{s.sig_id}')
        band = 'Other'
        if code.startswith(('L1', 'E1', 'B1C')):
            band = 'L1'
        elif code.startswith(('L5', 'E5a', 'B2a')):
            band = 'L5'
        flags = s.sig_flags
        locked = 4 <= s.quality_ind <= 7
        used = flags.pr_used or flags.cr_used
        groups[band].append((f'{system}-{s.sv_id:02}/{code}', locked, used))
    parts = [f'iTOW={m.itow} ms']
    for band, rows in groups.items():
        if band == 'Other' and not rows:
            continue
        tracked = [name for name, lock, _ in rows if lock]
        used = [name for name, _, use in rows if use]
        parts.append(f'{band} tracked({len(tracked)}) [{", ".join(tracked)}] '
                     f'range-used({len(used)}) [{", ".join(used)}]')
    return ' | '.join(parts)


class FixBuffer:
    """Match either arrival order by iTOW and emit one fix per PVT in order."""

    def __init__(self):
        self.positions = {}
        self.covariances = {}

    def add(self, message, now):
        if isinstance(message, UBXNavCov):
            self.covariances[message.itow] = (message, now)
        else:
            self.positions[message.itow] = (message, now)

    def ready(self, now):
        for epoch, (_, received) in list(self.covariances.items()):
            if now - received > 1.0:
                del self.covariances[epoch]
        for epoch, (position, received) in list(self.positions.items()):
            if epoch not in self.covariances and now - received < 0.4:
                break
            del self.positions[epoch]
            covariance, _ = self.covariances.pop(epoch, (None, None))
            yield fix(position, covariance)
