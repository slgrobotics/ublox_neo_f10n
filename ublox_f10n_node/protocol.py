"""
Created by OpenAI GPT-6 (Codex) on 2026-12-31. This code was generated
by AI and likely has not been reviewed by a human.

Frame UART data and build RAM-only F10 SPG configuration commands.
"""
from struct import pack, unpack_from

SYNC = b'\xb5\x62'


def checksum(data):
    a = b = 0
    for byte in data:
        a = (a + byte) & 255
        b = (b + a) & 255
    return bytes((a, b))


def packet(cls, mid, payload):
    body = pack('<BBH', cls, mid, len(payload)) + payload
    return SYNC + body + checksum(body)


def frames(buf):
    """Consume complete UBX frames, retaining partial reads and skipping NMEA."""
    while len(buf) >= 2:
        start = buf.find(SYNC)
        if start < 0:
            del buf[:-1]
            return
        del buf[:start]
        if len(buf) < 6:
            return
        size = 8 + unpack_from('<H', buf, 4)[0]
        if size > 4096:
            del buf[0]
            continue
        if len(buf) < size:
            return
        if checksum(buf[2:size-2]) != buf[size-2:size]:
            del buf[0]
            continue
        frame = (buf[2], buf[3], bytes(buf[6:size-2]))
        del buf[:size]
        yield frame


def settings_for(hz, gps_l5_health_override=True):
    # UBX-23002975, CFG-VALSET v0, RAM layer. Explicitly restore default health checks when explicitly disabled.
    if hz not in (1, 2, 4, 5):
        raise ValueError('rate_hz must be 1, 2, 4 or 5 for integral ms and 1 Hz SAT')
    return {
        0x30210001: 1000 // hz, 0x30210002: 1,
        0x10320001: int(gps_l5_health_override),  # UBX-21038688, GPS L5 health
        0x10740001: 1, 0x10740002: 0,  # UART1 UBX on, NMEA off
        0x1031001f: 1, 0x10310001: 1, 0x10310004: 1,  # GPS L1/L5
        0x10310021: 1, 0x10310007: 1, 0x10310009: 1,  # Galileo E1/E5a
        0x10310022: 1, 0x1031000d: 0, 0x1031000f: 1, 0x10310028: 1,  # B1C/B2a
        0x20910007: 1, 0x20910039: 1,  # NAV-PVT, NAV-DOP
        0x20910084: 1,  # NAV-COV every navigation epoch
        0x2091001b: 1, 0x20910016: hz,  # NAV-STATUS, NAV-SAT
        0x20910346: hz,  # NAV-SIG at 1 Hz
    }


def width(key):
    # The driver uses logical, U1 and U2 configuration items only.
    return {1: 1, 2: 1, 3: 2}[key >> 28]


def configure(hz, gps_l5_health_override=True):
    items = (pack('<I', k) + v.to_bytes(width(k), 'little')
             for k, v in settings_for(hz, gps_l5_health_override).items())
    return packet(6, 0x8a, b'\x00\x01\x00\x00' + b''.join(items))


def read_ram(hz):
    keys = b''.join(pack('<I', k) for k in settings_for(hz))
    return packet(6, 0x8b, bytes(4) + keys)


def ram_matches(data, hz, gps_l5_health_override=True):
    """Check the complete VALGET v1 RAM response, independent of item order."""
    if data[:4] != b'\x01\x00\x00\x00':
        return False
    expected = settings_for(hz, gps_l5_health_override)
    pos = 4
    while pos + 4 <= len(data):
        key = unpack_from('<I', data, pos)[0]
        pos += 4
        if key not in expected:
            return False
        end = pos + width(key)
        if data[pos:end] != expected.pop(key).to_bytes(width(key), 'little'):
            return False
        pos = end
    return not expected and pos == len(data)
