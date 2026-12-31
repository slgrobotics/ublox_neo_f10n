"""
Created by OpenAI GPT-6 (Codex) on 2026-12-31. This code was generated
by AI and likely has not been reviewed by a human.

Stream UBX navigation data and reapply volatile settings on reconnect.

ros2 launch ublox_f10n_node f10n.launch.py
"""
import struct
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from serial import Serial
from std_msgs.msg import Header, String
from sensor_msgs.msg import NavSatFix

from . import messages as msg
from .protocol import configure, frames, ram_matches, read_ram


class F10N(Node):
    def __init__(self):
        super().__init__('ublox_f10n')
        self.port = self.declare_parameter('port', '/dev/ttyUSB0').value
        self.baud = self.declare_parameter('baud', 38400).value
        self.frame = self.declare_parameter('frame_id', 'gps').value
        hz = self.declare_parameter('rate_hz', 5).value
        self.hz = hz
        self.override = self.declare_parameter('gps_l5_health_override', True).value
        self.horizontal = msg.HorizontalCovariance(
            self.declare_parameter("horizontal_covariance_multiplier", 1.0).value,
            self.declare_parameter("horizontal_covariance_floor", 0.0).value)
        self.command = configure(hz, self.override)
        if self.override:
            self.get_logger().warning(
                'Evaluation mode uses GPS L1 health for GPS L5 until reset or reconfigured')
        self.interval = 1000 // hz
        self.get_logger().info(
            f'port={self.port} baud={self.baud} frame_id={self.frame} rate_hz={hz} '
            f'horizontal_covariance_multiplier={self.horizontal.multiplier} '
            f'horizontal_covariance_floor={self.horizontal.floor} m² '
            f'gps_l5_health_override={self.override} '
            'GPS L1/L5, Galileo E1/E5a, BeiDou B1C/B2a, COV every epoch, SAT and SIG 1 Hz, UBX only (RAM)')
        self.outputs = {
            mid: (decoder, self.create_publisher(cls, 'ubx_nav_' + decoder.__name__, 10))
            for mid, decoder, cls in [
                (7, msg.pvt, msg.UBXNavPVT), (4, msg.dop, msg.UBXNavDOP),
                (3, msg.status, msg.UBXNavStatus), (0x35, msg.sat, msg.UBXNavSat),
                (0x43, msg.sig, msg.UBXNavSig), (0x36, msg.cov, msg.UBXNavCov)]
        }
        self.fix_pub = self.create_publisher(NavSatFix, 'fix', 10)
        self.summary_pub = self.create_publisher(String, "ubx_nav_sig_summary", 10)
        self.link = None
        self.retry = 0
        self.buf = bytearray()
        self.create_timer(0.02, self.tick)

    def close(self):
        if self.link:
            self.link.close()
            self.link = None

    def tick(self):
        t = monotonic()
        if t < self.retry:
            return
        try:
            if self.link is None:
                self.link = Serial(self.port, self.baud, timeout=0, write_timeout=1,
                                   exclusive=True)
                self.buf.clear()
                self.fixes = msg.FixBuffer()
                self.cov_type = None
                self.link.write(self.command)
                self.deadline = t + 6
                self.confirmed = False
                self.read_attempts = 0
                self.ack_deadline = t + 3
                self.last_itow = None
            self.buf.extend(self.link.read(4096))
            for cls, mid, data in frames(self.buf):
                if cls == 5 and mid in (0, 1) and data == b'\x06\x8a':
                    if mid == 0:
                        raise OSError('Receiver rejected CFG-VALSET')
                    self.confirmed = True
                    self.get_logger().info('Receiver acknowledged CFG-VALSET')
                elif cls == 6 and mid == 0x8b and self.read_attempts and not self.confirmed:
                    if not ram_matches(data, self.hz, self.override):
                        raise OSError('CFG-VALGET RAM settings differ from requested configuration')
                    self.confirmed = True
                    self.get_logger().info('Verified receiver RAM settings via CFG-VALGET')
                elif cls == 1 and mid in self.outputs:
                    decoder, pub = self.outputs[mid]
                    header = Header(frame_id=self.frame, stamp=self.get_clock().now().to_msg())
                    try:
                        m = decoder(data, header)
                    except (struct.error, ValueError) as error:
                        self.get_logger().warning(str(error))
                        continue
                    pub.publish(m)
                    if mid == 0x43:
                        summary = msg.signal_summary(m)
                        self.summary_pub.publish(String(data=summary))
                        self.get_logger().info(summary, throttle_duration_sec=15.0)
                    if mid == 7:
                        if self.last_itow is None:
                            self.get_logger().info('Receiving NAV-PVT')
                        elif (m.itow - self.last_itow) % 604800000 != self.interval:
                            self.get_logger().warning(
                                f"Unexpected NAV-PVT interval, expected {self.interval} ms",
                                throttle_duration_sec=5.0)
                        self.last_itow = m.itow
                        self.deadline = t + 4
                    if mid in (7, 0x36):
                        self.fixes.add(m, t)
            for fix in self.fixes.ready(t):
                if self.cov_type != fix.position_covariance_type:
                    self.cov_type = fix.position_covariance_type
                    if self.cov_type == NavSatFix.COVARIANCE_TYPE_KNOWN:
                        self.get_logger().info('Using NAV-COV position covariance on /fix')
                    elif self.cov_type == NavSatFix.COVARIANCE_TYPE_APPROXIMATED:
                        self.get_logger().warning('Missing or invalid NAV-COV, using PVT accuracy')
                # Report the input source before marking adjusted fixes as approximated.
                self.horizontal.apply(fix)
                self.fix_pub.publish(fix)
            if not self.confirmed and t > self.ack_deadline:
                if self.read_attempts < 2:
                    self.link.write(read_ram(self.hz))
                    self.read_attempts += 1
                    self.ack_deadline = t + 1
                else:
                    self.get_logger().warning(
                        'No CFG-VALSET acknowledgement or CFG-VALGET reply. '
                        'Receiver configuration remains unverified')
                    self.ack_deadline = float('inf')
            if t > self.deadline:
                raise OSError('NAV-PVT timeout')
        except OSError as error:
            self.close()
            self.get_logger().error(f'{error}. Retrying in 3 seconds')
            self.retry = t + 3


def main():
    rclpy.init()
    node = F10N()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
