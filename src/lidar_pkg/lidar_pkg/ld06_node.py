#!/usr/bin/python3
"""从 LD06 串口读取完整一圈，在 ROS 2 的 /scan 上发布。"""
import math
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan
import serial


def crc8(data):
    """按 LD06 协议计算校验值，丢弃损坏的包。"""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            high = crc & 0x80
            crc = (crc << 1) & 0xff
            if high:
                crc ^= 0x4d
    return crc


def read_points(buffer):
    """一个包 47 字节，包含 12 个测距点。半包留到下一次读取。"""
    while len(buffer) >= 47:
        start = buffer.find(b'\x54\x2c')
        if start == -1:
            del buffer[:-1]  # 末尾可能是下一个包的第一个字节
            return
        del buffer[:start]
        if len(buffer) < 47:
            return
        if crc8(buffer[:46]) != buffer[46]:
            del buffer[0]
            continue

        packet = buffer[:47]
        del buffer[:47]
        # 角度单位为 0.01 度，取模处理 359° 到 0° 的跨越。
        first = struct.unpack_from('<H', packet, 4)[0]
        last = struct.unpack_from('<H', packet, 42)[0]
        step = (last - first) % 36000 / 11
        for i in range(12):
            mm, intensity = struct.unpack_from('<HB', packet, 6 + 3*i)
            angle = ((first + i*step) % 36000) / 100
            yield angle, mm / 1000, intensity


def make_scan(points, stamp, period):
    """把顺时针采集的点排列成 ROS 逆时针等角度数组。"""
    msg = LaserScan()
    msg.header.frame_id = 'base_laser'
    msg.header.stamp = stamp
    msg.scan_time = period
    # 重排后不再按采集时间递增，不推算逐点时间。
    msg.time_increment = 0.0
    msg.range_min = 0.02
    msg.range_max = 25.0
    count = 500  # 固定每圈 500 个角度格，防止串口丢包改变角度分辨率
    msg.angle_min = 0.0
    msg.angle_increment = math.tau / count
    msg.angle_max = (count - 1) * msg.angle_increment
    ranges = [math.nan] * count
    intensities = [0.0] * count
    for angle, distance, strength in points:
        if not msg.range_min <= distance <= msg.range_max:
            continue
        index = round(-angle * count / 360) % count
        # 同一方向有多个回波时，保留较近的点及其强度。
        if math.isnan(ranges[index]) or distance < ranges[index]:
            ranges[index] = distance
            intensities[index] = float(strength)
    msg.ranges = ranges
    msg.intensities = intensities
    return msg


class LD06(Node):
    def __init__(self):
        super().__init__('ld06')
        self.port = self.declare_parameter('port', '/dev/ttyUSB0').value
        self.publisher = self.create_publisher(LaserScan, '/scan', 10)

    def run(self):
        buffer = bytearray()
        points = []
        previous = 0
        start = None
        last_scan = time.monotonic()
        with serial.Serial(self.port, 230400, timeout=0.05, exclusive=True) as device:
            self.get_logger().info(f'读取 {self.port}，发布 /scan')
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0)
                buffer.extend(device.read(235))
                for angle, distance, strength in read_points(buffer):
                    # 角度从接近 360° 回到 0°，表示进入下一圈。
                    if previous - angle > 180:
                        now = self.get_clock().now()
                        if start is not None and points:
                            period = (now - start).nanoseconds / 1e9
                            if 0 < period < 0.5 and rclpy.ok():
                                self.publisher.publish(make_scan(points, start.to_msg(), period))
                                last_scan = time.monotonic()
                        start = now
                        points = []
                    previous = angle
                    if start is not None:
                        points.append((angle, distance, strength))
                if time.monotonic() - last_scan > 4:
                    raise SystemExit('4 秒没有完整扫描，请检查 LD06 供电和串口连接。')


def main():
    rclpy.init()
    node = LD06()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except serial.SerialException as exc:
        raise SystemExit(f'串口错误：{exc}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
