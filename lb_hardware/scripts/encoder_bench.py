#!/usr/bin/env python3
"""Publish one SPARK encoder through the local REV Hardware Client 2 service."""
import base64
import json
import math
import os
import signal
import socket
import struct
import threading
import time
import urllib.request
import uuid

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class StatusStream:
    """Read the RHC2 1.5.0 local status websocket; no motor commands are sent."""

    def __init__(self, host, port, device_id):
        self.sock = None
        root = f'http://{host}:{port}'
        with urllib.request.urlopen(root + '/v1/canbridge/bus/all', timeout=2) as response:
            buses = json.load(response)
        matches = []
        for bus in buses:
            with urllib.request.urlopen(f'{root}/v1/bus/{bus}/rev/devices', timeout=2) as response:
                matches.extend((bus, d) for d in json.load(response)
                               if d.get('type') == 'SPARK_MAX' and d.get('id') == device_id)
        if len(matches) != 1:
            raise RuntimeError(f'Expected one SPARK MAX with ID {device_id}; found {len(matches)}')
        descriptor, device = matches[0]
        self.device_uuid = device['uuid']
        self.sock = socket.create_connection((host, port), timeout=2)
        try:
            key = base64.b64encode(os.urandom(16)).decode('ascii')
            request = (f'GET /v1/ws/status HTTP/1.1\r\nHost: {host}:{port}\r\n'
                       'Upgrade: websocket\r\nConnection: Upgrade\r\n'
                       f'Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n')
            self.sock.sendall(request.encode('ascii'))
            response = b''
            while not response.endswith(b'\r\n\r\n') and len(response) < 8192:
                part = self.sock.recv(1)
                if not part:
                    raise ConnectionError('Websocket closed during handshake')
                response += part
            if not response.startswith(b'HTTP/1.1 101 '):
                raise ConnectionError('REV client refused websocket connection')
            self._send({'key': 'lunabotics-' + str(uuid.uuid4())})
            self._send({'states': [{'descriptor': descriptor, 'uuid': self.device_uuid,
                                    'index': 2, 'enabled': True}]})
        except Exception:
            self.close()
            raise

    def _send(self, value):
        payload = json.dumps(value).encode()
        mask = os.urandom(4)
        size = len(payload)
        header = bytes((0x81, 0x80 | size)) if size < 126 else bytes((0x81, 0xfe)) + struct.pack('!H', size)
        self.sock.sendall(header + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(payload)))

    def _read_exact(self, size):
        data = bytearray()
        while len(data) < size:
            part = self.sock.recv(size - len(data))
            if not part:
                raise ConnectionError('REV telemetry disconnected')
            data.extend(part)
        return bytes(data)

    def read(self):
        header = self._read_exact(2)
        opcode = header[0] & 15
        size = header[1] & 127
        if header[1] & 128 or not header[0] & 128:
            raise ValueError('Unexpected websocket frame')
        if size == 126:
            size = struct.unpack('!H', self._read_exact(2))[0]
        elif size == 127:
            size = struct.unpack('!Q', self._read_exact(8))[0]
        if size > 65536:
            raise ValueError('Oversized websocket frame')
        payload = self._read_exact(size)
        if opcode != 1:
            raise ConnectionError(f'Unexpected websocket opcode {opcode}')
        packet = json.loads(payload)
        if packet.get('uuid') != self.device_uuid:
            return None
        status = packet.get('data', {}).get('status2')
        if not status:
            return None
        position = float(status['primaryEncoderPosition'])
        velocity = float(status['primaryEncoderVelocity'])
        if not math.isfinite(position) or not math.isfinite(velocity):
            raise ValueError('Invalid encoder values')
        return position * 2 * math.pi, velocity * 2 * math.pi / 60

    def close(self):
        if self.sock:
            self.sock.close()
            self.sock = None


class LatestSample:
    """Keep at most one unread sample so slow consumers never build a backlog."""

    def __init__(self):
        self.lock = threading.Lock()
        self.sample = None

    def put(self, values, stamp):
        with self.lock:
            self.sample = (values, stamp, time.monotonic())

    def clear(self):
        with self.lock:
            self.sample = None

    def take(self):
        with self.lock:
            sample, self.sample = self.sample, None
        if sample is None or time.monotonic() - sample[2] > 0.5:
            return None
        return sample[0], sample[1]


class EncoderBench(Node):
    def __init__(self):
        super().__init__('encoder_bench')
        self.declare_parameter('device_id', 1)
        self.declare_parameter('client_port', 52714)
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.samples = LatestSample()
        self.stopping = threading.Event()
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.timer = self.create_timer(0.05, self.publish_latest)

    def read_loop(self):
        while not self.stopping.is_set():
            stream = None
            try:
                stream = StatusStream('127.0.0.1', self.get_parameter('client_port').value,
                                      self.get_parameter('device_id').value)
                stream.sock.settimeout(0.5)
                self.get_logger().info('Connected to REV client encoder telemetry')
                while not self.stopping.is_set():
                    values = stream.read()
                    if values is not None:
                        self.samples.put(values, self.get_clock().now().to_msg())
            except Exception as exc:
                self.samples.clear()
                if not self.stopping.is_set():
                    self.get_logger().error(f'Encoder unavailable: {exc}; retrying')
                    self.stopping.wait(3)
            finally:
                if stream is not None:
                    stream.close()

    def publish_latest(self):
        sample = self.samples.take()
        if sample is not None:
            values, stamp = sample
            msg = JointState()
            msg.header.stamp = stamp
            msg.name = ['motor_test_0']
            msg.position = [values[0]]
            msg.velocity = [values[1]]
            self.pub.publish(msg)

    def destroy_node(self):
        self.stopping.set()
        self.reader.join()
        super().destroy_node()


def main():
    rclpy.init()
    node = EncoderBench()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
