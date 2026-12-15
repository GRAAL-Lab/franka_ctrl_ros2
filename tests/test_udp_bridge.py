#!/usr/bin/env python3
"""Exercise real bridge sockets against a fake controller, without a robot or /clock."""

import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from fer_msgs.msg import ControlData, StateData
from fer_msgs.srv import ControlCommand


def packet(session, sequence, kind=2, values=None):
    values = values if values is not None else [0.1] * (6 if kind == 3 else 7)
    return struct.pack('<IHHQQ', 0x55524546, 1, kind, session, sequence) + struct.pack(
        '<' + 'd' * len(values), *values)


def free_port(kind):
    with socket.socket(socket.AF_INET, kind) as probe:
        probe.bind(('127.0.0.1', 0))
        return probe.getsockname()[1]


class UdpBridgeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = Node('fake_controller', namespace=f'/udp_test_{os.getpid()}')
        self.requests = []
        self.reject_reference = False
        self.service = self.node.create_service(ControlCommand, 'srv/control_command', self.command)
        self.state = StateData()
        self.state.connected = self.state.control_active = True
        self.state.tool_pose.orientation.w = 1.0
        self.control = ControlData()
        self.control.ctrl_state = 'idle'
        self.state_pub = self.node.create_publisher(StateData, 'state/state_data', qos_profile_sensor_data)
        self.control_pub = self.node.create_publisher(ControlData, 'ctrl/ctrl_data', 1)
        self.timer = self.node.create_timer(0.01, self.publish)
        self.port = free_port(socket.SOCK_STREAM)
        self.udp_port = free_port(socket.SOCK_DGRAM)
        self.log = tempfile.TemporaryFile(mode='w+')
        self.process = subprocess.Popen([
            'ros2', 'run', 'fer_tcp_bridge', 'tcp_bridge_node', '--ros-args',
            '-r', f'__ns:={self.node.get_namespace()}', '-p', f'port:={self.port}',
            '-p', f'udp_port:={self.udp_port}', '-p', 'udp_timeout:=0.25',
            '-p', 'isSim:=true',  # No /clock publisher: ownership/watchdogs must still work.
        ], stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        self.tcp = None
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.input = bytearray()
        self.statuses = []
        self.addCleanup(self.cleanup)
        self.until(self.connect, timeout=10.0)
        self.until(lambda: self.state_pub.get_subscription_count() > 0
                   and self.control_pub.get_subscription_count() > 0)
        self.pump(0.1)

    def cleanup(self):
        if self.tcp:
            self.tcp.close()
        self.udp.close()
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(self.process.pid, signal.SIGKILL)
            self.process.wait(timeout=3)
        self.log.close()
        self.node.destroy_node()

    def publish(self):
        self.state_pub.publish(self.state)
        self.control_pub.publish(self.control)

    def command(self, request, response):
        self.requests.append(request)
        response.success = not (self.reject_reference and request.command_type.startswith('move_'))
        response.res = 'accepted' if response.success else 'rejected reference'
        return response

    def connect(self):
        try:
            self.tcp = socket.create_connection(('127.0.0.1', self.port), timeout=0.05)
            self.tcp.setblocking(False)
            return True
        except OSError:
            return False

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.002)
        if self.process.poll() is not None:
            self.log.seek(0)
            self.fail('Bridge exited: ' + self.log.read())
        if self.tcp:
            try:
                self.input.extend(self.tcp.recv(65536))
            except BlockingIOError:
                pass
        while len(self.input) >= 12:
            _, kind, size = struct.unpack_from('<III', self.input)
            if len(self.input) < 12 + size:
                break
            payload = self.input[12:12 + size]
            del self.input[:12 + size]
            if kind == 6:
                self.statuses.append(struct.unpack('<QII', payload))

    def until(self, predicate, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.spin()
            if predicate():
                return
        self.log.seek(0)
        self.fail('Condition timed out: ' + self.log.read())

    def pump(self, seconds=0.06):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.spin()

    def tcp_command(self, kind, payload=b''):
        self.tcp.sendall(struct.pack('<III', 0, kind, len(payload)) + payload)

    def arm(self):
        self.statuses.clear()
        next_request = 0.0

        def armed():
            nonlocal next_request
            if any(state == 1 for _, state, _ in self.statuses):
                return True
            # DDS discovery can complete before the bridge has received its first feedback.
            now = time.monotonic()
            if now >= next_request:
                self.tcp_command(19)
                next_request = now + 0.1
            return False

        self.until(armed)
        token, _, port = next(status for status in self.statuses if status[1] == 1)
        self.assertNotEqual(token, 0)
        self.assertEqual(port, self.udp_port)
        return token

    def send(self, token, sequence, kind=2, values=None, sender=None):
        (sender or self.udp).sendto(packet(token, sequence, kind, values), ('127.0.0.1', self.udp_port))

    def references(self):
        return [request for request in self.requests if request.command_type.startswith('move_')]

    def test_gating_packet_validation_endpoint_pinning_and_tcp_arbitration(self):
        self.send(123, 0)
        self.pump()
        self.assertEqual(self.references(), [])
        token = self.arm()
        self.send(token + 1, 0)
        self.send(token, 0, values=[float('nan')] * 7)
        self.send(token, 0, values=[0.1] * 6)  # Wrong joint count.
        self.udp.sendto(packet(token, 0) + b'x' * 200, ('127.0.0.1', self.udp_port))
        self.pump()
        self.assertEqual(self.references(), [])
        self.send(token, 0)
        self.until(lambda: len(self.references()) == 1)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as intruder:
            self.send(token, 100, sender=intruder)
            self.send(token, 0)  # Duplicate.
            self.pump()
            self.assertEqual(len(self.references()), 1)
            self.send(token, 1, kind=1, values=[0.2] * 7)
            self.until(lambda: len(self.references()) == 2)
        self.assertEqual(self.references()[-1].command_type, 'move_joints_pos')
        self.send(token, 2, kind=3, values=[0.3, 0.0, 0.5, 0.0, 0.1, 0.0])
        self.until(lambda: len(self.references()) == 3)
        self.assertEqual(self.references()[-1].command_type, 'move_cartesian')
        self.assertEqual(list(self.references()[-1].target_position), [0.3, 0.0, 0.5])
        self.tcp_command(9, struct.pack('<7d', *([0.5] * 7)))  # TCP motion rejected while UDP owns arm.
        self.tcp_command(14)  # Gripper remains usable.
        self.until(lambda: any(request.command_type == 'gripper_move' for request in self.requests))
        self.assertEqual(len(self.references()), 3)
        self.statuses.clear()
        self.tcp_command(20)
        self.until(lambda: any(state == 0 for _, state, _ in self.statuses)
                   and any(request.command_type == 'stop' for request in self.requests))
        self.send(token, 3)
        self.pump()
        self.assertEqual(len(self.references()), 3)
        self.tcp_command(9, struct.pack('<7d', *([0.5] * 7)))
        self.until(lambda: len(self.references()) == 4)

    def test_watchdog_ignores_duplicates_and_requires_a_new_tcp_session(self):
        token = self.arm()
        self.send(token, 10)
        self.until(lambda: len(self.references()) == 1)
        self.statuses.clear()
        deadline = time.monotonic() + 0.4
        while time.monotonic() < deadline:
            self.send(token, 10)  # Ongoing stale traffic must not keep streaming enabled.
            self.pump(0.02)
        self.assertIn((0, 0, self.udp_port), self.statuses)
        self.assertEqual(self.requests[-1].command_type, 'stop')
        self.send(token, 11)
        self.pump()
        self.assertEqual(len(self.references()), 1)
        new_token = self.arm()
        self.assertNotEqual(token, new_token)
        self.send(token, 1000)
        self.send(new_token, 0)
        self.until(lambda: len(self.references()) == 2)

    def test_armed_watchdog_and_tcp_disconnect_work_with_paused_ros_time(self):
        self.arm()
        self.statuses.clear()
        self.until(lambda: (0, 0, self.udp_port) in self.statuses)
        self.until(lambda: self.requests and self.requests[-1].command_type == 'stop')
        self.pump()
        token = self.arm()
        self.send(token, 0)
        self.until(lambda: len(self.references()) == 1)
        stops = sum(request.command_type == 'stop' for request in self.requests)
        self.tcp.close()
        self.tcp = None
        self.until(lambda: sum(request.command_type == 'stop' for request in self.requests) > stops)
        self.send(token, 1)
        self.pump()
        self.assertEqual(len(self.references()), 1)

    def test_latest_reference_coalescing_controller_rejection_and_tcp_stop(self):
        token = self.arm()
        for sequence in range(100):
            self.send(token, sequence, values=[sequence / 1000.0] * 7)
        self.until(lambda: self.references() and self.references()[-1].joint_setpoint[0] == 0.099)
        self.assertLess(len(self.references()), 10)
        self.statuses.clear()
        self.reject_reference = True
        self.send(token, 100)
        self.until(lambda: (0, 0, self.udp_port) in self.statuses)
        self.until(lambda: self.requests[-1].command_type == 'stop')
        self.reject_reference = False
        self.pump()
        token = self.arm()
        self.send(token, 0)
        self.until(lambda: self.requests[-1].command_type == 'move_joints_vel')
        self.statuses.clear()
        self.tcp_command(0)
        self.until(lambda: (0, 0, self.udp_port) in self.statuses)
        self.until(lambda: self.requests[-1].command_type == 'stop')
        count = len(self.references())
        self.send(token, 1)
        self.pump()
        self.assertEqual(len(self.references()), count)

    def test_fault_and_feedback_loss_revoke_ownership(self):
        self.arm()
        self.statuses.clear()
        self.state.has_error = True
        self.until(lambda: (0, 0, self.udp_port) in self.statuses)
        self.until(lambda: self.requests and self.requests[-1].command_type == 'stop')
        self.state.has_error = False
        self.pump()
        token = self.arm()
        self.node.destroy_timer(self.timer)
        self.statuses.clear()
        deadline = time.monotonic() + 0.65
        sequence = 0
        while time.monotonic() < deadline:
            self.send(token, sequence)
            sequence += 1
            self.pump(0.01)
        self.assertIn((0, 0, self.udp_port), self.statuses)
        self.assertEqual(self.requests[-1].command_type, 'stop')

    def test_example_uses_separate_tcp_owner_and_udp_producer_processes(self):
        example = Path(__file__).resolve().parents[1] / 'fer_tcp_bridge/examples/udp_references.py'
        with tempfile.TemporaryDirectory() as directory:
            session_file = str(Path(directory) / 'session.json')
            producer = subprocess.Popen([
                sys.executable, str(example), 'send', '--session-file', session_file,
                '--type', 'joint-velocity', '--values', *(['0.0'] * 7), '--duration', '0.15',
            ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            # The example owns its own TCP connection, replacing this test's connection.
            self.tcp.close()
            self.tcp = None
            self.pump()
            owner = subprocess.Popen([
                sys.executable, str(example), 'control', '--session-file', session_file,
                '--tcp-port', str(self.port),
            ], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            try:
                self.until(lambda: owner.poll() is not None and producer.poll() is not None, timeout=5.0)
                owner_output = owner.communicate()[0]
                producer_output = producer.communicate()[0]
                self.assertEqual(owner.returncode, 0, owner_output)
                self.assertEqual(producer.returncode, 0, producer_output)
                self.assertIn('UDP streaming', owner_output)
                self.assertGreater(len(self.references()), 3)
                self.assertEqual(self.requests[-1].command_type, 'stop')
                self.assertFalse(Path(session_file).exists())
            finally:
                for process in (owner, producer):
                    if process.poll() is None:
                        process.terminate()
                    process.communicate(timeout=3.0)


if __name__ == '__main__':
    unittest.main(verbosity=2)
