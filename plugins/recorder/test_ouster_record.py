"""python -m unittest plugins/recorder/test_ouster_record.py: a made-up sensor on this computer, with known points."""
import http.server
import json
import os
import socket
import struct
import tempfile
import threading
import time
import unittest

import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

import ouster_record as rec

UP, SIDE, RANGE = [10.0, 0.0, -10.0, -20.0], [3.0, 1.0, -1.0, -3.0], [4000, 5000, 0, 7000]  # degrees, mm; 0: nothing seen


class FakeSensor:
    """64 columns, 4 rings, 10 scans and 100 IMU samples a second; its clock starts at 5 s."""

    def __init__(self, dest="127.0.0.1", profile="LEGACY", silent=False):
        self.commands, self.dest, self.silent, self.off = [], dest, silent, threading.Event()
        ports = []
        for _ in range(2):
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.bind(("127.0.0.1", 0))
                ports.append(s.getsockname()[1])
        self.ports, fake = ports, self

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                path, _, query = self.path.partition("?")
                name, answer = path.rsplit("/", 1)[1], {}
                if name == "config":
                    answer = dict(udp_dest=fake.dest, udp_port_lidar=ports[0], udp_port_imu=ports[1])
                elif name == "beam_intrinsics":
                    answer = dict(beam_altitude_angles=UP, beam_azimuth_angles=SIDE, lidar_origin_to_beam_origin_mm=12.0)
                elif name == "lidar_data_format":
                    answer = dict(udp_profile_lidar=profile, columns_per_frame=64, pixels_per_column=4, columns_per_packet=16)
                elif name == "sensor_info":
                    answer = dict(status="RUNNING")
                else:
                    fake.commands.append(name + "?" + query)
                    if name == "set_config_param":
                        fake.dest = query.rsplit("%20", 1)[1]
                self.send_response(200)
                self.end_headers()
                self.wfile.write(json.dumps(answer).encode())

            def log_message(self, *_):
                pass

        self.http = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.address = f"127.0.0.1:{self.http.server_port}"
        self.threads = [threading.Thread(target=self.http.serve_forever, daemon=True), threading.Thread(target=self.send, daemon=True)]
        for t in self.threads:
            t.start()

    def send(self):
        s, begin, packet = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), time.monotonic(), 0
        while not self.off.wait(0.002):
            while not self.silent and packet * 0.025 < time.monotonic() - begin:
                ns = 5 * 10**9 + packet * 25 * 10**6
                data = b""
                for i in range(16):
                    m = packet % 4 * 16 + i
                    data += struct.pack("<QHHI", ns + i * 1562500, m, packet // 4 % 65536, 0)
                    data += b"".join(struct.pack("<IHHHH", r | 0xA00000, 1, 100 + k, 3, 0) for k, r in enumerate(RANGE))
                    data += struct.pack("<I", 0xFFFFFFFF)
                s.sendto(data, ("127.0.0.1", self.ports[0]))
                s.sendto(b"not from the lidar", ("127.0.0.1", self.ports[0]))
                for k in range(2 if packet % 2 else 3):  # 10 for each scan
                    t = ns + k * 10**7 + (5 * 10**6 if packet % 2 else 0)
                    s.sendto(struct.pack("<QQQ6f", t, t, t, 0, 0.5, 1, 90, 0, -180), ("127.0.0.1", self.ports[1]))
                packet += 1
        s.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.off.set()
        self.http.shutdown()
        self.http.server_close()


class Test(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.out = os.path.join(self.dir.name, "a.bag")
        self.said = []

    def tearDown(self):
        self.dir.cleanup()

    def record(self, sensor, **options):
        return rec.record(sensor.address, self.out, tell=self.said.append, **options)

    def refusal(self, sensor, **options):
        with self.assertRaises(rec.Problem) as e:
            self.record(sensor, **options)
        self.assertEqual(os.listdir(self.dir.name), [])
        return str(e.exception)

    def test_records_what_the_sensor_sees(self):
        with FakeSensor() as sensor:
            n = self.record(sensor, seconds=2)
            self.assertEqual(sensor.commands, [])  # nothing is changed in it
        self.assertGreaterEqual(n["scans"], 18)
        self.assertGreaterEqual(n["whole"], n["scans"] - 2)
        self.assertFalse(any("lost" in s for s in self.said), self.said)
        self.assertEqual(os.listdir(self.dir.name), ["a.bag"])
        store, scans, imu = get_typestore(Stores.ROS1_NOETIC), [], []
        with Reader(self.out) as bag:
            for c, at, data in bag.messages():
                (scans if c.topic == "/ouster/points" else imu).append((at, store.deserialize_ros1(data, c.msgtype)))
        self.assertEqual((len(scans), len(imu)), (n["scans"], n["imu"]))
        stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.assertLess(abs(stamp(scans[0][1]) - time.time()), 10)  # this computer's time
        np.testing.assert_allclose(np.diff([stamp(m) for _, m in scans[1:-1]]), 0.1, atol=1e-6)
        m = scans[2][1]
        self.assertEqual([f.name for f in m.fields], ["x", "y", "z", "intensity", "t", "ring"])
        p = np.frombuffer(m.data.tobytes(), rec.POINT)
        self.assertEqual(len(p), 64 * 3)  # the ring that saw nothing is left out
        self.assertEqual(sorted(set(p["ring"])), [0, 1, 3])
        self.assertEqual(p["t"].max(), 3 * 25_000_000 + 15 * 1_562_500)
        # As in Ouster's manual, for one point: ring 3, column 16, a quarter turn clockwise from x, 3 degrees back.
        q = p[(p["ring"] == 3) & (p["t"] == 25_000_000)][0]
        turn, side, up, r, n0 = 2 * np.pi * (1 - 16 / 64), np.radians(3.0), np.radians(-20.0), 7.0, 0.012
        want = [(r - n0) * np.cos(turn + side) * np.cos(up) + n0 * np.cos(turn),
                (r - n0) * np.sin(turn + side) * np.cos(up) + n0 * np.sin(turn), (r - n0) * np.sin(up)]
        np.testing.assert_allclose([q["x"], q["y"], q["z"]], want, atol=1e-5)
        self.assertLess(q["y"], -6)
        self.assertEqual(q["intensity"], 103)
        a, w = imu[5][1].linear_acceleration, imu[5][1].angular_velocity
        np.testing.assert_allclose([a.x, a.y, a.z, w.x, w.y, w.z], [0, 4.903325, 9.80665, np.pi / 2, 0, -np.pi], atol=1e-5)

    def test_changes_the_sensor_only_when_asked(self):
        with FakeSensor(dest="192.0.2.7") as sensor:
            self.assertIn("--send-here", self.refusal(sensor, seconds=1))
            self.assertEqual(sensor.commands, [])
            self.record(sensor, seconds=1, send_here=True)
            # Not save_config_params, which would make it last.
            self.assertEqual(sensor.commands, ["set_config_param?args=udp_dest%20127.0.0.1", "reinitialize?"])
        self.assertIn("192.0.2.7", self.said[0])

    def test_says_what_is_wrong(self):
        with FakeSensor(silent=True) as sensor:
            begin = time.monotonic()
            self.assertIn("nothing arrived", self.refusal(sensor, seconds=60))
            self.assertLess(time.monotonic() - begin, 10)
        with FakeSensor(profile="RNG19_RFL8_SIG16_NIR16") as sensor:
            self.assertIn("LEGACY", self.refusal(sensor, seconds=1))
            open(self.out, "w").close()
            with self.assertRaisesRegex(rec.Problem, "exists already"):
                self.record(sensor, seconds=1)


if __name__ == "__main__":
    unittest.main()
