#!/usr/bin/env python3
"""Records an Ouster lidar and its built-in IMU to a ROS 1 bag, without ROS.

    python ouster_record.py 192.168.102.1 walk.bag                  until Ctrl+C
    python ouster_record.py 192.168.102.1 walk.bag --seconds 60
    python ouster_record.py 192.168.102.1 walk.bag --send-here      first tells the sensor to send to this computer

The bag has /ouster/points and /ouster/imu, as from Ouster's ROS driver with points in the frame os_lidar.
Needs numpy and rosbags.
"""
import argparse
import json
import os
import socket
import struct
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

import numpy as np
from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore

G = 9.80665
LIDAR, IMU = 0, 1
PACKET = struct.Struct("<qBI")  # in the raw file: received at, kind, size
POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("t", "<u4"), ("ring", "<u2")])


class Problem(Exception):
    pass


class Sensor:
    """The sensor's HTTP interface, firmware 2.1 and later."""

    def __init__(self, address):
        self.address = address
        try:
            self.ip = socket.gethostbyname(address.split(":")[0])
        except OSError as e:
            raise Problem(f"cannot find {address}: {e}") from e

    def get(self, path):
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        try:
            with opener.open(f"http://{self.address}/api/v1/{path}", timeout=10) as r:
                return json.load(r)
        except (OSError, ValueError) as e:
            raise Problem(f"no answer from an Ouster sensor at {self.address}: {e}") from e

    def config(self):
        return self.get("sensor/config")

    def own_address(self):
        """This computer's address on the way to the sensor."""
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect((self.ip, 9))
            return s.getsockname()[0]

    def send_to(self, address):
        """Until the sensor loses power: the change is not saved in it."""
        self.get("sensor/cmd/set_config_param?args=" + urllib.parse.quote(f"udp_dest {address}"))
        self.get("sensor/cmd/reinitialize")
        for _ in range(30):
            time.sleep(1)
            if self.get("sensor/metadata/sensor_info").get("status") == "RUNNING":
                return
        raise Problem("the sensor did not start again within 30 s")


class Decoder:
    """Legacy packets to scans, with points along the lidar's axes in meters."""

    def __init__(self, beams, form):
        if form["udp_profile_lidar"] != "LEGACY":
            raise Problem(f"the sensor sends {form['udp_profile_lidar']}; set udp_profile_lidar to LEGACY to record it")
        self.columns, self.rings = form["columns_per_frame"], form["pixels_per_column"]
        pixel = np.dtype([("range", "<u4"), ("reflectivity", "<u2"), ("signal", "<u2"), ("near_ir", "<u2"), ("", "<u2")])
        self.column = np.dtype(
            [("ts", "<u8"), ("m", "<u2"), ("frame", "<u2"), ("encoder", "<u4"), ("px", pixel, (self.rings,)), ("status", "<u4")])
        self.size = self.column.itemsize * form["columns_per_packet"]
        self.offset = beams["lidar_origin_to_beam_origin_mm"] / 1000
        up, side = np.radians(beams["beam_altitude_angles"]), np.radians(beams["beam_azimuth_angles"])
        self.turn = 2 * np.pi * (1 - np.arange(self.columns) / self.columns)
        self.x = np.cos(self.turn[:, None] - side) * np.cos(up)
        self.y = np.sin(self.turn[:, None] - side) * np.cos(up)
        self.z = np.sin(up)
        self.frame, self.parts = None, []

    def add(self, packet):
        """The scan that this packet ends, or None."""
        columns, done = np.frombuffer(packet, self.column), None
        for frame in dict.fromkeys(columns["frame"].tolist()):
            if frame != self.frame:
                done = self.finish() or done
                self.frame = frame
            self.parts.append(columns[columns["frame"] == frame])
        return done

    def finish(self):
        """(sensor time of its first column in ns, points, whether no column is missing), or None if most of it is."""
        if not self.parts:
            return None
        c = np.concatenate(self.parts)
        self.parts = []
        c = c[(c["status"] == 0xFFFFFFFF) & (c["m"] < self.columns)]
        if len(c) < self.columns // 2:
            return None
        m, r = c["m"].astype(int), (c["px"]["range"] & 0xFFFFF) / 1000.0
        p, d, start = np.zeros(r.shape, POINT), r - self.offset, int(c["ts"].min())
        p["x"] = d * self.x[m] + self.offset * np.cos(self.turn[m])[:, None]
        p["y"] = d * self.y[m] + self.offset * np.sin(self.turn[m])[:, None]
        p["z"] = d * self.z
        p["intensity"] = c["px"]["signal"]
        p["t"] = (c["ts"] - np.uint64(start))[:, None]
        p["ring"] = np.arange(self.rings)
        return start, p[r > 0], len(c) == self.columns


class Bag:
    def __init__(self, path):
        self.store = get_typestore(Stores.ROS1_NOETIC)
        self.bag, self.count = Writer(path), 0
        self.bag.open()
        t = self.store.types
        self.cloud, self.imu = t["sensor_msgs/msg/PointCloud2"], t["sensor_msgs/msg/Imu"]
        self.clouds = self.bag.add_connection("/ouster/points", self.cloud.__msgtype__, typestore=self.store)
        self.imus = self.bag.add_connection("/ouster/imu", self.imu.__msgtype__, typestore=self.store)
        kinds = {"<f4": 7, "<u4": 6, "<u2": 4}
        self.fields = [
            t["sensor_msgs/msg/PointField"](name=n, offset=POINT.fields[n][1], datatype=kinds[POINT.fields[n][0].str], count=1)
            for n in POINT.names
        ]

    def header(self, ns, frame):
        t, self.count = self.store.types, self.count + 1
        stamp = t["builtin_interfaces/msg/Time"](sec=int(ns // 10**9), nanosec=int(ns % 10**9))
        return t["std_msgs/msg/Header"](seq=self.count, stamp=stamp, frame_id=frame)

    def add_scan(self, ns, points):
        data = np.frombuffer(points.tobytes(), np.uint8)
        m = self.cloud(header=self.header(ns, "os_lidar"), height=1, width=len(points), fields=self.fields, is_bigendian=False,
                       point_step=POINT.itemsize, row_step=len(data), data=data, is_dense=True)
        # Written when the scan ended, as a driver does.
        end = ns + (int(points["t"].max()) if len(points) else 0)
        self.bag.write(self.clouds, end, self.store.serialize_ros1(m, self.cloud.__msgtype__))

    def add_imu(self, ns, acceleration, turning):
        t = self.store.types
        vector, unknown, no_orientation = t["geometry_msgs/msg/Vector3"], np.zeros(9), np.zeros(9)
        no_orientation[0] = -1
        m = self.imu(header=self.header(ns, "os_imu"), orientation=t["geometry_msgs/msg/Quaternion"](x=0.0, y=0.0, z=0.0, w=1.0),
                     orientation_covariance=no_orientation, angular_velocity=vector(*map(float, turning)),
                     angular_velocity_covariance=unknown, linear_acceleration=vector(*map(float, acceleration)),
                     linear_acceleration_covariance=unknown)
        self.bag.write(self.imus, ns, self.store.serialize_ros1(m, self.imu.__msgtype__))

    def close(self):
        self.bag.close()


def receive(ip, ports, sizes, raw, seconds, tell=print):
    """Writes the packets to the file `raw` as they come, until `seconds` have passed or Ctrl+C. Counts by kind."""
    stop, lock, counts, sockets = threading.Event(), threading.Lock(), [0, 0], []
    try:
        for port in ports:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sockets.append(s)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 32 << 20)
            s.settimeout(0.3)
            try:
                s.bind(("", port))
            except OSError as e:
                raise Problem(f"port {port} is in use, perhaps by another program that listens to the sensor: {e}") from e

        def listen(kind):
            while not stop.is_set():
                try:
                    data, sender = sockets[kind].recvfrom(65535)
                except (socket.timeout, ConnectionResetError):
                    continue
                if sender[0] == ip and len(data) == sizes[kind]:
                    with lock:
                        raw.write(PACKET.pack(time.time_ns(), kind, len(data)) + data)
                        counts[kind] += 1

        threads = [threading.Thread(target=listen, args=(k,), daemon=True) for k in (LIDAR, IMU)]
        for t in threads:
            t.start()
        begin, told = time.monotonic(), 0
        try:
            while seconds is None or time.monotonic() - begin < seconds:
                time.sleep(0.05)
                gone = time.monotonic() - begin
                if gone > 3 and not all(counts):
                    break  # nothing comes: say so now, not after a long walk
                if gone - told >= 5:
                    told = gone
                    tell(f"  {gone:.0f} s, {raw.tell() / 1e6:.0f} MB received")
        except KeyboardInterrupt:
            tell("stopping")
        stop.set()
        for t in threads:
            t.join()
        return counts, time.monotonic() - begin
    finally:
        stop.set()
        for s in sockets:
            s.close()


def convert(raw, decoder, path):
    """The packets in the file `raw` to a bag. Returns what is in it."""
    bag, shift = Bag(path), None
    n = dict(scans=0, whole=0, imu=0, longest_imu_gap=0.0)
    last = None

    def scan(s):
        if s:
            bag.add_scan(s[0] + shift, s[1])
            n["scans"] += 1
            n["whole"] += s[2]

    try:
        while len(head := raw.read(PACKET.size)) == PACKET.size:
            at, kind, size = PACKET.unpack(head)
            data = raw.read(size)
            if len(data) < size:
                break
            if kind == LIDAR:
                if shift is None:  # the sensor may count from when it was switched on: both kinds are moved to this computer's time
                    shift = at - int(np.frombuffer(data, decoder.column)["ts"][-1])
                scan(decoder.add(data))
            elif shift is not None:
                _, _, gyro_time, ax, ay, az, gx, gy, gz = struct.unpack("<QQQ6f", data)
                bag.add_imu(gyro_time + shift, np.array([ax, ay, az]) * G, np.radians([gx, gy, gz]))
                n["imu"] += 1
                n["longest_imu_gap"] = max(n["longest_imu_gap"], (gyro_time - last) * 1e-9 if last else 0)
                last = gyro_time
        scan(decoder.finish())
    finally:
        bag.close()
    return n


def record(address, out, seconds=None, send_here=False, tell=print):
    if os.path.exists(out):
        raise Problem(f"{out} exists already")
    sensor = Sensor(address)
    config, here = sensor.config(), sensor.own_address()
    if config["udp_dest"] != here:
        if not send_here:
            raise Problem(f"the sensor sends to {config['udp_dest']}, but this computer is {here}. With --send-here it sends here, "
                          "until it loses power; whatever used it before then gets nothing")
        tell(f"the sensor sent to {config['udp_dest']}; now to {here}, until it loses power")
        sensor.send_to(here)
        config = sensor.config()
    decoder = Decoder(sensor.get("sensor/metadata/beam_intrinsics"), sensor.get("sensor/metadata/lidar_data_format"))
    raw_path = out + ".raw"
    with open(raw_path, "xb") as raw:
        tell("recording" + ("; Ctrl+C ends it" if seconds is None else f" for {seconds:g} s") + ". Keep the sensor still for the first 3 seconds")
        counts, lasted = receive(sensor.ip, (config["udp_port_lidar"], config["udp_port_imu"]), (decoder.size, 48), raw, seconds, tell)
    if not all(counts):
        os.remove(raw_path)
        what = "nothing" if not any(counts) else "no IMU data" if counts[LIDAR] else "no scans"
        raise Problem(f"{what} arrived. Does a firewall on this computer block Python, or ports {config['udp_port_lidar']} and "
                      f"{config['udp_port_imu']}?")
    tell("writing the bag")
    with open(raw_path, "rb") as raw:
        n = convert(raw, decoder, out)
    os.remove(raw_path)  # only now: if writing the bag failed, the data is still there
    tell(f"{out}: {n['scans']} scans, {n['whole']} of them whole, and {n['imu']} IMU samples in {lasted:.0f} s, "
         f"{os.path.getsize(out) / 1e6:.0f} MB")
    if n["whole"] < n["scans"] - 2 or n["longest_imu_gap"] > 0.05:
        tell(f"warning: data was lost on the way. Longest gap in the IMU data: {n['longest_imu_gap']:.2f} s")
    return n


def main():
    p = argparse.ArgumentParser(description="Records an Ouster lidar and its IMU to a ROS 1 bag, without ROS.")
    p.add_argument("sensor", help="its address or name, such as os1-991900000000.local")
    p.add_argument("out", help="the .bag file to write")
    p.add_argument("--seconds", type=float, help="how long; without it, until Ctrl+C")
    p.add_argument("--send-here", action="store_true", help="tell the sensor to send to this computer, until it loses power")
    a = p.parse_args()
    try:
        record(a.sensor, a.out, a.seconds, a.send_here)
    except Problem as e:
        sys.exit(f"error: {e}")


if __name__ == "__main__":
    main()
