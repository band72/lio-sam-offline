#!/usr/bin/env python3
"""Run LIO-SAM-V2 under ROS 2 on a recorded bag and save its map, without RViz.

usage: run_lio_sam_v2.py WORKSPACE BAG PARAMS.yaml RUN_FOLDER [--rate R] [--domain N] [--seconds S]

Source /opt/ros/jazzy/setup.bash and WORKSPACE/install/setup.bash first. RUN_FOLDER must not exist.
HOME points to RUN_FOLDER during the run, because upstream's save service deletes and recreates
the folder it writes to, relative to HOME.
"""
import argparse
import json
import os
import signal
import subprocess
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("workspace", type=Path)
    parser.add_argument("bag", type=Path)
    parser.add_argument("params", type=Path)
    parser.add_argument("run", type=Path)
    parser.add_argument("--rate", default="0.4", help="playback speed; too fast loses scans (default 0.4)")
    parser.add_argument("--domain", default="42", help="ROS domain; use a different one per parallel run")
    parser.add_argument("--seconds", help="play only this much of the bag")
    args = parser.parse_args()
    run, install = args.run.resolve(), args.workspace.resolve() / "install/lio_sam"
    run.mkdir(parents=True)
    env = dict(os.environ, HOME=str(run), ROS_LOG_DIR=str(run / "roslog"), ROS_DOMAIN_ID=args.domain,
               ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", RCUTILS_COLORIZED_OUTPUT="0")
    started = []

    def start(name, *command):
        with open(run / f"{name}.log", "w") as log:
            process = subprocess.Popen(list(map(str, command)), env=env, stdout=log, stderr=subprocess.STDOUT,
                                       stdin=subprocess.DEVNULL, start_new_session=True)
        started.append((name, process))
        return process

    try:
        urdf = subprocess.check_output(["xacro", install / "share/lio_sam/config/robot.urdf.xacro"], env=env, text=True)
        (run / "robot.yaml").write_text("robot_state_publisher:\n  ros__parameters:\n    use_sim_time: true\n"
                                        f"    robot_description: {json.dumps(urdf)}\n")
        start("robot", "/opt/ros/jazzy/lib/robot_state_publisher/robot_state_publisher", "--ros-args", "--params-file", run / "robot.yaml")
        start("tf", "/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher", "--frame-id", "map", "--child-frame-id", "odom")
        for node in ("imuPreintegration", "imageProjection", "featureExtraction", "mapOptimization"):
            start(node, install / f"lib/lio_sam/lio_sam_{node}", "--ros-args", "--params-file", args.params.resolve(),
                  "-p", "use_sim_time:=true")
        time.sleep(5)
        duration = ["--playback-duration", args.seconds] if args.seconds else []
        played = start("play", "ros2", "bag", "play", args.bag.resolve(), "--clock", "--rate", args.rate, *duration).wait()

        log, size = run / "mapOptimization.log", -1
        while log.stat().st_size != size:  # until the mapper has been quiet for 10 s
            size = log.stat().st_size
            time.sleep(10)
        died = [name for name, p in started if name != "play" and p.poll() is not None]
        saved = subprocess.run(["ros2", "service", "call", "/lio_sam/save_map", "lio_sam/srv/SaveMap",
                                "{resolution: 0.0, destination: '/map'}"],
                               env=env, capture_output=True, text=True, timeout=120)
        ok = played == 0 and not died and "success=True" in saved.stdout
        print(f"{'ok' if ok else 'FAILED'}: playback exit {played}, nodes that died {died}, "
              f"scans mapped {log.read_text(errors='ignore').count('before:')}, map in {run / 'map'}")
        return 0 if ok else 1
    finally:
        for _, p in started:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
        for _, p in started:
            try:
                p.wait(8)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()


if __name__ == "__main__":
    raise SystemExit(main())
