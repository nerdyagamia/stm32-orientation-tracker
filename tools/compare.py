#!/usr/bin/env python3
"""Which sensor gives the steadier and truer yaw? Listens to both projects at once and measures.

    source /opt/ros/jazzy/setup.bash
    python3 tools/compare.py still --seconds 300      # both lie still: noise and drift
    python3 tools/compare.py turn                     # both turned together by known angles: how true they are

Fix both sensors to one piece of wood or plastic, pointing the same way, at least 10 cm apart and away from iron.
Calibrate both there first. With only one project running, its numbers alone are shown. --csv keeps the readings."""
import argparse
import csv
import math
import time

SENSORS = ("mpu6050", "icm20948")


def wrap(a):
    return (a + 180) % 360 - 180


def mean_angle(values):
    return math.degrees(math.atan2(sum(math.sin(math.radians(v)) for v in values), sum(math.cos(math.radians(v)) for v in values)))


def still(samples):
    """samples: [(second, yaw)]. Noise: how far readings lie from a straight line through them. Drift: its slope."""
    t0, first = samples[0][0], mean_angle([y for _, y in samples])
    t = [s - t0 for s, _ in samples]
    y = [wrap(v - first) for _, v in samples]
    tm, ym = sum(t) / len(t), sum(y) / len(y)
    spread = sum((a - tm) ** 2 for a in t)
    slope = sum((a - tm) * (b - ym) for a, b in zip(t, y)) / spread if spread else 0.0
    rest = [b - ym - slope * (a - tm) for a, b in zip(t, y)]
    return {"noise": math.sqrt(sum(r * r for r in rest) / len(rest)), "drift": slope * 60, "range": max(y) - min(y)}


def listen():
    import rclpy
    from geometry_msgs.msg import Vector3Stamped
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init()
    node, got = rclpy.create_node("compare_yaw"), {s: [] for s in SENSORS}
    for s in SENSORS:
        node.create_subscription(Vector3Stamped, f"/{s}/rpy", lambda m, s=s: got[s].append((time.monotonic(), m.vector.z)), qos_profile_sensor_data)

    def collect(seconds):
        for v in got.values():
            v.clear()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        return {s: list(v) for s, v in got.items() if len(v) > 10}
    return collect


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("what", choices=("still", "turn"))
    a.add_argument("--seconds", type=float, default=300)
    a.add_argument("--csv")
    o = a.parse_args()
    collect = listen()
    if o.what == "still":
        print(f"Do not touch them for {o.seconds:.0f} s ...")
        found = collect(o.seconds)
        for s, v in found.items():
            r = still(v)
            print(f"{s:9}  noise {r['noise']:.3f} deg   drift {r['drift']:+.3f} deg/min   range {r['range']:.2f} deg   ({len(v)} readings)")
        if o.csv and found:
            with open(o.csv, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(("sensor", "second", "yaw"))
                w.writerows((s, f"{t:.3f}", y) for s, v in found.items() for t, y in v)
    else:
        input("Lay them along a line drawn on the table, then press Enter ")
        start = {s: mean_angle([y for _, y in v]) for s, v in collect(3).items()}
        found, errors = start, {s: [] for s in start}
        for angle in (90, 180, 270, 360):
            input(f"Turn them to {angle} degrees anticlockwise, against a set square. Press Enter ")
            time.sleep(1)
            for s, v in collect(3).items():
                if s in start:
                    errors[s].append(wrap(mean_angle([y for _, y in v]) - start[s] - angle))
                    print(f"   {s:9} off by {errors[s][-1]:+.2f} deg")
        for s, e in errors.items():
            if e:
                print(f"{s:9}  worst {max(map(abs, e)):.2f} deg   usual {math.sqrt(sum(x * x for x in e) / len(e)):.2f} deg")
    if not found:
        print("Nothing came on /mpu6050/rpy or /icm20948/rpy. Is the micro-ROS agent running?")


if __name__ == "__main__":
    main()
