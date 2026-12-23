"""Turns a ROS 1 bag from a backpack or robot with a 2D laser and an IMU into a scan log.

    python tools/bag_to_scans.py IN.bag OUT.scans [--every 2] [--beam-step 2]
        [--start S] [--seconds S]

The person carrying the backpack leans and sways, so the laser plane is never quite
level. For every beam this script works out how the backpack was turned at that
instant, from the gyroscope and the direction of gravity. It uses that to move the
points onto a level plane and to undo the turning during a sweep. Points far above
or below the laser are floor or ceiling and are dropped.

The log holds, for each scan: time, change of heading since the scan before (from
the gyroscope) and the points. src/io/scan_log.hpp describes the format.

Needs: pip install rosbags numpy
"""

import argparse
import struct
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

GRAVITY_SECONDS = 10.0  # how slowly the accelerometer corrects the gyroscope
POINT_UNIT = 0.002  # metres
MAGIC = b"SCANLOG1"


def quaternion_multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def small_turn(v):
    angle = np.linalg.norm(v)
    if angle < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0])
    return np.concatenate([[np.cos(angle / 2)], np.sin(angle / 2) / angle * v])


def matrices(q):
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
        np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
        np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1),
    ], -2)


def track_orientation(times, gyro, accel):
    """Orientation over time: gyroscope, pulled slowly towards gravity."""
    up = accel[: max(1, min(len(accel), 100))].mean(axis=0)
    up /= np.linalg.norm(up)
    axis = np.cross(up, [0, 0, 1.0])
    q = np.concatenate([[1 + up[2]], axis])
    q /= np.linalg.norm(q)
    out = np.empty((len(times), 4))
    smoothed = up
    for k in range(len(times)):
        dt = times[k] - times[k - 1] if k else 0.0
        turn = small_turn(gyro[k] * dt)
        q = quaternion_multiply(q, turn)
        # Gravity as seen from the sensor, smoothed in the turning frame.
        smoothed = matrices(turn).T @ smoothed
        a = accel[k] / np.linalg.norm(accel[k])
        smoothed = smoothed + (1 - np.exp(-dt / GRAVITY_SECONDS)) * (a - smoothed)
        expected = matrices(q).T @ np.array([0, 0, 1.0])
        error = np.cross(smoothed / np.linalg.norm(smoothed), expected)
        q = quaternion_multiply(q, small_turn(0.1 * error))
        q /= np.linalg.norm(q)
        out[k] = q
    return out


def first_echoes(raw, offset, count):
    """Range of the first echo of each beam, straight from the message bytes."""
    out = np.zeros(count, np.float32)
    words = np.frombuffer(raw, np.uint32, (len(raw) - offset) // 4, offset)
    floats = words.view(np.float32)
    at = 0
    for k in range(count):
        n = int(words[at])
        if n:
            out[k] = floats[at + 1]
        at += 1 + n
    return out


def parse_scan(raw, multi_echo):
    raw = bytes(raw)
    seconds, nanoseconds, name = struct.unpack_from("<3I", raw, 4)
    at = 16 + name
    fields = struct.unpack_from("<7f", raw, at)
    count = struct.unpack_from("<I", raw, at + 28)[0]
    at += 32
    if multi_echo:
        ranges = first_echoes(raw, at, count) if at % 4 == 0 else first_echoes(raw[at:], 0, count)
    else:
        ranges = np.frombuffer(raw, np.float32, count, at).copy()
    return seconds + 1e-9 * nanoseconds, fields, ranges


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("bag")
    parser.add_argument("out")
    parser.add_argument("--laser", default="horizontal_laser_2d")
    parser.add_argument("--imu", default="imu")
    parser.add_argument("--laser-position", type=float, nargs=3, default=[0.1007, 0.0, 0.0558],
                        help="laser as seen from the IMU, in metres")
    parser.add_argument("--every", type=int, default=2, help="keep one scan in this many")
    parser.add_argument("--beam-step", type=int, default=2, help="keep one beam in this many")
    parser.add_argument("--max-range", type=float, default=30.0)
    parser.add_argument("--heights", type=float, nargs=2, default=[-0.8, 2.0],
                        help="keep points between these heights, seen from the laser")
    parser.add_argument("--start", type=float, default=0.0)
    parser.add_argument("--seconds", type=float, default=1e9)
    args = parser.parse_args()

    scans, imu_times, gyro, accel = [], [], [], []
    store = get_typestore(Stores.ROS1_NOETIC)
    with AnyReader([Path(args.bag)], default_typestore=store) as reader:
        begin = int(reader.start_time + args.start * 1e9)
        end = int(min(reader.end_time + 1, begin + args.seconds * 1e9))
        wanted = [c for c in reader.connections
                  if c.topic.lstrip("/") in (args.laser.lstrip("/"), args.imu.lstrip("/"))]
        kept = 0
        for connection, _, raw in reader.messages(wanted, start=begin, stop=end):
            if connection.msgtype.endswith("Imu"):
                raw = bytes(raw)
                sec, nsec, name = struct.unpack_from("<3I", raw, 4)
                values = struct.unpack_from("<37d", raw, 16 + name)
                imu_times.append(sec + 1e-9 * nsec)
                gyro.append(values[13:16])
                accel.append(values[25:28])
            else:
                kept += 1
                if kept % args.every == 0:
                    scans.append(parse_scan(raw, "MultiEcho" in connection.msgtype))

    imu_times = np.array(imu_times)
    orientation = track_orientation(imu_times, np.array(gyro), np.array(accel))
    offset = np.array(args.laser_position)

    previous_heading = None
    origin_time = scans[0][0]
    written = points_total = 0
    with open(args.out, "wb") as out:
        out.write(MAGIC)
        for time, fields, ranges in scans:
            first, _, step, beam_time, _, shortest, longest = fields
            beams = np.arange(0, len(ranges), args.beam_step)
            r = ranges[beams]
            # Bad readings: too near, too far, or not a number.
            good = np.isfinite(r) & (r > max(shortest, 0.3)) & (r < min(longest, args.max_range))
            beams, r = beams[good], r[good]
            if time < imu_times[0] or time > imu_times[-1] - 0.05 or len(r) < 20:
                continue
            angle = first + beams * step
            points = np.stack([r * np.cos(angle), r * np.sin(angle), np.zeros(len(r))], 1) + offset

            # Orientation at each beam, between the two nearest IMU readings.
            when = time + beams * beam_time
            hi = np.clip(np.searchsorted(imu_times, when), 1, len(imu_times) - 1)
            share = np.clip((when - imu_times[hi - 1]) / (imu_times[hi] - imu_times[hi - 1]), 0, 1)
            q = orientation[hi - 1] * (1 - share[:, None]) + orientation[hi] * share[:, None]
            q /= np.linalg.norm(q, axis=1, keepdims=True)
            level = np.einsum("nij,nj->ni", matrices(q), points)

            front = matrices(orientation[np.searchsorted(imu_times, time)])[:, 0]
            heading = np.arctan2(front[1], front[0])
            c, s = np.cos(heading), np.sin(heading)
            x = c * level[:, 0] + s * level[:, 1]
            y = -s * level[:, 0] + c * level[:, 1]
            keep = (level[:, 2] > args.heights[0]) & (level[:, 2] < args.heights[1])
            packed = np.round(np.stack([x[keep], y[keep]], 1) / POINT_UNIT).astype("<i2")

            turn = 0.0 if previous_heading is None else heading - previous_heading
            turn = (turn + np.pi) % (2 * np.pi) - np.pi
            previous_heading = heading
            out.write(struct.pack("<dfI", time - origin_time, turn, len(packed)))
            out.write(packed.tobytes())
            written += 1
            points_total += len(packed)
    print(f"{written} scans, {points_total / max(written, 1):.0f} points each, "
          f"{scans[-1][0] - origin_time:.0f} s")


if __name__ == "__main__":
    main()
