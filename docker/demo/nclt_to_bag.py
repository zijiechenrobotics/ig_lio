#!/usr/bin/env python3
"""Convert (a prefix of) an NCLT session into a rosbag for iG-LIO's config/nclt.yaml.

  nclt_to_bag.py <session_dir> <out.bag> [max_seconds]

<session_dir> must contain velodyne_hits.bin (may be a truncated prefix) and ms25.csv
(docker/fetch_nclt.sh). Topics, as expected by config/nclt.yaml:
  /points_raw  sensor_msgs/PointCloud2 x y z intensity ring(uint16) time(float32, microseconds since
               scan start; nclt.yaml uses time_scale 0.001 -> ms), one message per 0.1 s of hit packets
  /imu_raw     sensor_msgs/Imu from ms25.csv (accel m/s^2, gyro rad/s)
Frames: NCLT's body and MS25 frames are x forward, y right, z down. config/nclt.yaml has
R_imu_lidar = I and t_imu_lidar = [0, 0, 0.28], i.e. the LiDAR points are expected already rotated into
an IMU frame with z up. So the IMU is converted to x forward, y left, z up (y and z negated), and the
points are rotated Velodyne -> body (NCLT extrinsic rpy [0.807, 0.166, -90.703] deg) -> same z-up frame.
"""
import struct
import sys

import numpy as np
import rosbag
import rospy
from sensor_msgs.msg import Imu, PointCloud2, PointField

DT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'),
               ('ring', '<u2'), ('pad', '<u2'), ('time', '<f4')])
FIELDS = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1),
          PointField('z', 8, PointField.FLOAT32, 1), PointField('intensity', 12, PointField.FLOAT32, 1),
          PointField('ring', 16, PointField.UINT16, 1), PointField('time', 20, PointField.FLOAT32, 1)]
HIT = np.dtype([('x', '<u2'), ('y', '<u2'), ('z', '<u2'), ('i', 'u1'), ('l', 'u1')])
FLIP = np.diag([1.0, -1.0, -1.0])  # x fwd / y right / z down  ->  x fwd / y left / z up


def rot_rpy(r, p, h):
    cr, sr, cp, sp, ch, sh = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(h), np.sin(h)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[ch, -sh, 0], [sh, ch, 0], [0, 0, 1]])
    return rz @ ry @ rx


R_PTS = (FLIP @ rot_rpy(*np.deg2rad([0.807, 0.166, -90.703]))).astype(np.float32)


def stamp(utime):
    return rospy.Time(utime // 1000000, (utime % 1000000) * 1000)


def write_scan(bag, chunks, t0):
    pts = np.concatenate([c[1] for c in chunks])
    tt = np.concatenate([np.full(len(c[1]), c[0] - t0, np.float32) for c in chunks])
    xyz = np.column_stack([pts['x'], pts['y'], pts['z']]).astype(np.float32) * 0.005 - 100.0
    keep = np.linalg.norm(xyz, axis=1) > 0.5
    xyz = xyz[keep] @ R_PTS.T
    a = np.zeros(len(xyz), DT)
    a['x'], a['y'], a['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    a['intensity'] = pts['i'][keep]
    a['ring'] = pts['l'][keep]
    a['time'] = tt[keep]
    m = PointCloud2()
    m.header.stamp = stamp(t0)
    m.header.frame_id = 'velodyne'
    m.height, m.width = 1, len(a)
    m.fields = FIELDS
    m.is_bigendian = False
    m.point_step = DT.itemsize
    m.row_step = DT.itemsize * len(a)
    m.is_dense = True
    m.data = a.tobytes()
    bag.write('/points_raw', m, m.header.stamp)


def main():
    sess, out = sys.argv[1], sys.argv[2]
    max_sec = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9
    bag = rosbag.Bag(out, 'w')
    first = last_t = scan_t0 = None
    chunks, nscan = [], 0
    with open(sess + '/velodyne_hits.bin', 'rb') as f:
        while True:
            hdr = f.read(24)
            if len(hdr) < 24:
                break
            if struct.unpack('<HHHH', hdr[:8]) != (44444,) * 4:
                sys.exit('bad magic at offset %d' % (f.tell() - 24))
            n, = struct.unpack('<I', hdr[8:12])
            utime, = struct.unpack('<Q', hdr[12:20])
            raw = f.read(8 * n)
            if len(raw) < 8 * n:
                break  # truncated prefix
            if first is None:
                first = utime
            if utime - first > max_sec * 1e6:
                break
            if scan_t0 is None:
                scan_t0 = utime
            if utime - scan_t0 >= 100000:
                write_scan(bag, chunks, scan_t0)
                nscan += 1
                scan_t0, chunks = utime, []
            chunks.append((utime, np.frombuffer(raw, HIT)))
            last_t = utime
    print('lidar: %d scans, %.1f s' % (nscan, (last_t - first) * 1e-6))

    nimu = 0
    with open(sess + '/ms25.csv') as f:
        for line in f:
            v = line.split(',')
            u = int(v[0])
            if u < first - 1000000 or u > last_t + 500000:
                continue
            acc = FLIP @ np.array(v[4:7], float)
            gyr = FLIP @ np.array(v[7:10], float)
            m = Imu()
            m.header.stamp = stamp(u)
            m.header.frame_id = 'imu'
            m.orientation.w = 1.0
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = acc
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyr
            bag.write('/imu_raw', m, m.header.stamp)
            nimu += 1
    bag.close()
    print('imu: %d msgs -> %s' % (nimu, out))


if __name__ == '__main__':
    main()
