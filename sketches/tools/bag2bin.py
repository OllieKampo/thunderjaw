"""bag2bin.py bag out topic=kind ... : kinds scan, multi, imu, odom. Records: i64 time, u8 kind, u32 count, f64 values."""
import struct, sys, math
from pathlib import Path
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
bag, out, *kinds = sys.argv[1:]
kinds = dict(k.split('=') for k in kinds)
rows = []
with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as reader:
    wanted = [c for c in reader.connections if c.topic in kinds]
    for c, _, raw in reader.messages(connections=wanted):
        m = reader.deserialize(raw, c.msgtype); kind = kinds[c.topic]
        t = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        if kind in ('scan', 'multi'):
            ranges = list(m.ranges) if kind == 'scan' else [float(e.echoes[0]) if len(e.echoes) else math.inf for e in m.ranges]
            sweep = m.time_increment * (len(ranges) - 1)
            rows.append((t + int(sweep * 1e9), 0, [m.angle_min, m.angle_increment, m.range_min, m.range_max, sweep, *map(float, ranges)]))
        elif kind == 'imu':
            w, a = m.angular_velocity, m.linear_acceleration
            rows.append((t, 1, [w.x, w.y, w.z, a.x, a.y, a.z]))
        else:
            p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
            rows.append((t, 2, [p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)), v.linear.x, v.linear.y, v.angular.z]))
rows.sort(key=lambda r: r[0])
with open(out, 'wb') as f:
    for t, k, v in rows: f.write(struct.pack('<qBI', t, k, len(v)) + struct.pack(f'<{len(v)}d', *v))
n = [sum(r[1] == k for r in rows) for k in range(3)]
print(bag, n, (rows[-1][0] - rows[0][0]) / 1e9, 's')
for k in range(3):
    r = next((r for r in rows if r[1] == k), None)
    if r: print('  ', k, [round(x, 5) for x in r[2][:9]])
