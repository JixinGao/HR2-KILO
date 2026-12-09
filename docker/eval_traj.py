#!/usr/bin/env python3
"""Evaluate an odometry bag: end-to-end error (start == end pose in the dataset), output rate."""
import sys, rosbag, numpy as np
bag, topic, label = sys.argv[1], sys.argv[2], sys.argv[3]
t, p = [], []
for _, m, _ in rosbag.Bag(bag).read_messages(topics=[topic]):
    t.append(m.header.stamp.to_sec()); q = m.pose.pose.position; p.append([q.x, q.y, q.z])
if len(p) < 2:
    print(f"[eval] {label}: only {len(p)} odometry msgs"); sys.exit(1)
t, p = np.array(t), np.array(p)
d = p[-1] - p[0]
path = np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1))
dt = np.diff(t); dur = t[-1] - t[0]
print(f"[eval] {label}: n={len(p)} dur={dur:.1f}s rate={len(p)/dur:.1f}Hz (median {1/np.median(dt[dt>0]):.1f}Hz) "
      f"path={path:.2f}m end2end_xyz=[{d[0]:+.4f} {d[1]:+.4f} {d[2]:+.4f}] |Z|={abs(d[2]):.4f}m |3D|={np.linalg.norm(d):.4f}m "
      f"maxdist={np.max(np.linalg.norm(p-p[0],axis=1)):.2f}m finite={np.all(np.isfinite(p))}")
