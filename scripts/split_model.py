#!/usr/bin/env python3
"""Split Holybro X500 V1 CAD assembly into a clean frame mesh.

The CAD ships with 2216-880KV motors and 1045 2-blade props. This build uses T-Motor V3115 motors and
Gemfan 1050 3-blade props, so those are removed here and rebuilt procedurally in the viewer
(correct size, animatable). Output: little-endian float32 triangle soup, metres, Y-up.

usage: split_model.py <extracted dir containing Assembly.STL> <out dir>
"""
import sys, struct, json, numpy as np
src, out = sys.argv[1], sys.argv[2]
d = open(f"{src}/Assembly.STL", 'rb').read()
n = struct.unpack('<I', d[80:84])[0]
a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
tri = a['v'].reshape(-1, 3, 3).astype(np.float64) * 1000.0          # mm
cen = tri.mean(1)
C = 176.5                                                              # motor axis offset (mm), 500 mm wheelbase
centres = [(sx * C, sz * C) for sx in (-1, 1) for sz in (-1, 1)]
is_prop = np.zeros(len(tri), bool); is_motor = np.zeros(len(tri), bool)
for cx, cz in centres:
    r = np.hypot(cen[:, 0] - cx, cen[:, 2] - cz)
    is_prop |= (cen[:, 1] >= 58.5) & (r <= 140)
    is_motor |= (cen[:, 1] >= 22) & (cen[:, 1] < 58.5) & (r <= 18)
frame = tri[~(is_prop | is_motor)]
print(f"total {len(tri)}  prop {is_prop.sum()}  motor {is_motor.sum()}  frame {len(frame)}")
(frame * 0.001).astype('<f4').tofile(f"{out}/x500_frame.bin")
b = frame.reshape(-1, 3)
print("frame bbox mm", b.min(0).round(0), b.max(0).round(0))
json.dump({"units": "m", "up": "+Y", "motor_axis_xz_m": C / 1000, "triangles": int(len(frame)),
           "note": "forward = -Z in viewer; CAD props/motors removed"}, open(f"{out}/x500_frame.json", 'w'))
