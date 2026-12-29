import numpy as np
import pybullet as p
from scene import connect, build_scene
from camera import render
from perception import detect_objects

connect()
truth = build_scene(0)
rgb, depth, seg = render()
objs = detect_objects(rgb, depth)

print("检测到", len(objs), "个物体")
for o in objs:
    print(o["color"], "像素", o["pixel"], "估计位置", [round(v, 3) for v in o["pos"]])

for name, bid, pos in truth:                  # 用真值对比检测精度
    for o in objs:
        if o["color"] == name:
            err = np.linalg.norm(o["pos"][:2] - np.array(pos)[:2])
            print(name, "真值", [round(v, 3) for v in pos], "水平误差", round(err * 1000, 1), "mm")
p.disconnect()

