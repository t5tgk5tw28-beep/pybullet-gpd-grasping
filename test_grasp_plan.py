import numpy as np
import pybullet as p
import pybullet_data
from scene import build_scene
from camera import render
from perception import detect_objects
from robot import load_panda, arm_to, ik, READY, EE_LINK

p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.loadURDF("plane.urdf")

# 1) 先检测方块（此时还没加载机械臂，不会挡住俯视相机）
truth = build_scene(0)
rgb, depth, _ = render()
objs = detect_objects(rgb, depth)

# 2) 再加载机械臂，摆到准备姿势，记下手的朝向（朝下）
arm = load_panda()
arm_to(arm, READY, 0.04, 300)
ee_orn = p.getLinkState(arm, EE_LINK)[5]

# 3) 依次把夹爪移到每个方块正上方 10 cm
for o in objs:
    above = [o["pos"][0], o["pos"][1], o["pos"][2] + 0.10]
    sol = ik(arm, above, ee_orn)
    arm_to(arm, sol, 0.04, 240)
    got = p.getLinkState(arm, EE_LINK)[4]
    err = np.linalg.norm(np.array(got) - np.array(above))
    print(o["color"], "目标上方", [round(v, 3) for v in above],
          "实际", [round(v, 3) for v in got], "误差", round(err * 1000, 1), "mm")

p.disconnect()

