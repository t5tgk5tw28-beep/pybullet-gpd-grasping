import numpy as np
import pybullet as p
import pybullet_data
from scene import build_scene
from camera import render
from perception import detect_objects
from robot import load_panda, arm_to, ik, READY, EE_LINK, FINGERS

PLACE = [0.30, 0.25]          # 放置目标的 xy 坐标

p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.loadURDF("plane.urdf")

truth = build_scene(0)
rgb, depth, _ = render()
objs = detect_objects(rgb, depth)

arm = load_panda()
arm_to(arm, READY, 0.04, 300)
ee_orn = p.getLinkState(arm, EE_LINK)[5]

target = objs[0]
box_id = [bid for name, bid, pos in truth if name == target["color"]][0]
print("抓取:", target["color"])

p.changeDynamics(box_id, -1, lateralFriction=1.0)
for j in FINGERS:
    p.changeDynamics(arm, j, lateralFriction=1.0)

x, y, z_top = target["pos"]

# 抓：上方 -> 下降 -> 合拢 -> 抬起
arm_to(arm, ik(arm, [x, y, z_top + 0.10], ee_orn), 0.04, 240)
arm_to(arm, ik(arm, [x, y, z_top - 0.01], ee_orn), 0.04, 180)
arm_to(arm, ik(arm, [x, y, z_top - 0.01], ee_orn), 0.0, 180)
arm_to(arm, ik(arm, [x, y, z_top + 0.20], ee_orn), 0.0, 240)
print("抬起后 z =", round(p.getBasePositionAndOrientation(box_id)[0][2], 3))

# 量出“方块中心 - 夹爪抓握点”的固定偏移
ee_now = np.array(p.getLinkState(arm, EE_LINK)[4])
box_now = np.array(p.getBasePositionAndOrientation(box_id)[0])
offset = box_now - ee_now
print("抓取偏移:", [round(v, 3) for v in offset])

# 期望方块最终中心位置
desired_box = np.array([PLACE[0], PLACE[1], 0.025])
# 反推夹爪该去哪：ee = 方块目标 - 偏移
ee_place = desired_box - offset

arm_to(arm, ik(arm, ee_place + [0, 0, 0.20], ee_orn), 0.0, 300)   # 搬到放置点上方
arm_to(arm, ik(arm, ee_place, ee_orn), 0.0, 240)                  # 下降
arm_to(arm, ik(arm, ee_place, ee_orn), 0.04, 120)                 # 松手
arm_to(arm, ik(arm, ee_place + [0, 0, 0.21], ee_orn), 0.04, 240)  # 抬走


final = p.getBasePositionAndOrientation(box_id)[0]
print("最终位置:", [round(v, 3) for v in final])
print("目标:", PLACE + [0.025])
print("水平误差:", round(np.linalg.norm(np.array(final[:2]) - np.array(PLACE)) * 1000, 1), "mm")

p.disconnect()

