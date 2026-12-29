import numpy as np
import pybullet as p
import pybullet_data
from scene import build_scene
from camera import render
from perception import detect_objects
from robot import load_panda, arm_to, ik, READY, EE_LINK, FINGERS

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

# 选第一个检测到的物体（红色）
target = objs[0]
box_id = [bid for name, bid, pos in truth if name == target["color"]][0]
print("抓取目标:", target["color"], target["pos"])

# 提高摩擦力，让夹爪更容易靠摩擦抓稳（不用约束作弊）
p.changeDynamics(box_id, -1, lateralFriction=1.0)
for j in FINGERS:
    p.changeDynamics(arm, j, lateralFriction=1.0)

x, y, z_top = target["pos"]
above = [x, y, z_top + 0.10]     # 上方 10cm
grasp = [x, y, z_top - 0.01]     # 抓取位：抓握点比顶面低 1cm
lift  = [x, y, z_top + 0.20]     # 抬起后抓握点高度

# 1) 移到上方（手指张开）
arm_to(arm, ik(arm, above, ee_orn), 0.04, 240)
# 2) 垂直下降到抓取位（手指仍张开）
arm_to(arm, ik(arm, grasp, ee_orn), 0.04, 180)
# 3) 合拢手指夹住
arm_to(arm, ik(arm, grasp, ee_orn), 0.0, 180)
s = p.getJointStates(arm, FINGERS)
print("合拢后手指位置:", round(s[0][0], 4), round(s[1][0], 4))

z_before = p.getBasePositionAndOrientation(box_id)[0][2]
# 4) 抬起
arm_to(arm, ik(arm, lift, ee_orn), 0.0, 240)
z_after = p.getBasePositionAndOrientation(box_id)[0][2]
print("方块抬起前 z =", round(z_before, 3), " 抬起后 z =", round(z_after, 3))

if z_after > 0.15:
    print("抓取成功！方块被夹起来了")
else:
    print("抓取失败：方块没跟着起来")

p.disconnect()

