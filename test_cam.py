import pybullet as p
import pybullet_data
from camera import render, pixel_to_world

p.connect(p.DIRECT)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.loadURDF("plane.urdf")
box = p.loadURDF("cube_small.urdf", basePosition=[0.45, 0.0, 0.025])   # 方块中心正对相机
for _ in range(30):
    p.stepSimulation()

rgb, depth, seg = render()
print("center:", pixel_to_world(320, 240, depth[240, 320]))   # 应落在方块顶面 (0.45, 0, 0.05)
print("corner:", pixel_to_world(50, 50, depth[50, 50]))       # 应落在地面 z≈0
p.disconnect()

