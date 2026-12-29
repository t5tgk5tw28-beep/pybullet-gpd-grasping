import random
import pybullet as p
import pybullet_data
from PIL import Image
from camera import render

COLORS = {
    "red":   [0.9, 0.1, 0.1, 1.0],
    "green": [0.1, 0.7, 0.1, 1.0],
    "blue":  [0.1, 0.3, 0.9, 1.0],
}

def connect():
    p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.loadURDF("plane.urdf")

def build_scene(seed=0):
    """随机摆 3 个彩色方块，返回 [(颜色名, body_id, 真实位置)]"""
    rng = random.Random(seed)
    truth = []
    for name, color in COLORS.items():
        x = rng.uniform(0.35, 0.55)
        y = rng.uniform(-0.2, 0.2)
        b = p.loadURDF("cube_small.urdf", basePosition=[x, y, 0.025])
        p.changeVisualShape(b, -1, rgbaColor=color)
        truth.append([name, b])
    for _ in range(60):
        p.stepSimulation()
    for item in truth:
        item.append(p.getBasePositionAndOrientation(item[1])[0])
    return truth

if __name__ == "__&#8203;main__":
    connect()
    truth = build_scene(0)
    rgb, _, _ = render()
    Image.fromarray(rgb).save("scene.png")
    for name, b, pos in truth:
        print(name, [round(v, 3) for v in pos])
    p.disconnect()

