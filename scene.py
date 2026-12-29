import random
import math
import pybullet as p
import pybullet_data
from PIL import Image
from camera import render

COLORS = {
    "red":   [0.9, 0.1, 0.1, 1.0],
    "green": [0.1, 0.7, 0.1, 1.0],
    "blue":  [0.1, 0.3, 0.9, 1.0],
}
SHAPES = ["cube", "cylinder", "sphere"]   # 球最难(会滚)，失败率高可改成 ["cube","cylinder"]


def connect():
    p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.loadURDF("plane.urdf")


def _spawn(shape, pos, yaw, color):
    orn = p.getQuaternionFromEuler([0, 0, yaw])
    if shape == "cube":
        b = p.loadURDF("cube_small.urdf", basePosition=pos, baseOrientation=orn)
        p.changeVisualShape(b, -1, rgbaColor=color)
    else:
        if shape == "cylinder":
            col = p.createCollisionShape(p.GEOM_CYLINDER, radius=0.025, height=0.05)
            vis = p.createVisualShape(p.GEOM_CYLINDER, radius=0.025, length=0.05, rgbaColor=color)
        else:  # sphere
            col = p.createCollisionShape(p.GEOM_SPHERE, radius=0.025)
            vis = p.createVisualShape(p.GEOM_SPHERE, radius=0.025, rgbaColor=color)
        b = p.createMultiBody(baseMass=0.05, baseCollisionShapeIndex=col,
                              baseVisualShapeIndex=vis, basePosition=pos, baseOrientation=orn)
    p.changeDynamics(b, -1, lateralFriction=0.8, spinningFriction=0.02, rollingFriction=0.02)
    return b


def build_scene(seed=0):
    """随机摆 3 个物体(方块/圆柱/球混合)，返回 [(名称, body_id, 真实位置)]"""
    rng = random.Random(seed)
    truth, placed = [], []
    for name, color in COLORS.items():
        shape = rng.choice(SHAPES)
        for _ in range(50):   # 拒绝采样，避免重叠
            x = rng.uniform(0.35, 0.55)
            y = rng.uniform(-0.2, 0.2)
            if all((x-px)**2 + (y-py)**2 > 0.08**2 for px, py in placed):
                break
        placed.append((x, y))
        yaw = rng.uniform(-math.pi, math.pi)
        b = _spawn(shape, [x, y, 0.025], yaw, color)
        truth.append([f"{name}_{shape}", b])
    for _ in range(60):
        p.stepSimulation()
    for item in truth:
        item.append(p.getBasePositionAndOrientation(item[1])[0])
    return truth


if __name__ == "__main__":
    connect()
    truth = build_scene(0)
    rgb, _, _ = render()
    Image.fromarray(rgb).save("scene.png")
    for name, b, pos in truth:
        print(name, [round(v, 3) for v in pos])
    p.disconnect()
