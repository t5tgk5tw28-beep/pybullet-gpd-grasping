import random
import numpy as np
import pybullet as p
import pybullet_data
from PIL import Image

W, H = 640, 480

p.connect(p.DIRECT)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.loadURDF("plane.urdf")

COLORS = [[0.9, 0.1, 0.1, 1.0], [0.1, 0.7, 0.1, 1.0], [0.1, 0.3, 0.9, 1.0]]

random.seed(0)
boxes = []
for i in range(3):
    x = random.uniform(0.35, 0.55)
    y = random.uniform(-0.2, 0.2)
    b = p.loadURDF("cube_small.urdf", basePosition=[x, y, 0.025])
    p.changeVisualShape(b, -1, rgbaColor=COLORS[i])
    boxes.append(b)
for _ in range(60):
    p.stepSimulation()

for b in boxes:
    print("box", b, [round(v, 3) for v in p.getBasePositionAndOrientation(b)[0]])

eye = [0.45, 0.0, 1.30]
target = [0.45, 0.0, 0.0]
up = [0.0, 1.0, 0.0]
view = p.computeViewMatrix(eye, target, up)
proj = p.computeProjectionMatrixFOV(60, W / H, 0.1, 3.0)

img = p.getCameraImage(W, H, view, proj)
rgb = np.array(img[2], dtype=np.uint8).reshape(H, W, 4)[:, :, :3]
Image.fromarray(rgb).save("scene.png")
print("saved scene.png", rgb.shape)

p.disconnect()

