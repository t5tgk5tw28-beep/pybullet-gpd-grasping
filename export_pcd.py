from pathlib import Path
import numpy as np
import pybullet as p
from scene import connect, build_scene
from camera import W, H, FOV, NEAR, FAR, EYE, TARGET, UP, render

connect()
build_scene(0)
_, depth, _ = render()

# 相机坐标基向量：右、上、前
forward = np.array(TARGET, float) - np.array(EYE, float)
forward /= np.linalg.norm(forward)
right = np.cross(forward, UP)
right /= np.linalg.norm(right)
up = np.cross(right, forward)

# 与 pixel_to_world 相同的计算，只是改成一次性处理整张图
nx = (np.arange(W) + 0.5) / W * 2 - 1
ny = 1 - (np.arange(H) + 0.5) / H * 2
t = np.tan(np.radians(FOV / 2))
direction = (forward[None, None, :]
             + (nx[None, :] * (W / H) * t)[..., None] * right
             + (ny[:, None] * t)[..., None] * up)
z = NEAR * FAR / (FAR - (FAR - NEAR) * depth)
points = np.array(EYE) + z[..., None] * direction

# 只保留工作区域内、桌面上方的点，去掉地面和远处背景
x, y, height = points[..., 0], points[..., 1], points[..., 2]
mask = ((depth < 0.999)
        & (x > 0.25) & (x < 0.65)
        & (y > -0.30) & (y < 0.30)
        & (height > 0.005) & (height < 0.30))
cloud = points[mask].astype(np.float32)

path = Path(__file__).resolve().parent / "scene.pcd"
with path.open("w") as f:
    f.write("VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n"
            "TYPE F F F\nCOUNT 1 1 1\n"
            f"WIDTH {len(cloud)}\nHEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {len(cloud)}\nDATA ascii\n")
    np.savetxt(f, cloud, fmt="%.6f")

print("saved", path, "points:", len(cloud))
p.disconnect()
