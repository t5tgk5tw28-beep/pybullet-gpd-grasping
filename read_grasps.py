from pathlib import Path
import numpy as np


def mat2quat(R):
    """3x3 旋转矩阵 -> 四元数 [x, y, z, w]（PyBullet 约定）"""
    tr = np.trace(R)
    if tr > 0:
        s = 0.5 / np.sqrt(tr + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    else:
        if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2 * np.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x, y, z = 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2 * np.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x, y, z = (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
        else:
            s = 2 * np.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x, y, z = (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return np.array([x, y, z, w])


for i, line in enumerate(Path("grasps.txt").read_text().splitlines()):
    if not line.strip():
        continue
    v = [float(t) for t in line.split()]
    pos = np.array(v[1:4])
    R = np.array(v[4:13]).reshape(3, 3, order="F")   # 按列还原
    q = mat2quat(R)
    print(f"#{i}  pos={np.round(pos, 3)}  width={v[13]:.3f}  score={v[0]:.1f}")
    print(f"    approach={np.round(R[:, 0], 3)}  axis={np.round(R[:, 2], 3)}")
    print(f"    quat=[{', '.join(f'{x:.4f}' for x in q)}]")
