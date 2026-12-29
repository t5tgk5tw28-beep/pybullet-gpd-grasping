import numpy as np
from camera import pixel_to_world, W, H

def color_mask(rgb, color):
    """rgb 图(H,W,3) -> 某颜色的布尔掩码（True 表示这个像素属于该颜色）"""
    r = rgb[:, :, 0].astype(int)
    g = rgb[:, :, 1].astype(int)
    b = rgb[:, :, 2].astype(int)
    if color == "red":
        return (r > 120) & (r > g + 50) & (r > b + 50)
    if color == "green":
        return (g > 80) & (g > r + 40) & (g > b + 40)
    if color == "blue":
        return (b > 120) & (b > r + 50) & (b > g + 50)
    raise ValueError(color)

def connected_components(mask):
    """8 邻域连通域（BFS）。返回多片像素集合，每片是 [(u,v), ...]，小于 50 像素的视为噪点丢弃"""
    visited = np.zeros(mask.shape, dtype=bool)
    blobs = []
    ys, xs = np.nonzero(mask)
    for y0, x0 in zip(ys, xs):
        if visited[y0, x0]:
            continue
        stack = [(y0, x0)]
        visited[y0, x0] = True
        pixels = []
        while stack:
            y, x = stack.pop()
            pixels.append((x, y))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    ny, nx = y + dy, x + dx
                    if 0 <= ny < H and 0 <= nx < W and mask[ny, nx] and not visited[ny, nx]:
                        visited[ny, nx] = True
                        stack.append((ny, nx))
        if len(pixels) >= 50:
            blobs.append(pixels)
    return blobs

def detect_objects(rgb, depth):
    """返回 [{'color': 'red', 'pixel': (u,v), 'pos': np.array([x,y,z])}, ...]"""
    out = []
    for color in ("red", "green", "blue"):
        for pixels in connected_components(color_mask(rgb, color)):
            us = np.array([px for px, py in pixels])
            vs = np.array([py for px, py in pixels])
            uc, vc = int(round(us.mean())), int(round(vs.mean()))
            d = np.median(depth[vs, us])          # 整片深度的中位数，比单点稳
            out.append({"color": color, "pixel": (uc, vc), "pos": pixel_to_world(uc, vc, d)})
    return out

