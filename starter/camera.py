"""CP2 · Camera → pixel (slide 15–26).

Hệ camera {C} theo quy ước optical: x sang phải, y xuống, z ra trước.
K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]. Mảng điểm có dạng (N, 3), mảng pixel (N, 2).
"""
from __future__ import annotations

import numpy as np


def normalize(K, uv) -> np.ndarray:
    """Pixel (N, 2) → toạ độ chuẩn hoá (N, 2): x = (u - cx) / fx, y = (v - cy) / fy. (cho sẵn)"""
    uv = np.atleast_2d(np.asarray(uv, float))
    K = np.asarray(K, float)
    x = (uv[:, 0] - K[0, 2]) / K[0, 0]
    y = (uv[:, 1] - K[1, 2]) / K[1, 1]
    return np.column_stack([x, y])


def project(K, P_C):
    """Chiếu điểm 3D trong {C} lên ảnh.

    Trả (uv, valid): uv (N, 2) là toạ độ pixel; valid (N,) kiểu bool, bằng True khi Z > 0.
    Điểm không hợp lệ (Z ≤ 0) có uv = NaN.
    Ví dụ (slide 19): K có f = 800, (cx, cy) = (640, 360); (1; 0,5; 10) → (720; 400).
    """
    P = np.atleast_2d(np.asarray(P_C, dtype=float))
    K = np.asarray(K, dtype=float)
    valid = P[:, 2] > 0.0
    uv = np.full((P.shape[0], 2), np.nan, dtype=float)
    uv[valid, 0] = K[0, 0] * P[valid, 0] / P[valid, 2] + K[0, 2]
    uv[valid, 1] = K[1, 1] * P[valid, 1] / P[valid, 2] + K[1, 2]
    return uv, valid


def backproject(K, uv, Z) -> np.ndarray:
    """Pixel + độ sâu Z → điểm (N, 3) trong {C}. Dùng normalize().

    Ví dụ: (720; 400) với Z = 10 → (1; 0,5; 10).
    """
    xy = normalize(K, uv)
    depth = np.asarray(Z, dtype=float)
    if depth.ndim == 0:
        depth = np.full(xy.shape[0], float(depth))
    else:
        depth = np.broadcast_to(depth.reshape(-1), (xy.shape[0],))
    return np.column_stack((xy[:, 0] * depth, xy[:, 1] * depth, depth))


def ray(K, uv) -> np.ndarray:
    """Tia đơn vị (N, 3) qua tâm chiếu và pixel (slide 21). Dùng normalize().

    Ví dụ: (720; 400) → hướng (0,1; 0,05; 1) chuẩn hoá. Mọi điểm 3D chiếu vào cùng một pixel đều nằm trên tia này.
    """
    xy = normalize(K, uv)
    directions = np.column_stack((xy, np.ones(xy.shape[0], dtype=float)))
    return directions / np.linalg.norm(directions, axis=1, keepdims=True)


def depth_from_ground(K, v, h) -> np.ndarray:
    """Độ sâu Z (m) của điểm chạm đất ở hàng pixel v, camera cao h (m), trục quang song song mặt đất (slide 22).

    Z = fy·h / (v − cy). NaN khi v ≤ cy (điểm ở trên đường chân trời).
    Ví dụ: h = 0,6; v = 400 → 12 m; v = 440 → 6 m.
    """
    K = np.asarray(K, dtype=float)
    v = np.asarray(v, dtype=float)
    denom = v - K[1, 2]
    Z = np.full(v.shape, np.nan, dtype=float)
    valid = denom > 0.0
    Z[valid] = K[1, 1] * float(h) / denom[valid]
    return Z


def reprojection_rmse(uv, uv_hat) -> float:
    """Sai số tái chiếu e = sqrt(mean ‖u_i − û_i‖²) (px), bỏ qua cặp có NaN (slide 25).

    Ví dụ: độ lệch 0,3; 0,4; 0,5 px → 0,41 px.
    """
    uv = np.asarray(uv, dtype=float)
    uv_hat = np.asarray(uv_hat, dtype=float)
    if uv.shape != uv_hat.shape or uv.shape[-1] != 2:
        raise ValueError("uv and uv_hat must have the same shape ending in 2")
    errors2 = np.sum((uv - uv_hat) ** 2, axis=-1)
    valid = np.isfinite(uv).all(axis=-1) & np.isfinite(uv_hat).all(axis=-1)
    if not np.any(valid):
        return float("nan")
    return float(np.sqrt(np.mean(errors2[valid])))


# ---------------------------------------------------------------- cho sẵn
def height_px(f, H, Z):
    """Chiều cao trong ảnh (px) của vật cao H (m) ở khoảng cách Z (m): h = f·H/Z (slide 20)."""
    return f * np.asarray(H, float) / np.asarray(Z, float)


def distort(xy, k1, k2=0.0) -> np.ndarray:
    """Biến dạng xuyên tâm trên toạ độ chuẩn hoá: (1 + k1·r² + k2·r⁴)·(x, y) (slide 24)."""
    xy = np.atleast_2d(np.asarray(xy, float))
    r2 = np.sum(xy ** 2, axis=1, keepdims=True)
    return (1 + k1 * r2 + k2 * r2 ** 2) * xy
