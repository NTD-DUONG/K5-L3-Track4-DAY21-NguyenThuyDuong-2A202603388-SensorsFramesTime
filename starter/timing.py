"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def interp_pose(t_query, odom: dict):
    """Pose (x, y, yaw) của robot tại t_query (vô hướng hoặc mảng), nội suy tuyến tính theo timestamp.

    Phải unwrap yaw (np.unwrap) trước khi nội suy, để góc không bị nhảy 2π khi đi qua ±π.
    Ném ExtrapolationError nếu có t_query ngoài [odom["t"][0], odom["t"][-1]].
    Trả ba mảng cùng hình dạng với t_query.
    Ví dụ (slide 45): x = 1,00 tại 2,20 s; 1,30 tại 2,40 s → x(2,30) = 1,15.
    """
    q = np.asarray(t_query, dtype=float)
    t = np.asarray(odom["t"], dtype=float)
    if np.any(q < t[0]) or np.any(q > t[-1]):
        raise ExtrapolationError("query time outside odometry interval")
    x = np.interp(q, t, np.asarray(odom["x"], dtype=float))
    y = np.interp(q, t, np.asarray(odom["y"], dtype=float))
    yaw = np.interp(q, t, np.unwrap(np.asarray(odom["yaw"], dtype=float)))
    return x, y, yaw


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    c_L = np.atleast_2d(np.asarray(c_L, dtype=float))
    t_point = np.asarray(t_point, dtype=float).reshape(-1)
    t_cam = np.asarray(t_cam, dtype=float).reshape(-1)
    x_l, y_l, yaw_l = interp_pose(t_point, odom)
    x_c, y_c, yaw_c = interp_pose(t_cam, odom)

    p_b_l = frames.transform(calib["T_B_L"], c_L)
    p_w = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw_l), p_b_l)
    p_w[:, 0] += x_l
    p_w[:, 1] += y_l

    p_b_cam = np.einsum("nji,nj->ni", lib_rot_z_batch(yaw_c),
                        p_w - np.column_stack((x_c, y_c, np.zeros_like(x_c))))
    T_C_B = frames.inv_T(calib["T_B_C"])
    p_c = frames.transform(T_C_B, p_b_cam)
    uv, _ = camera.project(calib["K"], p_c)
    return uv


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 2.0)
    grid_ms = np.asarray(grid_ms, dtype=float).reshape(-1)

    def evaluate(grid):
        rms_by_segment = {seg: np.full(grid.size, np.nan, dtype=float) for seg in segments}
        total_sq = np.zeros(grid.size, dtype=float)
        any_valid = np.zeros(grid.size, dtype=bool)
        for i, tau_ms in enumerate(grid):
            for seg in segments:
                rms, n = tau_cost(log, calib, tau_ms / 1000.0, seg)
                rms_by_segment[seg][i] = rms
                if n and np.isfinite(rms):
                    total_sq[i] += rms * rms * n
                    any_valid[i] = True
        total = np.full(grid.size, np.nan, dtype=float)
        total[any_valid] = np.sqrt(total_sq[any_valid] / np.maximum(
            [sum(tau_cost(log, calib, grid[i] / 1000.0, seg)[1] for seg in segments) for i in np.flatnonzero(any_valid)], 1))
        return rms_by_segment, total

    coarse_curves, coarse_total = evaluate(grid_ms)
    if not np.isfinite(coarse_total).any():
        raise ValueError("no valid temporal correspondences on the requested grid")
    best_ms = float(grid_ms[np.nanargmin(coarse_total)])
    fine_grid = np.arange(best_ms - 3.0, best_ms + 3.0 + 1e-9, 0.25)
    fine_curves, fine_total = evaluate(fine_grid)
    tau_ms = float(fine_grid[np.nanargmin(fine_total)])
    curves = {"grid_ms": grid_ms.tolist(), **{k: v.tolist() for k, v in coarse_curves.items()},
              "total": coarse_total.tolist()}
    return tau_ms / 1000.0, curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    cen = scan_centers(log.lidar, calib["pole_radius"])
    scans = log.lidar["scan_stamp"][cen["scan_id"]]
    point_t = scans - float(tau) + cen["t_rel"]
    p_b = frames.transform(calib["T_B_L"], cen["c_L"])
    x, y, yaw = interp_pose(point_t, log.odom)
    p_w = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw), p_b)
    p_w[:, 0] += x
    p_w[:, 1] += y
    by_segment = {}
    for seg in ("S0", "S1", "S2"):
        t0, t1 = log.segment(seg)
        m = (scans >= t0) & (scans <= t1)
        ids = cen["pole_id"][m]
        means = {}
        for pid in np.unique(ids):
            means[int(pid)] = p_w[m][ids == pid].mean(axis=0)
        by_segment[seg] = means
    shared = sorted(set(by_segment["S0"]) & set(by_segment["S1"]) & set(by_segment["S2"]))
    if not shared:
        raise ValueError("no poles shared by S0, S1, and S2")
    dx1 = float(np.mean([by_segment["S1"][pid][0] - by_segment["S0"][pid][0] for pid in shared]))
    dx2 = float(np.mean([by_segment["S2"][pid][0] - by_segment["S0"][pid][0] for pid in shared]))

    def segment_speed(seg):
        t0, t1 = log.segment(seg)
        mask = (log.odom["t"] >= t0) & (log.odom["t"] <= t1)
        xx, yy = log.odom["x"][mask], log.odom["y"][mask]
        distance = np.sum(np.hypot(np.diff(xx), np.diff(yy)))
        return float(distance / (log.odom["t"][mask][-1] - log.odom["t"][mask][0]))

    v1, v2 = segment_speed("S1"), segment_speed("S2")
    return {"dx_S1_m": dx1, "dx_S2_m": dx2, "v_S1": v1, "v_S2": v2,
            "ratio": dx1 / dx2 if abs(dx2) > 1e-12 else float("inf"),
            "tau_S1_ms": (float(tau) + dx1 / v1) * 1000.0,
            "tau_S2_ms": (float(tau) + dx2 / v2) * 1000.0}


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    points_L = np.atleast_2d(np.asarray(points_L, dtype=float))
    t_rel = np.asarray(t_rel, dtype=float).reshape(-1)
    if points_L.shape[0] != t_rel.size:
        raise ValueError("points_L and t_rel must have the same number of points")
    t_meas = float(t0) + t_rel
    x_i, y_i, yaw_i = interp_pose(t_meas, odom)
    x_0, y_0, yaw_0 = interp_pose(float(t0), odom)
    p_b_i = frames.transform(calib["T_B_L"], points_L)
    p_w = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw_i), p_b_i)
    p_w[:, 0] += x_i
    p_w[:, 1] += y_i
    p_b_0 = np.einsum("nij,nj->ni", lib_rot_z_batch(-np.asarray(yaw_0)),
                      p_w - np.array([float(x_0), float(y_0), 0.0]))
    return p_b_0


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    return cam["t_meas"]


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
