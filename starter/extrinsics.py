"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)
    lidar = log.lidar
    cen = scan_centers(lidar, calib["pole_radius"])
    scan_t = lidar["scan_stamp"][cen["scan_id"]]
    use_l = (scan_t >= t0) & (scan_t <= t1)
    ids_l = cen["pole_id"][use_l].astype(int)
    c_l = cen["c_L"][use_l]
    ids_cam = log.camera["pole_id"].astype(int)
    use_c = (log.camera["t_meas"] >= t0) & (log.camera["t_meas"] <= t1)
    uv = np.column_stack((log.camera["u"][use_c], log.camera["v"][use_c]))
    ids_cam = ids_cam[use_c]

    lidar_ids = np.unique(ids_l)
    cam_ids = np.unique(ids_cam)
    common = np.intersect1d(lidar_ids, cam_ids)
    if common.size == 0:
        raise ValueError(f"no common poles in segment {segment}")
    c_mean = np.stack([c_l[ids_l == pid].mean(axis=0) for pid in common])
    uv_mean = np.stack([uv[ids_cam == pid].mean(axis=0) for pid in common])
    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    p_c = frames.transform(T_C_L, c_mean)
    uv_hat, valid = camera.project(calib["K"], p_c)
    keep = valid & np.isfinite(uv_mean).all(axis=1)
    return {
        "pole_id": common[keep],
        "Z": p_c[keep, 2],
        "du": uv_hat[keep, 0] - uv_mean[keep, 0],
        "dv": uv_hat[keep, 1] - uv_mean[keep, 1],
        "c_L": c_mean[keep],
        "uv_cam": uv_mean[keep],
    }


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z = np.asarray(Z, dtype=float).reshape(-1)
    du = np.asarray(du, dtype=float).reshape(-1)
    valid = np.isfinite(Z) & np.isfinite(du) & (Z > 0)
    Z, du = Z[valid], du[valid]
    if Z.size < 2 or np.unique(Z).size < 2:
        raise ValueError("at least two distinct valid depths are required")
    A = np.column_stack((np.ones(Z.size), 1.0 / Z))
    a, b = np.linalg.lstsq(A, du, rcond=None)[0]
    theta = float(np.degrees(np.arctan(a / float(f))))
    d = float(b / float(f))
    if abs(d) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {"a_px": float(a), "b_px_m": float(b), "theta_deg": theta, "d_m": d, "kind": kind}


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    from copy import deepcopy

    residual = pole_residuals(log, calib, "S0")
    if init is None:
        init = classify_offset(residual["Z"], residual["du"], calib["K"][0, 0])
    theta0 = float(init["theta_deg"])
    d0 = float(init["d_m"])
    T_original = np.asarray(calib["T_B_L"], dtype=float)
    R_original = T_original[:3, :3]
    t_original = T_original[:3, 3]
    uv_cam = residual["uv_cam"]
    points_l = residual["c_L"]
    K = calib["K"]

    def evaluate(theta_deg, d_m):
        T_bl = frames.make_T(frames.rot_z(np.radians(theta_deg)) @ R_original,
                             t_original + np.array([0.0, d_m, 0.0]))
        T_cl = frames.lidar_to_camera_T(T_bl, calib["T_B_C"])
        p_c = frames.transform(T_cl, points_l)
        uv_hat, valid = camera.project(K, p_c)
        if not np.all(valid):
            return float("inf")
        return camera.reprojection_rmse(uv_cam, uv_hat)

    rms_before = evaluate(0.0, 0.0)
    theta_grid = np.linspace(theta0 - span_deg, theta0 + span_deg, 31)
    d_grid = np.linspace(d0 - span_m, d0 + span_m, 31)

    def search(thetas, ds):
        best = (float("inf"), 0.0, 0.0)
        for theta in thetas:
            for d in ds:
                score = evaluate(theta, d)
                if score < best[0]:
                    best = (score, float(theta), float(d))
        return best

    best = search(theta_grid, d_grid)
    theta_step = theta_grid[1] - theta_grid[0]
    d_step = d_grid[1] - d_grid[0]
    fine_thetas = np.linspace(best[1] - theta_step, best[1] + theta_step, 31)
    fine_ds = np.linspace(best[2] - d_step, best[2] + d_step, 31)
    best = search(fine_thetas, fine_ds)

    corrected = deepcopy(calib)
    corrected["T_B_L"] = frames.make_T(
        frames.rot_z(np.radians(best[1])) @ R_original,
        t_original + np.array([0.0, best[2], 0.0]),
    )
    info = {"theta_deg": best[1], "d_m": best[2],
            "rms_before_px": float(rms_before), "rms_after_px": float(best[0])}
    return corrected, info
