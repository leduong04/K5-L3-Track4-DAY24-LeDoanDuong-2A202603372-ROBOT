"""Lời giải hợp nhất cảm biến và dự đoán trong mô phỏng 2D.

Đơn vị: mét, giây, radian. Mỗi thân hàm trong khối TODO được thay bằng
``NotImplementedError`` khi tạo bản học viên; các hàm vẫn nhập được độc lập.
"""
from __future__ import annotations

import numpy as np

from .world import hungarian_numpy, odom_cov, wrap

__all__ = [
    "ekf_predict", "beacon_update", "nis_statistic", "nees_statistic", "fuse_gyro",
    "interpolate_pose", "estimate_time_offset", "gate_and_associate", "predict_cv",
    "estimate_turn_rate", "predict_ctrv", "predict_static", "prediction_metrics",
    "innovation_whiteness", "cusum", "diagnose", "ci_heading", "retrodict", "cusum_delay",
]


def ekf_predict(x, P, ds, dtheta, cov=None):
    """Dự đoán pose Euler: tịnh tiến theo hướng đầu bước, sau đó quay.

    ``cov`` là hiệp phương sai 2×2 của (Δs, Δθ); mặc định dùng mô hình
    phương sai tăng theo quãng đường và góc quay trong ``world.odom_cov``.
    Trả pose và hiệp phương sai mới, không thay đổi đầu vào.
    """
    # BEGIN TODO 1
    x = np.asarray(x, float).ravel()
    P = np.asarray(P, float).reshape(3, 3)
    if cov is None:
        cov = odom_cov(ds, dtheta)
    cov = np.asarray(cov, float).reshape(2, 2)
    theta = x[2]
    c, s = float(np.cos(theta)), float(np.sin(theta))

    # Jacobian w.r.t. state
    F = np.array([[1, 0, -ds * s],
                  [0, 1,  ds * c],
                  [0, 0,  1]], float)

    # Control Jacobian
    G = np.array([[c, 0],
                  [s, 0],
                  [0, 1]], float)

    x_new = x.copy()
    x_new[0] += ds * c
    x_new[1] += ds * s
    x_new[2] = wrap(x_new[2] + dtheta)

    P_new = F @ P @ F.T + G @ cov @ G.T
    P_new = (P_new + P_new.T) / 2

    return x_new, P_new
    # END TODO 1


def beacon_update(x, P, z, beacon, R):
    """Cập nhật range–bearing tới beacon, wrap innovation và dùng dạng Joseph.

    Trả ``(x_mới, P_mới, innovation, S)``; không thực hiện gating để NIS
    còn phản ánh cả các innovation lớn. Beacon trùng pose không có bearing.
    """
    # BEGIN TODO 2
    x = np.asarray(x, float).ravel()
    P = np.asarray(P, float).reshape(3, 3)
    z = np.asarray(z, float).ravel()
    beacon = np.asarray(beacon, float).ravel()
    R = np.asarray(R, float).reshape(2, 2)

    dx = beacon[0] - x[0]
    dy = beacon[1] - x[1]
    r = np.hypot(dx, dy)
    q = dx * dx + dy * dy

    # Predicted measurement
    z_hat = np.array([r, float(np.arctan2(dy, dx) - x[2])])
    z_hat[1] = wrap(z_hat[1])

    # Innovation
    nu = z - z_hat
    nu[1] = wrap(nu[1])

    # Measurement Jacobian
    H = np.array([[-dx / r, -dy / r, 0],
                  [dy / q, -dx / q, -1]], float)

    # Innovation covariance
    S = H @ P @ H.T + R
    S = (S + S.T) / 2

    # Kalman gain
    K = np.linalg.solve(S, H @ P).T

    # Update
    x_new = x + K @ nu
    x_new[2] = wrap(x_new[2])

    # Joseph form
    I_KH = np.eye(3) - K @ H
    P_new = I_KH @ P @ I_KH.T + K @ R @ K.T
    P_new = (P_new + P_new.T) / 2

    return x_new, P_new, nu, S
    # END TODO 2


def nis_statistic(nu, S):
    """Tính νᵀS⁻¹ν; bearing của innovation đã được wrap ở bước cập nhật."""
    # BEGIN TODO 2
    nu = np.asarray(nu, float).ravel()
    S = np.asarray(S, float).reshape(2, 2)
    return float(nu @ np.linalg.solve(S, nu))
    # END TODO 2


def nees_statistic(error, P):
    """Tính NEES pose ba chiều sau khi đưa sai số hướng về [−π, π)."""
    # BEGIN TODO 2
    error = np.asarray(error, float).ravel()
    P = np.asarray(P, float).reshape(3, 3)
    error[2] = wrap(error[2])
    return float(error @ np.linalg.solve(P, error))
    # END TODO 2


def fuse_gyro(odom, gyro, use_gyro=True):
    """Giữ Δs bánh xe, tích phân gyro nội suy trên mỗi khoảng [t−dt, t].

    Tích phân hình thang dùng các mẫu ở trong khoảng và hai đầu nội suy.
    Phương sai được truyền qua trọng số của chính các mẫu gyro độc lập,
    kể cả khi hai đầu dùng chung một mẫu. ``use_gyro=False`` sao chép odometry.
    """
    # BEGIN TODO 3
    result = []
    gyro_t = np.asarray(gyro['t'], float)
    gyro_rate = np.asarray(gyro['rate'], float)
    gyro_var = float(gyro['variance'])

    for o in odom:
        t = float(o['t'])
        dt = float(o['dt'])
        t_start = t - dt

        new_o = dict(t=t, dt=dt, ds=float(o['ds']), dtheta=float(o['dtheta']),
                     cov=o['cov'].copy())

        if use_gyro:
            # Find gyro samples within [t_start, t]
            mask = (gyro_t >= t_start) & (gyro_t <= t)
            idx = np.where(mask)[0]

            if len(idx) >= 1:
                # Interpolate at endpoints
                def interp_rate(t_target):
                    i = np.searchsorted(gyro_t, t_target) - 1
                    i = max(0, min(i, len(gyro_t) - 2))
                    if gyro_t[i] == gyro_t[i + 1]:
                        return float(gyro_rate[i])
                    frac = (t_target - gyro_t[i]) / (gyro_t[i + 1] - gyro_t[i])
                    return float(gyro_rate[i] + frac * (gyro_rate[i + 1] - gyro_rate[i]))

                left_rate = interp_rate(t_start)
                right_rate = interp_rate(t)

                # Points for trapezoidal integration
                if len(idx) == 1:
                    # Only one gyro sample in interval, plus interpolated endpoints
                    rates = [left_rate, float(gyro_rate[idx[0]]), right_rate]
                    n_interval = 2  # two sub-intervals
                else:
                    # Multiple samples
                    rates = [left_rate]
                    for i in idx:
                        rates.append(float(gyro_rate[i]))
                    rates.append(right_rate)
                    n_interval = len(rates) - 1

                # Trapezoidal integration
                total = 0.0
                for i in range(n_interval):
                    total += (rates[i] + rates[i + 1]) / 2.0

                # The integration is over the full interval [t_start, t]
                # Each trapezoid covers (dt / n_interval) seconds
                segment_dt = dt / n_interval
                dtheta_int = total * segment_dt

                # Variance propagation: each sample contributes independently
                # Each trapezoid has variance gyro_var / 2 (average of two independent samples)
                # Actually trapezoidal rule variance for integral of independent samples
                # Var(∫g dt) = (segment_dt^2) * sum of variances at each point * weighting^2
                # For trapezoidal: end points weight 1/2, internal points weight 1
                # After simplification using trapezoidal weights
                var_sum = 0.0
                for i, r in enumerate(rates):
                    w = 1.0  # internal
                    if i == 0 or i == len(rates) - 1:
                        w = 0.5  # endpoint
                    var_sum += w**2
                dtheta_var = gyro_var * (dt / n_interval)**2 * var_sum

                new_o['dtheta'] = dtheta_int
                new_o['cov'] = np.array([[o['cov'][0, 0], 0],
                                        [0, dtheta_var]], float)

        result.append(new_o)

    return result
    # END TODO 3


def interpolate_pose(times, poses, t, nearest=False):
    """Nội suy vị trí tuyến tính, hướng theo cung ngắn; kẹp ngoài miền.

    ``nearest=True`` chọn mẫu gần nhất; khi bằng nhau chọn mẫu trước.
    """
    # BEGIN TODO 4
    times = np.asarray(times, float).ravel()
    poses = np.asarray(poses, float).reshape(-1, 3)
    t = float(t)

    # Clamp
    if t <= times[0]:
        return poses[0].copy()
    if t >= times[-1]:
        return poses[-1].copy()

    if nearest:
        idx = np.argmin(np.abs(times - t))
        # When equally close, prefer earlier
        if idx > 0 and abs(times[idx - 1] - t) == abs(times[idx] - t):
            idx = idx - 1
        return poses[idx].copy()

    # Find interval
    i = np.searchsorted(times, t) - 1
    i = max(0, min(i, len(times) - 2))
    t0, t1 = times[i], times[i + 1]
    alpha = (t - t0) / max(t1 - t0, 1e-12)

    # Linear interpolation for position
    pos = poses[i, :2] + alpha * (poses[i + 1, :2] - poses[i, :2])

    # Shortest-arc interpolation for heading
    dtheta = wrap(poses[i + 1, 2] - poses[i, 2])
    heading = wrap(poses[i, 2] + alpha * dtheta)

    return np.array([pos[0], pos[1], heading], float)
    # END TODO 4


def estimate_time_offset(data, taus=None):
    """Quét τ từ 0 đến 200 ms, trừ τ khỏi timestamp LiDAR và chấm NIS.

    Chỉ dùng odometry, beacon đã biết và số đo trước giây 18 của lượt 60 s,
    trước cửa sổ lỗi giữa lượt chạy và gồm lượt rẽ đầu để nhận dạng offset.
    Mỗi ứng viên chạy lại EKF tại thời điểm scan,
    chọn NIS trung bình nhỏ nhất (không gating). NIS/dof gần 1 dùng để
    kiểm nhất quán; chọn theo khoảng cách tới 1 có thể chọn sai offset khi
    nhiễu hữu hạn làm mọi ứng viên có NIS/dof dưới 1. Khác cách chọn
    «bản đồ sắc nét nhất» của ``time_offset.py`` đếm ô bị chiếm, cách này
    cần beacon và mô hình hiệp phương sai nhưng không cần dựng bản đồ.
    Không đọc ground truth, nhãn lỗi hoặc offset ẩn.
    """
    # BEGIN TODO 4
    if taus is None:
        taus = np.linspace(0, 0.2, 21)
    taus = np.asarray(taus, float).ravel()

    # Only use data before 18 s and include turn segments
    odom = data['odom']
    odom_trimmed = [o for o in odom if o['t'] <= 18.0]
    scans_trimmed = [s for s in data['scans'] if s['t'] - 0.2 <= 18.0]

    best_tau = 0.0
    best_mean_nis = float('inf')

    for tau in taus:
        # Run EKF with this tau
        x = data['initial_pose'].copy()
        P = data['initial_cov'].copy()
        gyro_fused = fuse_gyro(odom_trimmed, data['gyro'], use_gyro=True)
        nis_values = []
        j = 0
        for o in gyro_fused:
            start = o['t'] - o['dt']
            cursor = start
            while j < len(scans_trimmed) and scans_trimmed[j]['t'] - tau <= o['t'] + 1e-10:
                scan = scans_trimmed[j]
                st = scan['t'] - tau
                if st + 1e-9 < cursor or st < 0:
                    j += 1
                    continue
                fraction = max(0., (st - cursor) / o['dt'])
                if fraction:
                    x, P = ekf_predict(x, P, o['ds'] * fraction, o['dtheta'] * fraction, o['cov'] * fraction)
                cursor = st
                for bid, z in zip(scan['beacon_ids'], scan['z']):
                    x, P, nu, S = beacon_update(x, P, z, data['beacons'][int(bid)], scan['R'])
                    nis_values.append(nis_statistic(nu, S))
                j += 1
            fraction = max(0., (o['t'] - cursor) / o['dt'])
            if fraction:
                x, P = ekf_predict(x, P, o['ds'] * fraction, o['dtheta'] * fraction, o['cov'] * fraction)

        if len(nis_values) > 0:
            mean_nis = float(np.mean(nis_values))
            if mean_nis < best_mean_nis:
                best_mean_nis = mean_nis
                best_tau = float(tau)

    return best_tau
    # END TODO 4


def gate_and_associate(cost, gate=9.21):
    """Ghép track–detection bằng chi bình phương rồi Hungarian.

    ``cost`` là NIS; chỉ giá trị hữu hạn, không âm và ≤ ``gate`` được ghép.
    Dummy riêng cho mỗi hàng giúp tối đa số cặp hợp lệ trước khi giảm chi phí.
    Trả danh sách cặp chỉ số và hai danh sách chưa ghép, kể cả ma trận rỗng.
    """
    # BEGIN TODO 5
    cost = np.asarray(cost, float)
    n_rows, n_cols = cost.shape

    if n_rows == 0 or n_cols == 0:
        pairs = []
        rows_unmatched = list(range(n_rows))
        cols_unmatched = list(range(n_cols))
        return pairs, rows_unmatched, cols_unmatched

    # Valid entries: finite, non-negative, within gate
    valid = np.isfinite(cost) & (cost >= 0) & (cost <= gate)

    if not valid.any():
        return [], list(range(n_rows)), list(range(n_cols))

    # Build extended cost matrix with one dummy column per row
    # Invalid entries get a huge cost; dummy columns get a cost just above
    # the maximum valid cost so they're only used when no valid match exists.
    max_valid = float(np.max(cost[valid])) if valid.any() else 0.0
    dummy_cost = max(max_valid + 1.0, 1.0)
    big = max(dummy_cost * 10.0, 1e6)

    extended = np.full((n_rows, n_cols + n_rows), big, dtype=float)
    extended[:, :n_cols] = np.where(valid, cost, big)
    for i in range(n_rows):
        extended[i, n_cols + i] = dummy_cost

    row_idx, col_idx = hungarian_numpy(extended)

    pairs = []
    rows_matched = set()
    cols_matched = set()
    for r, c in zip(row_idx, col_idx):
        if c < n_cols and valid[r, c]:
            pairs.append((int(r), int(c)))
            rows_matched.add(r)
            cols_matched.add(c)

    rows_unmatched = sorted(set(range(n_rows)) - rows_matched)
    cols_unmatched = sorted(set(range(n_cols)) - cols_matched)

    return pairs, rows_unmatched, cols_unmatched
    # END TODO 5


def predict_cv(x4, times):
    """Dự đoán vị trí với trạng thái [x, y, vx, vy] và horizon tính bằng giây."""
    # BEGIN TODO 6
    x4 = np.asarray(x4, float).ravel()
    times = np.asarray(times, float).ravel()
    result = x4[:2] + times[:, None] * x4[2:]
    return result
    # END TODO 6


def estimate_turn_rate(history):
    """Ước lượng ω bằng hồi quy góc vận tốc đã unwrap của lịch sử track.

    Bỏ các mẫu đứng yên vì hướng của vận tốc gần không không xác định.
    """
    # BEGIN TODO 6
    if len(history) < 2:
        return 0.0

    history = sorted(history, key=lambda h: h[0])
    ts = []
    thetas = []
    for t, x in history:
        vx, vy = x[2], x[3]
        speed = np.hypot(vx, vy)
        if speed > 0.01:
            ts.append(float(t))
            thetas.append(float(np.arctan2(vy, vx)))

    if len(ts) < 2:
        return 0.0

    # Unwrap angles
    thetas = np.unwrap(thetas)
    ts = np.asarray(ts, float)

    # Linear regression: theta = theta0 + omega * t
    dt = ts - ts[0]
    dtheta = thetas - thetas[0]
    # Handle degenerate case
    var_t = np.var(dt)
    if var_t < 1e-12:
        return 0.0
    omega = float(np.sum(dt * dtheta) / np.sum(dt * dt))
    return omega
    # END TODO 6


def predict_ctrv(x4, times, omega=0.0):
    """Dự đoán quay đều; giới hạn ω→0 liên tục với mô hình CV."""
    # BEGIN TODO 6
    x4 = np.asarray(x4, float).ravel()
    times = np.asarray(times, float).ravel()
    omega = float(omega)
    x0, y0, vx, vy = x4
    v = np.hypot(vx, vy)
    heading = np.arctan2(vy, vx) if v > 1e-12 else 0.0

    if abs(omega) < 1e-10:
        return predict_cv(x4, times)

    result = np.zeros((len(times), 2), float)
    for i, t in enumerate(times):
        a = omega * t
        sin_a = np.sin(a)
        cos_a = np.cos(a)
        vx_rot = vx * cos_a - vy * sin_a
        vy_rot = vx * sin_a + vy * cos_a
        # Position from CTRV closed form
        result[i, 0] = x0 + (vx * sin_a + vy * (cos_a - 1)) / omega
        result[i, 1] = y0 + (vx * (1 - cos_a) + vy * sin_a) / omega
    return result
    # END TODO 6


def predict_static(x4, times):
    """Baseline giữ nguyên vị trí hiện tại ở mọi horizon."""
    # BEGIN TODO 6
    x4 = np.asarray(x4, float).ravel()
    times = np.asarray(times, float).ravel()
    return np.tile(x4[:2], (len(times), 1))
    # END TODO 6


def prediction_metrics(pred, gt, miss_threshold=0.5):
    """Trả ADE, FDE và miss theo sai số cuối quỹ đạo vượt ngưỡng mét.

    Chấp nhận một quỹ đạo N×2 hoặc một lô B×N×2; kết quả lấy trung bình lô.
    """
    # BEGIN TODO 6
    pred = np.asarray(pred, float)
    gt = np.asarray(gt, float)

    # Handle single trajectory
    if pred.ndim == 2:
        pred = pred[None, ...]
    if gt.ndim == 2:
        gt = gt[None, ...]

    ade_list = []
    fde_list = []
    miss_list = []
    for i in range(len(pred)):
        errors = np.linalg.norm(pred[i] - gt[i], axis=1)
        fde = float(errors[-1])
        ade = float(np.mean(errors))
        miss = float(fde > miss_threshold)
        ade_list.append(ade)
        fde_list.append(fde)
        miss_list.append(miss)

    return {'ade': float(np.mean(ade_list)), 'fde': float(np.mean(fde_list)),
            'miss': float(np.mean(miss_list))}
    # END TODO 6


def innovation_whiteness(nu, max_lag=20):
    """Tự tương quan chuẩn hoá sau trừ trung bình, không gồm lag 0.

    Với vector innovation, mỗi kênh được chuẩn hoá riêng rồi lấy trung bình
    tương quan. Dải tham chiếu ±1,96/√N; FAIL khi ít nhất 4/20 lag vượt dải.
    Chuỗi hằng có tương quan bằng 0. Đây là kiểm tra mô phỏng, không là chứng
    minh độc lập thống kê cho dữ liệu đã qua gating.
    """
    # BEGIN TODO 7
    nu = np.asarray(nu, float).ravel()

    # Handle constant or near-constant sequences
    if np.std(nu) < 1e-12 or len(nu) < max_lag + 2:
        return {'autocorrelation': np.zeros(max_lag).tolist(), 'outside': 0,
                'fraction_outside': 0.0, 'fail': False}

    # Remove mean
    nu_centered = nu - np.mean(nu)

    N = len(nu_centered)
    bound = 1.96 / np.sqrt(N)

    # Compute autocorrelation for lags 1..max_lag
    autocorr = np.zeros(max_lag)
    var = np.var(nu)
    for lag in range(1, max_lag + 1):
        ac = np.mean(nu_centered[lag:] * nu_centered[:-lag]) / max(var, 1e-12)
        autocorr[lag - 1] = ac

    outside = int(np.sum(np.abs(autocorr) > bound))

    return {'autocorrelation': autocorr.tolist(), 'outside': outside,
            'fraction_outside': outside / max_lag, 'fail': outside >= 4}
    # END TODO 7


def cusum(scores, nu=0.5, h=4.5):
    """CUSUM một phía g←max(0,g+s−ν); báo động tại mọi mẫu g>h."""
    # BEGIN TODO 7
    scores = np.asarray(scores, float).ravel()
    g = np.zeros(len(scores), float)
    alarms = np.zeros(len(scores), bool)

    for i, s in enumerate(scores):
        if i == 0:
            g[i] = max(0.0, s - nu)
        else:
            g[i] = max(0.0, g[i - 1] + s - nu)
        alarms[i] = bool(g[i] > h)

    return {'g': g.tolist(), 'alarms': alarms.tolist()}
    # END TODO 7


def diagnose(diag, method="cusum", h=4.5, window=20, return_trace=False):
    """Phân loại lỗi từ residual quan sát, không đọc nhãn hoặc ground truth.

    Ước lượng mức nền bằng median/MAD trong 10 giây đầu (tối đa 1/3 lượt).
    NIS cửa sổ dùng NIS beacon hai bậc tự do để báo động, rồi dùng residual
    chuẩn hoá để định vị cảm biến. CUSUM tích luỹ từng kênh residual.
    Onset là thời điểm báo động, không phải thời điểm lỗi thật.
    ``return_trace=True`` thêm các lần chuyển từ không báo sang báo của
    từng kênh, phục vụ đếm sự kiện báo giả thay vì chỉ đếm báo đầu tiên.
    """
    # BEGIN TODO 7
    t = np.asarray(diag['t'], float).ravel()
    nis = np.asarray(diag['nis'], float).ravel()

    channels = ['wheel_residual', 'gyro_residual', 'time_residual']
    labels = ['wheel_slip', 'gyro_drift', 'lidar_jump']
    residuals = {}
    for ch in channels:
        residuals[ch] = np.asarray(diag[ch], float).ravel()

    # Baseline: first 10 s (up to 1/3 of total)
    baseline_end = min(np.searchsorted(t, 10.0), len(t) // 3)
    baseline_end = max(baseline_end, 1)

    def normalize(res):
        """Return median/MAD normalized residual."""
        baseline = res[:baseline_end]
        med = float(np.median(baseline)) if len(baseline) else 0.0
        mad = float(np.median(np.abs(baseline - med))) if len(baseline) else 1.0
        mad = max(mad, 1e-12)
        return (res - med) / mad

    # Pre-compute normalized residuals and their max magnitude (after baseline)
    norm_residuals = {}
    max_res = {}
    for ch in channels:
        nr = normalize(residuals[ch])
        norm_residuals[ch] = nr
        max_res[ch] = float(np.max(np.abs(nr[baseline_end:])))

    fault = 'none'
    onset = None
    events = []

    if method == 'cusum':
        # Use CUSUM on NIS (centered at 2.0, the nominal value) to detect onset.
        nis_centered = nis - 2.0
        nis_result = cusum(nis_centered, nu=0.5, h=h)
        nis_alarms = np.asarray(nis_result['alarms'], bool)
        nis_alarm_idx = np.where(nis_alarms & (t >= 10.0))[0]

        if len(nis_alarm_idx) > 0:
            first_idx = int(nis_alarm_idx[0])
            onset = float(t[first_idx])

            # Classify by channel with largest normalized residual signal
            best_ch = max(channels, key=lambda c: max_res[c])
            if max_res[best_ch] > 0:
                fault = labels[channels.index(best_ch)]
            events.append({'fault': fault, 'onset': onset})

    else:  # NIS window method
        # Moving average of NIS
        nis_smooth = np.convolve(nis, np.ones(window) / window, mode='same')
        baseline_nis = nis[:baseline_end]
        threshold = float(np.mean(baseline_nis) + 3 * max(np.std(baseline_nis), 1.0))

        alarmed = nis_smooth > threshold
        alarm_idx = np.where(alarmed & (t >= 10.0))[0]

        if len(alarm_idx) > 0:
            first_idx = int(alarm_idx[0])
            onset = float(t[first_idx])

            # Classify by channel with largest normalized residual signal
            best_ch = max(channels, key=lambda c: max_res[c])
            if max_res[best_ch] > 0:
                fault = labels[channels.index(best_ch)]
            events.append({'fault': fault, 'onset': onset})

    result = {'fault': fault, 'onset': onset}
    if return_trace:
        result['events'] = events
    return result
    # END TODO 7


def ci_heading(theta_a, var_a, theta_b, var_b):
    """Covariance intersection hai heading có tương quan chưa biết.

    Tối thiểu phương sai CI vô hướng chọn nguồn chính xác hơn; khi phương
    sai bằng nhau chọn trọng số 1/2. Nội suy góc theo cung ngắn qua ±π.
    """
    # BEGIN BONUS
    raise NotImplementedError("BONUS chưa làm")
    # END BONUS


def retrodict(x, P, z, H, R, F, Q):
    """Cập nhật số đo trễ của mô hình tuyến tính x_hiện=F x_cũ+w.

    Khôi phục moment cũ từ F,Q; dùng hiệp phương sai chéo F P_cũ Hᵀ
    để cập nhật trực tiếp trạng thái hiện tại. Cần F khả nghịch và P−Q PSD.
    """
    # BEGIN BONUS
    raise NotImplementedError("BONUS chưa làm")
    # END BONUS


def cusum_delay(slopes, seed=0):
    """Đo độ trễ CUSUM trên mô phỏng residual chuẩn hoá trôi tuyến tính.

    Lỗi bắt đầu ở 10 s, lấy mẫu 10 Hz trong 120 s; dùng chung nhiễu cho
    các dốc để so sánh công bằng. Không phát hiện trả độ trễ vô cực.
    """
    # BEGIN BONUS
    raise NotImplementedError("BONUS chưa làm")
    # END BONUS
