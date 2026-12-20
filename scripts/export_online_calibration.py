from pathlib import Path
import sys
import numpy as np

def latest_row(path):
    # Ignore comments and any unfinished row being appended by OpenVINS.
    lines = Path(path).read_text().splitlines(keepends=True)
    for line in reversed(lines):
        if not line.endswith("\n") or not line.strip() or line.lstrip().startswith("#"):
            continue
        try:
            a = np.array([float(x) for x in line.split()])
        except ValueError:
            continue
        if len(a) < 19 or not np.isfinite(a).all():
            continue
        n = int(a[18])
        if n >= 1 and a[18] == n and len(a) >= 19 + 15*n:
            return a, n
    raise RuntimeError("No complete OpenVINS state row found")

def camera_to_imu(q_jpl, p_imu_in_cam):
    q = np.asarray(q_jpl, dtype=float)
    norm = np.linalg.norm(q)
    if norm < 1e-12:
        raise ValueError("Invalid calibration quaternion")
    x, y, z, w = q / norm
    v = np.array([x, y, z])
    S = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    # OpenVINS uses JPL quaternions for its internal IMU-to-camera rotation.
    R_itoC = (2*w*w - 1)*np.eye(3) - 2*w*S + 2*np.outer(v, v)
    T = np.eye(4)
    T[:3, :3] = R_itoC.T
    T[:3, 3] = -R_itoC.T @ p_imu_in_cam
    return T

def export(path):
    row, n = latest_row(path)
    print(f"# Candidate estimate at IMU time {row[0]:.6f} s")
    for i in range(n):
        start = 19 + 15*i
        q = row[start+8:start+12]
        p = row[start+12:start+15]
        T = camera_to_imu(q, p)
        print(f"cam{i}:")
        print("  T_imu_cam:")
        for values in T:
            print("    - [" + ", ".join(f"{v:.9f}" for v in values) + "]")
        print(f"  timeshift_cam_imu: {row[17]:.9f}")

if __name__ == "__main__":
    export(sys.argv[1])
