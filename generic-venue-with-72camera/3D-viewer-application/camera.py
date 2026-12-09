"""ピンホールカメラモデル(OpenCV規約: x=右, y=下, z=光軸前方)。

basketball-court-with-72camera/3D-viewer-application/camera.py と同一内容
(レンズの選択肢・内部パラメータ・被写界深度の計算式を完全に揃えるため)。
"""
import copy

import cv2
import numpy as np

# 選択できる焦点距離 [mm]: 16〜35mmは1mm刻み、その次は70〜400mmを10mm刻み
FOCALS = list(range(16, 36)) + list(range(70, 401, 10))
# 選択できるF値: F2.8〜F16 の1/3段
FNUMBERS = [2.8, 3.2, 3.5, 4.0, 4.5, 5.0, 5.6, 6.3, 7.1, 8.0, 9.0, 10.0, 11.0, 13.0, 14.0, 16.0]


def intrinsics(focal_mm, sensor_width_mm, width, height):
    """内部パラメータ行列 K。正方画素・主点は画像中心・歪みなしと仮定。"""
    f = focal_mm / sensor_width_mm * width  # [px]
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]], float)


def depth_of_field(focal_mm, f_number, focus_m, coc_mm):
    """被写界深度 (近点, 遠点) [m]。遠点が無限遠なら inf。"""
    f, s = focal_mm, focus_m * 1000
    H = f * f / (f_number * coc_mm) + f               # 過焦点距離 [mm]
    near = s * (H - f) / (H + s - 2 * f)
    far = s * (H - f) / (H - s) if H > s else float("inf")
    return near / 1000, far / 1000


def look_at(position, target, up=(0, 0, 1)):
    """外部パラメータ (R, t): ワールド点 Pw → カメラ点 Pc = R @ Pw + t。"""
    C = np.asarray(position, float)
    z = np.asarray(target, float) - C
    z /= np.linalg.norm(z)
    x = np.cross(z, up)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.vstack([x, y, z])
    return R, -R @ C


class Camera:
    def __init__(self, cam_id, position, target, K, size):
        self.id = cam_id
        self.position = np.asarray(position, float)
        self.K = K
        self.size = size  # (width, height)
        self.R, self.t = look_at(position, target)
        self.rvec, _ = cv2.Rodrigues(self.R)

    def with_K(self, K):
        """内部パラメータだけ差し替えたカメラ。"""
        cam = copy.copy(self)
        cam.K = K
        return cam

    def scaled(self, s):
        """表示用に解像度を s 倍したカメラ(Kのみ変わる)。"""
        cam = self.with_K(self.K.copy())
        cam.K[:2] *= s
        cam.size = (round(self.size[0] * s), round(self.size[1] * s))
        return cam

    def to_camera(self, Pw):
        return Pw @ self.R.T + self.t

    def project_segments(self, segs, near=0.05):
        """線分 (N,2,3) をスクリーン座標 (M,2,2) に投影。カメラ背後は near 面でクリップ。"""
        Pc = self.to_camera(segs.reshape(-1, 3)).reshape(-1, 2, 3)
        a, b = Pc[:, 0], Pc[:, 1]
        za, zb = a[:, 2], b[:, 2]
        keep = (za > near) | (zb > near)
        a, b, za, zb = a[keep], b[keep], za[keep], zb[keep]
        with np.errstate(divide="ignore", invalid="ignore"):
            ra = ((near - za) / (zb - za))[:, None]
            rb = ((near - zb) / (za - zb))[:, None]
        a, b = (np.where((za < near)[:, None], a + (b - a) * ra, a),
                np.where((zb < near)[:, None], b + (a - b) * rb, b))
        pts = np.stack([a, b], 1).reshape(-1, 1, 3)
        uv, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), self.K, None)  # 既にカメラ系
        return uv.reshape(-1, 2, 2)

    def angles(self):
        """光軸の方位角(+X基準・反時計回り)と俯角 [deg]。"""
        z = self.R[2]
        return np.degrees(np.arctan2(z[1], z[0])), np.degrees(np.arcsin(-z[2]))

    def fov(self):
        w, h = self.size
        f = self.K[0, 0]
        return np.degrees(2 * np.arctan(w / 2 / f)), np.degrees(2 * np.arctan(h / 2 / f))
