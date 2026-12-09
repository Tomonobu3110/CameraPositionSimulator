"""電源配線の自動計画。

体育館の壁をなぞった一次元の「周長座標」上でカメラを扱うことで、以下の制約を素直に実現する。

  ① 1つの電源タップにつき最大4台まで給電する
  ② タップの位置は、その台数分のカメラの(周長座標上の)真ん中
  ③ ケーブルは壁沿い(体育館の矩形の辺)にしか配線しない
  ④ 撮影対象から最も遠い角をまたぐ配線はしない
  ⑤ 1F/2Fは別系統(同じタップで1Fと2Fを混在させない)

手順:
  1. 体育館の4隅のうち、撮影対象の中心から最も遠い角を「禁止角」として選ぶ。
  2. 体育館の外周(周長 P = 2*(width+depth))を、禁止角を起点にほどいて
     0〜P の一次元座標(adjusted arc-length)にする。禁止角自身は座標0とPの両端にあたるため、
     この座標系上で連続する区間を扱う限り、禁止角をまたぐことは原理的に起こらない。
  3. 1F/2Fそれぞれのカメラ群を、この座標でソートして4台ずつ連続する塊に分ける(⑤⑤①)。
  4. 各塊の電源タップ位置は、塊内カメラの座標の平均(≒真ん中)を壁上の点に戻して求める(②)。
  5. タップ↔各カメラの配線は、両者の座標の間にある辺の角(コーナー)を経由する折れ線として求める(③)。
"""
import numpy as np


def seg_point(s, w, d):
    """体育館の周長座標 s([0, 2w+2d)) を壁上の点 (x,y) に変換する。

    経路: (0,0)→(w,0)[下辺] →(w,d)[右辺] →(0,d)[上辺] →(0,0)[左辺]。
    """
    p = 2 * (w + d)
    s = s % p
    if s <= w:
        return (s, 0.0)
    s -= w
    if s <= d:
        return (w, s)
    s -= d
    if s <= w:
        return (w - s, d)
    s -= w
    return (0.0, d - s)


def seg_s(x, y, w, d, eps=1e-6):
    """壁上の点 (x,y) を周長座標 s に変換する(逆変換)。"""
    if abs(y) < eps:
        return x
    if abs(x - w) < eps:
        return w + y
    if abs(y - d) < eps:
        return w + d + (w - x)
    if abs(x) < eps:
        return w + d + w + (d - y)
    raise ValueError(f"({x}, {y}) は体育館の壁(矩形の辺)上にありません")


def corner_breakpoints(w, d):
    """4隅の周長座標。seg_point/seg_s の区分点と対応する。"""
    return [0.0, w, w + d, 2 * w + d]


def far_corner(gym_w, gym_d, target_xy):
    """撮影対象の中心から最も遠い体育館の角と、その周長座標を返す。"""
    corners = [(0.0, 0.0), (gym_w, 0.0), (gym_w, gym_d), (0.0, gym_d)]
    s_list = corner_breakpoints(gym_w, gym_d)
    cx, cy = target_xy
    i = int(np.argmax([np.hypot(x - cx, y - cy) for x, y in corners]))
    return corners[i], s_list[i]


def wall_path(s_a, s_b, corner_s, w, d):
    """禁止角(corner_s)を起点とした補正後座標 s_a, s_b(いずれも[0, P)、s_a<=s_b)の間を、
    体育館の壁沿いにたどった折れ線(経由する角を含む)を返す。"""
    p = 2 * (w + d)
    raw_a = (corner_s + s_a) % p
    forward_len = s_b - s_a
    pts_s = [raw_a]
    for bp in corner_breakpoints(w, d):
        rel = (bp - raw_a) % p
        if 0 < rel < forward_len:
            pts_s.append(raw_a + rel)
    pts_s.append(raw_a + forward_len)
    return [seg_point(s, w, d) for s in pts_s]


def compute_power_plan(gym_w, gym_d, target_xy, cam_defs, groups, group_size=4):
    """gym_w, gym_d: 体育館の幅・奥行き。target_xy: 撮影対象エリア中心(x,y)。
    cam_defs: {camera_id: {"x":, "y":, ...}}。groups: {camera_id: "1F"/"2F"}。

    戻り値: {"far_corner_xy": (x,y), "1F": [tap, ...], "2F": [tap, ...]}
    tap = {"id", "floor", "xy", "cameras": [{"id", "path": [(x,y), ...], "length"}]}
    """
    p = 2 * (gym_w + gym_d)
    corner_xy, corner_s = far_corner(gym_w, gym_d, target_xy)

    def adjusted_s(cid):
        c = cam_defs[cid]
        return (seg_s(c["x"], c["y"], gym_w, gym_d) - corner_s) % p

    result = {"far_corner_xy": corner_xy}
    for floor in ("1F", "2F"):
        ids = sorted((cid for cid in cam_defs if groups[cid] == floor), key=adjusted_s)
        taps = []
        for k in range(0, len(ids), group_size):
            chunk = ids[k:k + group_size]
            s_vals = {cid: adjusted_s(cid) for cid in chunk}
            s_mean = float(np.mean(list(s_vals.values())))
            tap_xy = seg_point((corner_s + s_mean) % p, gym_w, gym_d)
            cameras = []
            for cid in chunk:
                s = s_vals[cid]
                lo, hi = (s, s_mean) if s <= s_mean else (s_mean, s)
                path = wall_path(lo, hi, corner_s, gym_w, gym_d)
                if s > s_mean:
                    path = list(reversed(path))  # camera -> tap の向きに揃える(常に先頭がカメラ側)
                cameras.append({"id": cid, "path": path, "length": abs(s_mean - s)})
            taps.append({"id": f"PWR_{floor}_{len(taps) + 1:02d}", "floor": floor,
                         "xy": tap_xy, "cameras": cameras})
        result[floor] = taps
    return result
