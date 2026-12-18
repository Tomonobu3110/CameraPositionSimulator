"""電源配線の自動計画(自由配置・複数フロア対応版)。

generic-venue-with-72camera/power.py との違い:
  - 体育館全体で1本だった壁ループを、フロアごとに独立したループ(wiring_perimeter)にした
    (1F/2F/3F...が物理的に別の手すり/壁に設置される多層会場向け)。
  - カメラは壁沿いとは限らない(自由配置)ため、カメラ位置からそのフロアのwiring_perimeterへの
    最近接点を求め、そこまでの垂直な「引き込み線(drop)」の長さを配線長に加える。
    カメラがちょうど境界線上にあれば drop=0 になり、壁沿い配置(旧版)と同じ結果になる。

制約:
  ① 1タップにつき最大4台、かつタップ→各カメラの配線長(壁沿い+引き込み線)は max_cable_len 以内
  ② タップ位置は、そのタップが担当するカメラ群の(周長座標上の)真ん中
  ③ 配線はそのフロアのwiring_perimeter(矩形の辺)に沿ってのみ(＋カメラまでの最短引き込み線)
  ④ フロアごとに、撮影対象から最も遠い角をまたぐ配線はしない
  ⑤ フロアが違えば別系統(同じタップでフロアをまたいで給電しない)

①の配線長制約のため、グルーピングは固定4台ずつの単純な分割ではなく、周長座標でソートした並びを
先頭から貪欲に伸ばしていき、「4台を超える」か「そのグループの誰か1台でも配線長がmax_cable_lenを
超える」直前で区切る方式にしている(group_by_distance)。そのため、カメラが密集している区間は
4台1タップ、離れている区間はそれより少ない台数で1タップ、というように自動的に調整される。

②のタップ位置が「カメラの列から離れない」ようにするには、各フロアの wiring_perimeter を
そのフロアの実際のカメラ位置にできるだけフィットした矩形にしておく必要がある(体育館全体の外壁の
矩形をそのまま使うと、壁から離れた位置にカメラがあるフロアではタップが大きくズレる)。
"""
import numpy as np


def seg_point(s, w, d):
    """矩形[0,w]x[0,d]の周長座標 s([0, 2w+2d)) を矩形境界上の点 (x,y) に変換する。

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
    """矩形境界上の点 (x,y) を周長座標 s に変換する(逆変換)。境界上にあることが前提。"""
    if abs(y) < eps:
        return x
    if abs(x - w) < eps:
        return w + y
    if abs(y - d) < eps:
        return w + d + (w - x)
    if abs(x) < eps:
        return w + d + w + (d - y)
    raise ValueError(f"({x}, {y}) は矩形の境界上にありません")


def corner_breakpoints(w, d):
    """4隅の周長座標。seg_point/seg_s の区分点と対応する。"""
    return [0.0, w, w + d, 2 * w + d]


def project_to_rect(x, y, w, d):
    """点(x,y)から矩形[0,w]x[0,d]の境界までの最近接点と距離を返す。

    点が境界上にあれば距離0(その点自身)。矩形の内外どちらにあっても、4辺それぞれへの
    垂線の足のうち最も近いものを採用する(壁沿い配置ならこれが常に距離0になる)。
    """
    xc, yc = min(max(x, 0.0), w), min(max(y, 0.0), d)
    candidates = [
        ((xc, 0.0), abs(y - 0.0) if 0 <= x <= w else np.hypot(x - xc, y)),
        ((xc, d), abs(y - d) if 0 <= x <= w else np.hypot(x - xc, y - d)),
        ((0.0, yc), abs(x - 0.0) if 0 <= y <= d else np.hypot(x, y - yc)),
        ((w, yc), abs(x - w) if 0 <= y <= d else np.hypot(x - w, y - yc)),
    ]
    return min(candidates, key=lambda c: c[1])


def far_corner(w, d, target_xy):
    """撮影対象の中心から最も遠い矩形の角と、その周長座標を返す。"""
    corners = [(0.0, 0.0), (w, 0.0), (w, d), (0.0, d)]
    s_list = corner_breakpoints(w, d)
    cx, cy = target_xy
    i = int(np.argmax([np.hypot(x - cx, y - cy) for x, y in corners]))
    return corners[i], s_list[i]


def wall_path(s_a, s_b, corner_s, w, d):
    """禁止角(corner_s)を起点とした補正後座標 s_a, s_b(いずれも[0, P)、s_a<=s_b)の間を、
    矩形の境界に沿ってたどった折れ線(経由する角を含む)を返す。

    経由する角が2つ以上ある場合、raw_a からの相対距離(rel)でソートしてから並べる必要がある
    (corner_breakpointsの配列順はそのままでは「経路上で先に通る順」になっていないため、
    ソートしないと角を飛び越えて壁の外に出たような折れ線になってしまう)。"""
    p = 2 * (w + d)
    raw_a = (corner_s + s_a) % p
    forward_len = s_b - s_a
    rels = sorted(rel for bp in corner_breakpoints(w, d)
                  if 0 < (rel := (bp - raw_a) % p) < forward_len)
    pts_s = [raw_a] + [raw_a + rel for rel in rels] + [raw_a + forward_len]
    return [seg_point(s, w, d) for s in pts_s]


def group_by_distance(ids_sorted, adjusted_s, drop, group_size, max_cable_len):
    """周長座標でソート済みのカメラ列を先頭から貪欲に伸ばし、「group_size台を超える」か
    「グループ内の誰か1台でも(タップ-カメラ間の)配線長がmax_cable_lenを超える」直前で
    区切っていく。どちらの条件も満たせず1台も追加できない(その1台だけでdropがmax_cable_lenを
    超えている)場合でも、最低1台は確保して先に進む(配線長が制約を超えたままになるが、
    壁から極端に離れたカメラを無限ループさせないためのフォールバック)。"""
    groups = []
    i, n = 0, len(ids_sorted)
    while i < n:
        best_end = i + 1
        for end in range(i + 1, min(i + group_size, n) + 1):
            chunk = ids_sorted[i:end]
            s_vals = [adjusted_s(cid) for cid in chunk]
            s_mean = sum(s_vals) / len(s_vals)
            lengths = [abs(s_mean - s) + drop[cid] for s, cid in zip(s_vals, chunk)]
            if max(lengths) <= max_cable_len:
                best_end = end
            else:
                break
        groups.append(ids_sorted[i:best_end])
        i = best_end
    return groups


def compute_power_plan(floors, target_xy, cam_defs, group_size=4, max_cable_len=5.0):
    """floors: {floor_id: {"height":, "wiring_perimeter": {"x","y","width","depth"}}} (順序保持)
    target_xy: 撮影対象エリア中心(x, y)。cam_defs: {camera_id: {"x","y","floor",...}}
    group_size: 1タップあたりの最大カメラ台数。max_cable_len: タップ-カメラ間の配線長の上限 [m]。

    戻り値: {floor_id: {"far_corner_xy": (x,y), "taps": [tap, ...]}, ...}
    tap = {"id","floor","xy","cameras": [{"id","path":[(x,y),...],"length","drop"}]}
    """
    result = {}
    for floor_id, finfo in floors.items():
        wp = finfo["wiring_perimeter"]
        w, d, ox, oy = wp["width"], wp["depth"], wp["x"], wp["y"]
        p = 2 * (w + d)
        corner_xy, corner_s = far_corner(w, d, (target_xy[0] - ox, target_xy[1] - oy))

        ids = [cid for cid, c in cam_defs.items() if c["floor"] == floor_id]
        proj, drop = {}, {}
        for cid in ids:
            c = cam_defs[cid]
            p_local, dist = project_to_rect(c["x"] - ox, c["y"] - oy, w, d)
            proj[cid], drop[cid] = p_local, dist

        def adjusted_s(cid):
            px, py = proj[cid]
            return (seg_s(px, py, w, d) - corner_s) % p

        ids_sorted = sorted(ids, key=adjusted_s)
        taps = []
        for chunk in group_by_distance(ids_sorted, adjusted_s, drop, group_size, max_cable_len):
            s_vals = {cid: adjusted_s(cid) for cid in chunk}
            s_mean = float(np.mean(list(s_vals.values())))
            tap_local = seg_point((corner_s + s_mean) % p, w, d)
            tap_xy = (tap_local[0] + ox, tap_local[1] + oy)
            cameras = []
            for cid in chunk:
                s = s_vals[cid]
                lo, hi = (s, s_mean) if s <= s_mean else (s_mean, s)
                path_local = wall_path(lo, hi, corner_s, w, d)
                if s > s_mean:
                    path_local = list(reversed(path_local))  # 常に「カメラ投影点 -> タップ」の向きに揃える
                c = cam_defs[cid]
                path = [(c["x"], c["y"])] + [(px + ox, py + oy) for px, py in path_local]
                cameras.append({"id": cid, "path": path, "length": abs(s_mean - s) + drop[cid], "drop": drop[cid]})
            taps.append({"id": f"PWR_{floor_id}_{len(taps) + 1:02d}", "floor": floor_id,
                         "xy": tap_xy, "cameras": cameras})
        result[floor_id] = {"far_corner_xy": (corner_xy[0] + ox, corner_xy[1] + oy), "taps": taps}
    return result
