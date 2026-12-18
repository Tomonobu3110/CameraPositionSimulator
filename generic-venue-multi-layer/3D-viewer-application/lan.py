"""LANケーブル配線・HUB自動配置の計画(フロア別・自由配置・在庫制約対応)。

power.py との関係:
  カメラ→HUBの配線(壁沿い経路＋引き込み線drop)・フロアごとの独立性は power.py の電源タップと
  全く同じモデルを使う(geometry関数 seg_point/seg_s/corner_breakpoints/project_to_rect/far_corner/
  wall_path を再利用)。電源タップと違い、HUBは有限の在庫(hub_inventory: 名前・ポート数・台数)から
  割り当てる必要がある。

制約:
  ① フロアが違えば別系統(カメラの配線は自分のフロアのHUB以外に接続しない)。
  ② 1HUBにつき、カメラ→HUBの配線長(壁沿い+引き込み線)は lan.max_cable_len 以内。
  ③ 1HUBに接続できるカメラ数は、割り当てられたHUBのポート数以内。
  ④ 在庫(hub_inventory)が尽きる、またはどの型も必要ポート数を満たせない場合は LanPlanError。
     power.py のような「それでも1台は確保して進める」フォールバックは採用しない(即エラー)。

処理の流れ(フロアごと):
  1. power.py と同じ投影・周長座標化・far_corner回避でカメラをソートする。
  2. 在庫の最大ポート数を上限としてカメラをグルーピングする(group_by_distance_strict。
     1台でも配線長が max_cable_len を超えたら即エラー)。
  3. 各グループについて「必要ポート数(カメラ数)を満たす最小の在庫」を割り当てる
     (無駄に大きいHUBを使わない)。
"""
from power import far_corner, project_to_rect, seg_point, seg_s, wall_path


class LanPlanError(Exception):
    """LAN配線・HUB在庫の制約を満たせない場合に発生する。"""


def group_by_distance_strict(ids_sorted, adjusted_s, drop, group_size, max_cable_len):
    """power.group_by_distance と同じ貪欲グルーピングだが、1台だけでも配線長が
    max_cable_len を超える場合はフォールバックせず LanPlanError を発生させる。"""
    groups = []
    i, n = 0, len(ids_sorted)
    while i < n:
        best_end = None
        for end in range(i + 1, min(i + group_size, n) + 1):
            chunk = ids_sorted[i:end]
            s_vals = [adjusted_s(cid) for cid in chunk]
            s_mean = sum(s_vals) / len(s_vals)
            lengths = [abs(s_mean - s) + drop[cid] for s, cid in zip(s_vals, chunk)]
            if max(lengths) <= max_cable_len:
                best_end = end
            else:
                break
        if best_end is None:
            raise LanPlanError(
                f"camera {ids_sorted[i]} の配線長が lan.max_cable_len({max_cable_len}m) を超えています"
                "(HUBをこれ以上近づけられません)。")
        groups.append(ids_sorted[i:best_end])
        i = best_end
    return groups


def assign_hub(required_ports, inventory):
    """inventory: [{"name","ports","remaining"}, ...](ports昇順)から、required_ports以上の
    ポート数を持ち在庫が残っている最小の型を1台消費して返す。無ければ LanPlanError。"""
    for entry in inventory:
        if entry["ports"] >= required_ports and entry["remaining"] > 0:
            entry["remaining"] -= 1
            return entry["name"], entry["ports"]
    stock = ", ".join(f"{e['name']}({e['ports']}p)x{e['remaining']}" for e in inventory)
    raise LanPlanError(
        f"必要ポート数 {required_ports} を満たすHUBの在庫がありません(在庫: {stock})。")


def compute_lan_plan(floors, target_xy, cam_defs, hub_inventory, max_cable_len=30.0):
    """floors: {floor_id: {"height":, "wiring_perimeter": {...}}}(順序保持)。
    target_xy: 撮影対象エリア中心。cam_defs: {camera_id: {"x","y","floor",...}}。
    hub_inventory: [{"name","ports","count"}, ...]。max_cable_len: カメラ→HUBの配線長上限 [m]。

    戻り値: {floor_id: {"far_corner_xy":, "hubs": [hub, ...]}, ...}
    hub = {"id","floor","name","ports","xy","cameras": [{"id","path","length","drop"}, ...]}
    """
    inventory = sorted(
        [{"name": e["name"], "ports": e["ports"], "remaining": e["count"]} for e in hub_inventory],
        key=lambda e: e["ports"])
    if not inventory:
        raise LanPlanError("lan.hub_inventory が空です。")
    group_size = max(e["ports"] for e in inventory)

    result = {}
    for floor_id, finfo in floors.items():
        wp = finfo["wiring_perimeter"]
        w, d, ox, oy = wp["width"], wp["depth"], wp["x"], wp["y"]
        p = 2 * (w + d)
        corner_xy, corner_s = far_corner(w, d, (target_xy[0] - ox, target_xy[1] - oy))

        ids = [cid for cid, c in cam_defs.items() if c["floor"] == floor_id]
        result[floor_id] = {"far_corner_xy": (corner_xy[0] + ox, corner_xy[1] + oy), "hubs": []}
        if not ids:
            continue

        proj, drop = {}, {}
        for cid in ids:
            c = cam_defs[cid]
            p_local, dist = project_to_rect(c["x"] - ox, c["y"] - oy, w, d)
            proj[cid], drop[cid] = p_local, dist

        def adjusted_s(cid):
            px, py = proj[cid]
            return (seg_s(px, py, w, d) - corner_s) % p

        ids_sorted = sorted(ids, key=adjusted_s)
        groups = group_by_distance_strict(ids_sorted, adjusted_s, drop, group_size, max_cable_len)

        hubs = []
        for idx, chunk in enumerate(groups):
            s_vals = {cid: adjusted_s(cid) for cid in chunk}
            s_mean = sum(s_vals.values()) / len(s_vals)
            hub_local = seg_point((corner_s + s_mean) % p, w, d)
            hub_xy = (hub_local[0] + ox, hub_local[1] + oy)
            cameras = []
            for cid in chunk:
                s = s_vals[cid]
                lo, hi = (s, s_mean) if s <= s_mean else (s_mean, s)
                path_local = wall_path(lo, hi, corner_s, w, d)
                if s > s_mean:
                    path_local = list(reversed(path_local))
                c = cam_defs[cid]
                path = [(c["x"], c["y"])] + [(px + ox, py + oy) for px, py in path_local]
                cameras.append({"id": cid, "path": path, "length": abs(s_mean - s) + drop[cid], "drop": drop[cid]})

            name, ports = assign_hub(len(chunk), inventory)
            hubs.append({"id": f"HUB_{name}_{floor_id}_{idx + 1:02d}", "floor": floor_id, "name": name,
                         "ports": ports, "xy": hub_xy, "cameras": cameras})
        result[floor_id]["hubs"] = hubs

    return result
