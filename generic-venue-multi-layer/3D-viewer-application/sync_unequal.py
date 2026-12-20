"""同期(TC)ケーブル配線の自動計画(等長制約なし版)。

sync.py との違い(詳細は SYNC_WIRING_UNEQUAL_DESIGN.md 参照):
  - sync.py の「グループ内は段数・モデル・ケーブル規格長が完全に同一」という等長配線の
    制約を撤廃する。目的関数は「使用機材・ケーブル総量の最小化」(sync.pyの「3グループ
    成立のみが目的」とは異なる)。
  - フロア(グループ)ごとに独立配線、STAGE0・Lockit・共有在庫・壁沿い実距離モデルは
    sync.py と同じ(stage0_edge/place_stage0をそのまま再利用)。
  - 枝ごとに木の深さが違ってよい: 1台の分配器が、何台かのカメラに直結しつつ、
    別の何台かは次段の分配器を経由する、という混在構造を許容する。

アルゴリズム(フロアごと、マルチパス貪欲グルーピング):
  1. 全カメラをアイテムとして開始する。
  2. アイテムを周長座標(best_cut_sでカット)でソートし、lan.pyのgroup_by_distance_strict
     と同じ貪欲グルーピングを1パス実行する(容量上限=在庫中の最大実効分配数、距離上限=
     全員がカメラのパス(カメラ→分配器の直結区間)なら`recommended_camera_cable_len`、
     それ以外(分配器→分配器・STAGE0→分配器の区間)なら在庫中の最長ケーブル規格)。
     ただし在庫・距離が尽きてもエラーにはしない(§の通り)。
  3. 2台以上まとまったチャンクは新しい分配器1台に集約して1アイテムにする。1台しか
     まとまらなかったチャンク(浮いたアイテム)はそのまま次のパスに持ち越す。
  4. アイテムが1個になるまで2〜3を繰り返す。最後の1個がそのフロアの根(STAGE0直結)。
  5. 誰も集約できないパスがあれば、そのパスに限り距離上限を無視して容量上限だけで
     強制集約する(無限ループ防止。不足分はケーブル選定時にlength_shortfallとして記録)。

`recommended_camera_cable_len`(カメラ-分配器間の推奨最大長)導入の経緯:
  カメラ-分配器間・分配器-分配器間を区別せず在庫最長(例: 30m)まで許すと、現場で頻繁に
  扱うカメラ直結ケーブルの大半が、フロア内のごく一部の遠距離ケースに引っ張られて不要に
  長い規格になりがち(詳細はSYNC_WIRING_UNEQUAL_DESIGN.md §9参照)。カメラ直結だけ
  より短い上限(推奨値)で先に細かくグルーピングし、分配器同士を束ねる上位パスは
  在庫最長まで許すことで、カメラ直結ケーブルを極力その推奨長以内に収めつつ、
  上位の「背骨」部分だけ長尺ケーブル(・購入による延長)を許容する設計にする。
"""
from collections import Counter

from power import project_to_rect, seg_point, seg_s, wall_path
from sync import (best_cut_s, choose_cable, effective_fanout, place_stage0, use_cable,
                   use_splitter)


def group_by_distance_loose(order, s_of, drop_of, group_size, max_len):
    """周長座標でソート済みのインデックス列(order)を、容量上限(group_size)・距離上限
    (max_len)の範囲内で貪欲にチャンク分けする(lan.pyのgroup_by_distance_strictと同じ
    考え方)。strict版と違い、1台だけでもmax_lenを超える場合もエラーにせず、そのまま
    1台だけのチャンクとして返す(呼び出し側で「浮いたアイテム」として次パスに持ち越す
    判断に使う)。"""
    groups = []
    i, n = 0, len(order)
    while i < n:
        best_end = i + 1
        for end in range(i + 1, min(i + group_size, n) + 1):
            chunk = order[i:end]
            s_vals = [s_of[idx] for idx in chunk]
            s_mean = sum(s_vals) / len(s_vals)
            lengths = [abs(s_mean - s) + drop_of[idx] for s, idx in zip(s_vals, chunk)]
            if max(lengths) <= max_len:
                best_end = end
            else:
                break
        groups.append(order[i:best_end])
        i = best_end
    return groups


def assign_splitter(count, model_catalog, splitter_remaining, splitter_usage, splitter_overage):
    """countを満たす最小の在庫モデルを1台消費して返す(lan.pyのassign_hubと同じ「無駄に
    大きいモデルを使わない」考え方)。在庫が尽きていても選択は止めず、超過として記録する
    (sync.pyのuse_splitterを使うため、lan.pyのような即エラーにはしない)。
    model_catalog: ports昇順にソート済み。"""
    for m in model_catalog:
        if effective_fanout(m["ports"]) >= count:
            use_splitter(m["name"], 1, splitter_remaining, splitter_usage, splitter_overage)
            return m["name"], m["ports"]
    raise AssertionError(f"{count}台を収容できるモデルがカタログにありません(group_sizeの"
                          "上限設定と矛盾しています)。")


def build_floor_tree(cam_ids, cam_xy, w, d, ox, oy, corner_s, floor_id,
                      model_catalog, splitter_remaining, splitter_usage, splitter_overage,
                      cable_inventory, cable_usage, cable_overage, length_shortfall,
                      leaf_max_len):
    """1フロア分のカメラから、マルチパス貪欲グルーピングで木を組み立てる。

    leaf_max_len: 全員がカメラのパス(カメラ→分配器の直結区間)で使う距離上限
    (`recommended_camera_cable_len`、在庫最長以下)。分配器→分配器のパスは常に
    在庫最長(full_max_len)を使う(モジュールdocstring参照)。

    戻り値: root。root["kind"]=="camera"(フロアにカメラが1台しかない場合)または
    "device"。"device"の場合: {"kind":"device","id","xy","name","ports",
    "children":[{"item","length","path"}, ...]}。"item"は再帰的に同じ形(カメラは
    {"kind":"camera","id","xy"})。
    """
    p = 2 * (w + d)
    items = [{"kind": "camera", "id": cid, "xy": cam_xy[cid]} for cid in cam_ids]
    group_size = max(effective_fanout(m["ports"]) for m in model_catalog)
    full_max_len = max(e["length_m"] for e in cable_inventory)
    pass_idx = 0

    while len(items) > 1:
        pass_idx += 1
        is_leaf_pass = all(it["kind"] == "camera" for it in items)
        max_len = leaf_max_len if is_leaf_pass else full_max_len
        s_of, drop_of = {}, {}
        for idx, it in enumerate(items):
            p_local, drop = project_to_rect(it["xy"][0] - ox, it["xy"][1] - oy, w, d)
            s_of[idx] = (seg_s(*p_local, w, d) - corner_s) % p
            drop_of[idx] = drop
        order = sorted(range(len(items)), key=lambda idx: s_of[idx])

        groups = group_by_distance_loose(order, s_of, drop_of, group_size, max_len)
        if all(len(g) == 1 for g in groups) and len(items) > 1:
            # 誰ともマージできない(全員が距離上限でも届かない距離に孤立)。容量上限
            # だけで強制的にまとめる(距離の不足分は後段のchoose_cableでlength_shortfall
            # として記録される)。
            groups = group_by_distance_loose(order, s_of, drop_of, group_size, float("inf"))

        new_items = []
        for grp in groups:
            if len(grp) == 1:
                new_items.append(items[grp[0]])
                continue
            s_vals = [s_of[idx] for idx in grp]
            s_mean = sum(s_vals) / len(s_vals)
            dev_local = seg_point((corner_s + s_mean) % p, w, d)
            dev_xy = (dev_local[0] + ox, dev_local[1] + oy)
            children = []
            for idx in grp:
                it = items[idx]
                s = s_of[idx]
                lo, hi = (s, s_mean) if s <= s_mean else (s_mean, s)
                path_local = wall_path(lo, hi, corner_s, w, d)
                if s > s_mean:
                    path_local = list(reversed(path_local))
                path = [it["xy"]] + [(px + ox, py + oy) for px, py in path_local]
                length = abs(s_mean - s) + drop_of[idx]
                children.append({"item": it, "length": length, "path": path})
            name, ports = assign_splitter(len(grp), model_catalog, splitter_remaining,
                                           splitter_usage, splitter_overage)
            new_items.append({
                "kind": "device",
                "id": f"SYNCU_{floor_id}_P{pass_idx}_{len(new_items) + 1:02d}",
                "xy": dev_xy, "name": name, "ports": ports, "children": children,
            })
        items = new_items

    root = items[0] if items else None
    if root is not None and root["kind"] == "camera":
        # フロアにカメラが1台しかない場合、分配器無しでカメラ自身がSTAGE0直結になることは
        # できないため、最小の分配器1台を挟む(STAGE0は必ず分配器を介して接続する)。
        s = 0.0
        name, ports = assign_splitter(1, model_catalog, splitter_remaining,
                                       splitter_usage, splitter_overage)
        root = {"kind": "device", "id": f"SYNCU_{floor_id}_P0_01", "xy": root["xy"],
                "name": name, "ports": ports,
                "children": [{"item": root, "length": 0.0, "path": [root["xy"], root["xy"]]}]}

    # 各区間(デバイス→子)の実距離に対して、個別に最小のケーブル規格を選ぶ(等長共有しない)。
    def assign_cables(device):
        for child in device["children"]:
            entry, over, shortfall = choose_cable(child["length"], cable_inventory)
            use_cable(entry, 1, cable_usage, cable_overage)
            child["required_max_m"] = child["length"]
            child["cable_len_m"] = entry["length_m"]
            child["over_inventory"] = over
            child["length_shortfall_m"] = shortfall
            if shortfall > 0:
                to_label = child["item"]["id"] if child["item"]["kind"] == "camera" else child["item"]["id"]
                length_shortfall.append({"group": floor_id, "from": device["id"], "to": to_label,
                                         "required_m": child["length"], "longest_available_m": entry["length_m"],
                                         "shortfall_m": shortfall})
            if child["item"]["kind"] == "device":
                assign_cables(child["item"])

    if root is not None:
        assign_cables(root)
    return root


def compute_sync_unequal_plan(floors, cam_defs, sync_constraints):
    """floors/cam_defs/sync_constraintsはsync.compute_sync_planと同じ形。

    戻り値: {
      "stage0": {"name","ports","xy","floor"},
      "groups": {floor_id: {"root": device_or_camera, "corner_xy": (x,y)}},
      "inventory_usage": {"splitters": {name:count}, "cables": {length_m:count}},
      "inventory_overage": {"splitters": {name:over}, "cables": {length_m:over}},
      "length_shortfall": [{"group","from","to","required_m","longest_available_m","shortfall_m"}, ...],
      "max_cable_len_m": 在庫カタログに存在する最長のケーブル規格長 [m],
    }

    sync_constraints["recommended_camera_cable_len"](任意、省略時は在庫最長をそのまま使う):
    カメラ→分配器の直結区間だけに適用する推奨最大長 [m]。分配器→分配器・STAGE0→分配器の
    区間には適用しない(モジュールdocstring参照)。在庫最長を超える値を指定しても在庫最長に
    丸める。
    """
    model_catalog = sorted(
        [{"name": e["name"], "ports": e["ports"]} for e in sync_constraints["splitter_inventory"]],
        key=lambda m: m["ports"])
    splitter_remaining = {e["name"]: e["count"] for e in sync_constraints["splitter_inventory"]}
    cable_inventory = sorted(
        [{"length_m": e["length_m"], "remaining": e["count"]} for e in sync_constraints["cable_inventory"]],
        key=lambda e: e["length_m"])
    full_max_len = max(e["length_m"] for e in cable_inventory)
    recommended = sync_constraints.get("recommended_camera_cable_len")
    leaf_max_len = min(recommended, full_max_len) if recommended is not None else full_max_len

    splitter_usage, splitter_overage = {}, {}
    cable_usage, cable_overage = {}, {}
    length_shortfall = []

    group_order = sorted(floors.keys(),
                          key=lambda fid: -len([c for c in cam_defs.values() if c["floor"] == fid]))

    groups_result = {}
    group_root_xy = {}
    floor_geom = {}
    for floor_id in group_order:
        finfo = floors[floor_id]
        wp = finfo["wiring_perimeter"]
        w, d, ox, oy = wp["width"], wp["depth"], wp["x"], wp["y"]
        p = 2 * (w + d)

        cam_ids = [cid for cid, c in cam_defs.items() if c["floor"] == floor_id]
        if not cam_ids:
            continue
        cam_xy = {cid: (cam_defs[cid]["x"], cam_defs[cid]["y"]) for cid in cam_ids}

        raw_s_values = [seg_s(*project_to_rect(cam_xy[cid][0] - ox, cam_xy[cid][1] - oy, w, d)[0], w, d)
                         for cid in cam_ids]
        corner_s = best_cut_s(raw_s_values, p)
        floor_geom[floor_id] = (w, d, ox, oy, corner_s)

        root = build_floor_tree(cam_ids, cam_xy, w, d, ox, oy, corner_s, floor_id,
                                 model_catalog, splitter_remaining, splitter_usage, splitter_overage,
                                 cable_inventory, cable_usage, cable_overage, length_shortfall,
                                 leaf_max_len)
        group_root_xy[floor_id] = root["xy"]

        cut_local = seg_point(corner_s, w, d)
        groups_result[floor_id] = {"root": root, "corner_xy": (cut_local[0] + ox, cut_local[1] + oy)}

    stage0_info, per_floor_edge = place_stage0(
        floors, floor_geom, group_root_xy, model_catalog, splitter_remaining,
        splitter_usage, splitter_overage, cable_inventory, cable_usage, cable_overage, length_shortfall)
    for floor_id, edge in per_floor_edge.items():
        groups_result[floor_id]["stage0_edge"] = edge

    return {
        "stage0": stage0_info,
        "groups": groups_result,
        "inventory_usage": {"splitters": splitter_usage, "cables": cable_usage},
        "inventory_overage": {"splitters": splitter_overage, "cables": cable_overage},
        "length_shortfall": length_shortfall,
        "max_cable_len_m": max(e["length_m"] for e in cable_inventory),
    }
