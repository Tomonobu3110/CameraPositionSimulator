"""自由配置・複数フロア対応ビューア。

タブ1「Placement / FOV」: 平面図でカメラを選ぶと、そのカメラから見た撮影対象エリア(赤)を描画する。
タブ2「Power Wiring」: フロアごとに独立した電源タップとケーブルルートを平面図上に表示する。
                       選択中のタップのケーブルだけ濃い色+配線長表示、他は目立たない色+長さ非表示。
タブ3「LAN Wiring」: フロアごとに独立したHUB(在庫から自動割当)とカメラ配線を平面図上に表示する
                     (操作感はタブ2と同様)。constraints.json の制約(配線長上限・HUB在庫)を
                     満たせない場合は右側にエラー内容を表示する。
タブ4「Sync Wiring」: TC発生器(Lockit)→共有0段目分配器→各グループ(フロア)専用の1段目以降の
                      カスケード→カメラ、という同期ケーブル配線を表示する(詳細はsync.py/
                      SYNC_WIRING_DESIGN.md参照)。在庫の本数超過・どの規格長も物理的に届かない
                      区間がある場合は、右側のパネルに赤字で表示する(エラー停止はしない)。
タブ5「Sync Wiring (Unequal)」: タブ4と同じSTAGE0構造だが、グループ内の等長配線の制約
                      (段数・モデル・ケーブル長の統一)を撤廃した版(詳細はsync_unequal.py/
                      SYNC_WIRING_UNEQUAL_DESIGN.md参照)。枝ごとに木の深さが異なってよく、
                      1台の分配器がカメラ直結と下位分配器への接続を混在させられる。

generic-venue-with-72camera/viewer.py との違い:
  - カメラの配置(x,y,フロア)はコンフィグで固定(自動生成・壁沿い前提ではないため、ビューア側で
    1F/2F切替のような編集機能は持たない。位置を変えたい場合はコンフィグ/scene.jsonを直接編集する)。
  - フロア数は2つ固定ではなく任意(1F/2F/3F...)。平面図の色分けはフロアの登場順に自動割当する。

操作:
  共通        : 上部のタブをクリック、または 1/2/3/4/5キーでタブ切替 / c=画像保存 / q,Esc=終了
  Placement/FOV: 平面図クリック=カメラ選択 / n,→=次 / p,←=前 / z,x=焦点距離 -/+ / a,s=F値 -/+
  Power Wiring : 平面図クリック=電源タップ選択 / n,→=次 / p,←=前
  LAN Wiring   : 平面図クリック=HUB選択 / n,→=次 / p,←=前
  Sync Wiring  : 平面図クリック=分配器選択 / n,→=次 / p,←=前
  Sync Wiring (Unequal): 平面図クリック=分配器選択 / n,→=次 / p,←=前
"""
import argparse
import json
import math
import os

import cv2
import numpy as np

from camera import FNUMBERS, FOCALS, depth_of_field, intrinsics
from lan import LanPlanError, compute_lan_plan
from power import compute_power_plan
from sync import compute_sync_plan
from sync_unequal import compute_sync_unequal_plan
from world import RED, World, floor_color

VIEW_W = 1024        # 右パネルの表示幅 [px]
PLAN_W = 560         # 平面図の幅 [px]
TAB_H = 36           # タブバーの高さ [px]
YELLOW = (0, 230, 255)
WHITE, GRAY_TXT = (235, 235, 235), (170, 170, 170)
FONT = cv2.FONT_HERSHEY_SIMPLEX
TABS = ["1: Placement / FOV", "2: Power Wiring", "3: LAN Wiring", "4: Sync Wiring",
        "5: Sync Wiring (Unequal)"]
DEFAULT_MAX_POWER_CABLE_LEN = 5.0   # configs/constraints.json が無い/値が無い場合の既定値 [m]
DEFAULT_MAX_LAN_CABLE_LEN = 30.0


def load_constraints(here):
    """configs/constraints.json があれば読み込み、{"power": {"max_cable_len":},
    "lan": {"max_cable_len":, "hub_inventory":}, "sync": {"splitter_inventory":, "cable_inventory":,
    "recommended_camera_cable_len":}} を返す。ファイルが無い/キーが無い場合は既定値を使う。
    "recommended_camera_cable_len"は任意(Noneなら未指定=在庫最長をそのまま使う。
    sync_unequal.compute_sync_unequal_plan参照)。"""
    path = os.path.join(here, "configs", "constraints.json")
    constraints = {"power": {"max_cable_len": DEFAULT_MAX_POWER_CABLE_LEN},
                   "lan": {"max_cable_len": DEFAULT_MAX_LAN_CABLE_LEN, "hub_inventory": []},
                   "sync": {"splitter_inventory": [], "cable_inventory": [],
                            "recommended_camera_cable_len": None}}
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            constraints.update(json.load(f))
    return constraints


def dim(color, factor=0.42):
    """選択されていないタップ/配線を少し目立たなくするための減光版の色。"""
    return tuple(int(c * factor) for c in color)


def draw_segments(img, uv, color, thick):
    h, w = img.shape[:2]
    uv = np.clip(uv, -1e6, 1e6).astype(np.int64)
    for (x1, y1), (x2, y2) in uv:
        ok, p1, p2 = cv2.clipLine((0, 0, w, h), (int(x1), int(y1)), (int(x2), int(y2)))
        if ok:
            cv2.line(img, p1, p2, color, thick, cv2.LINE_AA)


def render_view(world, cam_full, fnum):
    """ワールド → カメラ → スクリーン。"""
    cam = cam_full.scaled(VIEW_W / cam_full.size[0])
    w, h = cam.size
    img = np.full((h, w, 3), 40, np.uint8)
    for _, segs, color, thick in world.layers:
        draw_segments(img, cam.project_segments(segs), color, thick)

    uv = cam_full.project_segments(world.red).reshape(-1, 2)
    W, H = cam_full.size
    x0, y0 = uv.min(0)
    x1, y1 = uv.max(0)
    inside = x0 >= 0 and y0 >= 0 and x1 <= W and y1 <= H
    m = world.scene["camera_model"]
    focal = cam_full.K[0, 0] * m["sensor_width_mm"] / W
    dist = np.linalg.norm(cam_full.position - world.target)
    near, far = depth_of_field(focal, fnum, dist, m["coc_mm"])
    d = cam_full.to_camera(world.red.reshape(-1, 3))[:, 2]
    sharp = near <= d.min() and d.max() <= far
    yaw, pitch = cam_full.angles()
    hf, vf = cam_full.fov()
    p = cam_full.position
    cdef = world.cam_defs[cam_full.id]
    info = [f"{cam_full.id}  pos=({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) m  floor={cdef['floor']}  "
            f"dist={dist:.1f} m",
            f"yaw={yaw:.1f} deg  pitch(down)={pitch:.1f} deg  FOV={hf:.1f}x{vf:.1f} deg",
            f"target area bbox @{W}x{H}: {x1 - x0:.0f}x{y1 - y0:.0f} px  "
            + ("in frame" if inside else "OUT OF FRAME"),
            f"lens {focal:.0f}mm F{fnum:g}  DoF {near:.1f}-{far:.1f} m (target {d.min():.1f}-{d.max():.1f} m)  "
            + ("in focus" if sharp else "PARTLY OUT OF FOCUS")]
    ok = [True, True, inside, sharp]
    img[:12 + 24 * len(info)] //= 3
    for i, t in enumerate(info):
        cv2.putText(img, t, (12, 26 + 24 * i), FONT, 0.55, (255, 255, 255) if ok[i] else RED, 1, cv2.LINE_AA)
    return img


def render_power_info(tap, flat_taps, w):
    """選択中タップの詳細(カメラ別の配線長・合計)と、全タップの一覧(選択中を強調)を表示するパネル。"""
    sel_id = tap["id"] if tap else None
    rows = []  # (text, color, highlight_bg)
    if tap is None:
        rows.append(("(no power tap)", GRAY_TXT, False))
    else:
        rows.append((f"{tap['id']}   floor={tap['floor']}   cameras={len(tap['cameras'])}", WHITE, False))
        rows.append((f"tap position: ({tap['xy'][0]:.2f}, {tap['xy'][1]:.2f}) m", WHITE, False))
        rows.append(("", WHITE, False))
        total = 0.0
        for c in sorted(tap["cameras"], key=lambda c: c["id"]):
            rows.append((f"  {c['id']:<10s} cable length = {c['length']:5.2f} m  (drop {c['drop']:.2f} m)",
                         WHITE, False))
            total += c["length"]
        rows.append(("", WHITE, False))
        rows.append((f"total cable length (this tap): {total:.2f} m", WHITE, False))

    rows.append(("", WHITE, False))
    rows.append((f"All power taps ({len(flat_taps)}):", GRAY_TXT, False))
    for t in flat_taps:
        is_sel = t["id"] == sel_id
        text = f"  {t['id']:<14s} floor={t['floor']:<4s} pos=({t['xy'][0]:6.2f}, {t['xy'][1]:6.2f}) m"
        rows.append((text, YELLOW if is_sel else WHITE, is_sel))
    return render_rows(rows, w)


def render_rows(rows, w):
    """text は通常の文字列の他、[(segment_text, x_offset_px), ...] も渡せる(列として
    固定x座標に描画する。Hersheyフォントはプロポーショナルのため、文字列をスペースで
    揃えても実際の描画位置は揃わない。列を揃えたい箇所はtext_colsで幅を計算し、
    固定ピクセル位置を使う)。"""
    line_h = 24
    h = 30 + line_h * len(rows)
    img = np.full((h, w, 3), 40, np.uint8)
    for i, (text, color, hl) in enumerate(rows):
        y = 26 + line_h * i
        if hl:
            cv2.rectangle(img, (4, y - 17), (w - 4, y + 7), (70, 70, 30), -1)
        if isinstance(text, list):
            for seg_text, x in text:
                cv2.putText(img, seg_text, (12 + x, y), FONT, 0.55, color, 1, cv2.LINE_AA)
        else:
            cv2.putText(img, text, (12, y), FONT, 0.55, color, 1, cv2.LINE_AA)
    return img


def text_col_offsets(columns, gap_px=14, scale=0.55, thickness=1):
    """columns: [[col0の全文字列(見出し含む)], [col1の全文字列], ...]。
    各列の最大描画幅(cv2.getTextSizeベース、プロポーショナルフォントの実幅)から、
    列ごとの開始x座標(px、先頭列=0起点)を返す。"""
    offsets = []
    x = 0
    for values in columns:
        offsets.append(x)
        width = max(cv2.getTextSize(v, FONT, scale, thickness)[0][0] for v in values)
        x += width + gap_px
    return offsets


def cable_length_buckets(lengths, bucket=5.0):
    """lengths(配線長のリスト)を bucket[m]刻みの区間(0-5, 5-10, ...]に集計し、
    [(区間上限, 本数), ...] を返す(空なら [])。各区間は上限を含む(5.0mちょうどは0-5側)。"""
    if not lengths:
        return []
    n_buckets = max(1, math.ceil(max(lengths) / bucket))
    counts = [0] * n_buckets
    for length in lengths:
        idx = max(0, math.ceil(length / bucket) - 1) if length > 0 else 0
        counts[min(idx, n_buckets - 1)] += 1
    return [((i + 1) * bucket, counts[i]) for i in range(n_buckets)]


def render_lan_info(hub, flat_hubs, lan_plan, lan_error, w):
    """選択中HUBの詳細(カメラ別/バックボーンの配線長)と、全HUBの一覧を表示するパネル。
    lan_error が設定されていれば(在庫不足・配線長超過など)、そのエラー内容を表示する。"""
    sel_id = hub["id"] if hub else None
    rows = []
    if lan_error:
        rows.append(("LAN plan error:", RED, False))
        msg = str(lan_error)
        for i in range(0, len(msg), 70):
            rows.append((f"  {msg[i:i + 70]}", RED, False))
        rows.append(("", WHITE, False))
        rows.append(("(constraints.json の lan.max_cable_len / lan.hub_inventory を調整してください)",
                      GRAY_TXT, False))
        return render_rows(rows, w)

    if hub is None:
        rows.append(("(no hub)", GRAY_TXT, False))
    else:
        rows.append((f"{hub['id']}   floor={hub['floor']}   type={hub['name']}({hub['ports']}p)   "
                      f"cameras={len(hub['cameras'])}", WHITE, False))
        rows.append((f"hub position: ({hub['xy'][0]:.2f}, {hub['xy'][1]:.2f}) m", WHITE, False))
        rows.append(("", WHITE, False))
        total = 0.0
        for c in sorted(hub["cameras"], key=lambda c: c["id"]):
            rows.append((f"  {c['id']:<10s} cable length = {c['length']:5.2f} m  (drop {c['drop']:.2f} m)",
                         WHITE, False))
            total += c["length"]
        if hub["cameras"]:
            rows.append(("", WHITE, False))
            rows.append((f"total cable length (this hub): {total:.2f} m", WHITE, False))

    all_lengths = [c["length"] for h in flat_hubs for c in h["cameras"]]
    buckets = cable_length_buckets(all_lengths)
    if buckets:
        rows.append(("", WHITE, False))
        rows.append((f"cable length tally, all {len(all_lengths)} cameras (5m buckets):", GRAY_TXT, False))
        lo = 0.0
        for hi, count in buckets:
            rows.append((f"  {lo:5.1f}-{hi:4.1f}m : {count:3d} cables", WHITE, False))
            lo = hi

    rows.append(("", WHITE, False))
    rows.append((f"All hubs ({len(flat_hubs)}):", GRAY_TXT, False))
    for h in flat_hubs:
        is_sel = h["id"] == sel_id
        text = (f"  {h['id']:<20s} floor={h['floor']:<4s} type={h['name']:<9s} "
                f"pos=({h['xy'][0]:6.2f}, {h['xy'][1]:6.2f}) m")
        rows.append((text, YELLOW if is_sel else WHITE, is_sel))
    return render_rows(rows, w)


def flatten_sync_devices(sync_plan):
    """sync_plan から、選択・クリック対象になる全デバイス(0段目+各グループの各段)を
    1本のリストにする(Lockitは短いケーブルでSTAGE0のすぐ隣に同居するだけなので、別個の
    デバイスとしては扱わない)。各要素: {"id","xy","group"(0段目はNone),"stage"(0段目=0),
    "name","ports","device"(元のdevice dict。0段目はNone),"in_edge"(このデバイスへの
    入力側の区間情報。0段目はNone)}。"""
    flat = [
        {"id": "STAGE0", "xy": sync_plan["stage0"]["xy"], "group": None, "stage": 0,
         "name": sync_plan["stage0"]["name"], "ports": sync_plan["stage0"]["ports"],
         "device": None, "in_edge": None},
    ]
    for floor_id, g in sync_plan["groups"].items():
        for stage_idx, devices in enumerate(g["stage_devices"]):
            model = g["stage_sequence"][stage_idx]
            in_edge = g["edges"][stage_idx]
            for dev in devices:
                flat.append({"id": dev["id"], "xy": dev["xy"], "group": floor_id, "stage": stage_idx + 1,
                            "name": model["name"], "ports": model["ports"], "device": dev, "in_edge": in_edge})
    return flat


def flatten_sync_unequal_devices(plan):
    """sync_unequal plan から、選択・クリック対象になる全デバイス(STAGE0+各グループの
    木に現れる全分配器)を1本のリストにする。各要素: {"id","xy","group"(STAGE0はNone),
    "name","ports","device"(元のdevice dict。STAGE0はNone),"in_edge"(このデバイスへの
    入力側の区間情報。STAGE0はNone)}。"""
    flat = [
        {"id": "STAGE0", "xy": plan["stage0"]["xy"], "group": None,
         "name": plan["stage0"]["name"], "ports": plan["stage0"]["ports"],
         "device": None, "in_edge": None},
    ]

    def walk(device, floor_id, in_edge):
        flat.append({"id": device["id"], "xy": device["xy"], "group": floor_id,
                      "name": device["name"], "ports": device["ports"],
                      "device": device, "in_edge": in_edge})
        for child in device["children"]:
            if child["item"]["kind"] == "device":
                walk(child["item"], floor_id, child)

    for floor_id, g in plan["groups"].items():
        walk(g["root"], floor_id, g["stage0_edge"])
    return flat


def render_sync_unequal_info(item, flat_devices, plan, w):
    """選択中デバイスの詳細(配下への配線長。カメラ直結/下位分配器のどちらでもよい)と、
    在庫の使用量・超過(本数・長さ不足)、全デバイスの一覧を表示するパネル。"""
    sel_id = item["id"] if item else None
    rows = []

    usage = plan["inventory_usage"]
    overage = plan["inventory_overage"]
    shortfalls = plan["length_shortfall"]
    rows.append(("inventory usage:", GRAY_TXT, False))
    rows.append(("  splitters: " + ", ".join(f"{n}x{c}" for n, c in usage["splitters"].items()), WHITE, False))
    rows.append(("  cables:    " + ", ".join(f"{ln:g}m x{c}" for ln, c in usage["cables"].items()), WHITE, False))
    if overage["splitters"] or overage["cables"]:
        rows.append(("", WHITE, False))
        rows.append(("INVENTORY EXCEEDED (need to purchase more):", RED, False))
        for name, over in overage["splitters"].items():
            rows.append((f"  splitter {name}: {over} over stock", RED, False))
        for ln, over in overage["cables"].items():
            rows.append((f"  cable {ln:g}m: {over} over stock", RED, False))
    if shortfalls:
        rows.append(("", WHITE, False))
        rows.append(("CABLE TOO SHORT (no catalog length reaches this far):", RED, False))
        for sf in shortfalls:
            rows.append((f"  {sf['group']} {sf['from']}->{sf['to']}: needs {sf['required_m']:.1f}m, "
                         f"longest available {sf['longest_available_m']:g}m "
                         f"(short by {sf['shortfall_m']:.1f}m)", RED, False))
    rows.append(("", WHITE, False))

    if item is None:
        rows.append(("(no device)", GRAY_TXT, False))
    else:
        group_label = item["group"] or "(shared, feeds all groups)"
        rows.append((f"{item['id']}   group={group_label}   "
                      f"type={item['name']}({item['ports']}p)", WHITE, False))
        rows.append((f"position: ({item['xy'][0]:.2f}, {item['xy'][1]:.2f}) m", WHITE, False))
        if item["id"] == "STAGE0":
            rows.append(("incoming cable: n/a (lockit)", WHITE, False))
            edges = [g["stage0_edge"] for g in plan["groups"].values()]
            longest = max(edges, key=lambda e: e["required_max_m"])
            flag = "" if longest["length_shortfall_m"] <= 0 else f"  SHORT BY {longest['length_shortfall_m']:.1f}m"
            is_red = (longest["length_shortfall_m"] > 0
                      or longest["cable_len_m"] > plan["max_cable_len_m"])
            rows.append((f"outgoing cable: {longest['cable_len_m']:g}m "
                         f"(max required {longest['required_max_m']:.2f}m){flag}",
                         RED if is_red else WHITE, False))
            rows.append(("", WHITE, False))
            for floor_id, g in plan["groups"].items():
                e = g["stage0_edge"]
                flag = "" if e["length_shortfall_m"] <= 0 else f"  SHORT BY {e['length_shortfall_m']:.1f}m"
                rows.append((f"  {g['root']['id']} ({floor_id}): cable {e['cable_len_m']:g}m "
                             f"(required {e['required_max_m']:.2f}m){flag}",
                             RED if e["length_shortfall_m"] > 0 else WHITE, False))
        if item["in_edge"] is not None:
            e = item["in_edge"]
            flag = "" if e["length_shortfall_m"] <= 0 else f"  SHORT BY {e['length_shortfall_m']:.1f}m"
            rows.append((f"incoming cable: {e['cable_len_m']:g}m (required {e['required_max_m']:.2f}m)"
                         f"{flag}", RED if e["length_shortfall_m"] > 0 else WHITE, False))
        dev = item["device"]
        if dev is not None:
            if dev["children"]:
                longest = max(dev["children"], key=lambda c: c["length"])
                flag = "" if longest["length_shortfall_m"] <= 0 else f"  SHORT BY {longest['length_shortfall_m']:.1f}m"
                is_red = (longest["length_shortfall_m"] > 0
                          or longest["cable_len_m"] > plan["max_cable_len_m"])
                rows.append((f"outgoing cable: {longest['cable_len_m']:g}m "
                             f"(max required {longest['length']:.2f}m){flag}",
                             RED if is_red else WHITE, False))
            rows.append(("", WHITE, False))
            for child in sorted(dev["children"], key=lambda c: c["item"]["id"]):
                kind = "camera" if child["item"]["kind"] == "camera" else "splitter"
                flag = "" if child["length_shortfall_m"] <= 0 else f"  SHORT BY {child['length_shortfall_m']:.1f}m"
                rows.append((f"  {child['item']['id']:<18s} ({kind:<8s}) {child['length']:5.2f}m "
                             f"cable={child['cable_len_m']:g}m{flag}",
                             RED if child["length_shortfall_m"] > 0 else WHITE, False))

    rows.append(("", WHITE, False))
    header_label = f"All sync devices ({len(flat_devices)}):"
    id_vals = [header_label] + [d["id"] for d in flat_devices]
    group_vals = ["group"] + [d["group"] or "-" for d in flat_devices]
    type_vals = ["type"] + [d["name"] for d in flat_devices]
    x_id, x_group, x_type, x_pos = text_col_offsets([id_vals, group_vals, type_vals, ["pos"]])
    rows.append(([(header_label, x_id), ("group", x_group), ("type", x_type), ("pos", x_pos)],
                 GRAY_TXT, False))
    for d in flat_devices:
        is_sel = d["id"] == sel_id
        cols = [(d["id"], x_id), (d["group"] or "-", x_group), (d["name"], x_type),
                (f"({d['xy'][0]:6.2f}, {d['xy'][1]:6.2f}) m", x_pos)]
        rows.append((cols, YELLOW if is_sel else WHITE, is_sel))
    return render_rows(rows, w)


def render_sync_info(item, flat_devices, sync_plan, w):
    """選択中デバイスの詳細(配下への配線長・合計)と、在庫の使用量・超過(本数・長さ不足)、
    全デバイスの一覧を表示するパネル。"""
    sel_id = item["id"] if item else None
    rows = []

    usage = sync_plan["inventory_usage"]
    overage = sync_plan["inventory_overage"]
    shortfalls = sync_plan["length_shortfall"]
    rows.append(("inventory usage:", GRAY_TXT, False))
    rows.append(("  splitters: " + ", ".join(f"{n}x{c}" for n, c in usage["splitters"].items()), WHITE, False))
    rows.append(("  cables:    " + ", ".join(f"{ln:g}m x{c}" for ln, c in usage["cables"].items()), WHITE, False))
    if overage["splitters"] or overage["cables"]:
        rows.append(("", WHITE, False))
        rows.append(("INVENTORY EXCEEDED (need to purchase more):", RED, False))
        for name, over in overage["splitters"].items():
            rows.append((f"  splitter {name}: {over} over stock", RED, False))
        for ln, over in overage["cables"].items():
            rows.append((f"  cable {ln:g}m: {over} over stock", RED, False))
    if shortfalls:
        rows.append(("", WHITE, False))
        rows.append(("CABLE TOO SHORT (no catalog length reaches this far):", RED, False))
        for sf in shortfalls:
            rows.append((f"  {sf['group']} {sf['from']}->{sf['to']}: needs {sf['required_m']:.1f}m, "
                         f"longest available {sf['longest_available_m']:g}m "
                         f"(short by {sf['shortfall_m']:.1f}m)", RED, False))
    rows.append(("", WHITE, False))

    if item is None:
        rows.append(("(no device)", GRAY_TXT, False))
    else:
        group_label = item["group"] or "(shared, feeds all groups)"
        rows.append((f"{item['id']}   group={group_label}   stage={item['stage']}   "
                      f"type={item['name']}({item['ports']}p)", WHITE, False))
        rows.append((f"position: ({item['xy'][0]:.2f}, {item['xy'][1]:.2f}) m", WHITE, False))
        if item["id"] == "STAGE0":
            rows.append(("incoming cable: n/a (lockit)", WHITE, False))
            edges0 = [g["edges"][0] for g in sync_plan["groups"].values()]
            longest = max(edges0, key=lambda e: e["required_max_m"])
            flag = "" if longest["length_shortfall_m"] <= 0 else f"  SHORT BY {longest['length_shortfall_m']:.1f}m"
            is_red = (longest["length_shortfall_m"] > 0
                      or longest["cable_len_m"] > sync_plan["max_cable_len_m"])
            rows.append((f"outgoing cable: {longest['cable_len_m']:g}m "
                         f"(required {longest['required_max_m']:.2f}m){flag}",
                         RED if is_red else WHITE, False))
            rows.append(("", WHITE, False))
            for floor_id, g in sync_plan["groups"].items():
                e = g["edges"][0]  # stage0 -> その グループの1段目
                stage1_id = g["stage_devices"][0][0]["id"]
                flag = "" if e["length_shortfall_m"] <= 0 else f"  SHORT BY {e['length_shortfall_m']:.1f}m"
                rows.append((f"  {stage1_id} ({floor_id}): cable {e['cable_len_m']:g}m "
                             f"(required {e['required_max_m']:.2f}m){flag}",
                             RED if e["length_shortfall_m"] > 0 else WHITE, False))
        if item["in_edge"] is not None:
            e = item["in_edge"]
            flag = "" if e["length_shortfall_m"] <= 0 else f"  SHORT BY {e['length_shortfall_m']:.1f}m"
            rows.append((f"incoming cable: {e['cable_len_m']:g}m (required {e['required_max_m']:.2f}m)"
                         f"{flag}", RED if e["length_shortfall_m"] > 0 else WHITE, False))
        if item["group"] is not None:
            e_out = sync_plan["groups"][item["group"]]["edges"][item["stage"]]
            flag = "" if e_out["length_shortfall_m"] <= 0 else f"  SHORT BY {e_out['length_shortfall_m']:.1f}m"
            is_red = (e_out["length_shortfall_m"] > 0
                      or e_out["cable_len_m"] > sync_plan["max_cable_len_m"])
            rows.append((f"outgoing cable: {e_out['cable_len_m']:g}m "
                         f"(required {e_out['required_max_m']:.2f}m){flag}",
                         RED if is_red else WHITE, False))
        dev = item["device"]
        if dev is not None:
            rows.append(("", WHITE, False))
            for mid in sorted(dev["members"]):
                rows.append((f"  {mid:<16s} {dev['lengths'][mid]:5.2f} m", WHITE, False))

    rows.append(("", WHITE, False))
    header_label = f"All sync devices ({len(flat_devices)}):"
    id_vals = [header_label] + [d["id"] for d in flat_devices]
    group_vals = ["group"] + [d["group"] or "-" for d in flat_devices]
    stage_vals = ["stage"] + [str(d["stage"]) for d in flat_devices]
    type_vals = ["type"] + [d["name"] for d in flat_devices]
    x_id, x_group, x_stage, x_type, x_pos = text_col_offsets(
        [id_vals, group_vals, stage_vals, type_vals, ["pos"]])
    rows.append(([(header_label, x_id), ("group", x_group), ("stage", x_stage),
                  ("type", x_type), ("pos", x_pos)], GRAY_TXT, False))
    for d in flat_devices:
        is_sel = d["id"] == sel_id
        cols = [(d["id"], x_id), (d["group"] or "-", x_group), (str(d["stage"]), x_stage),
                (d["name"], x_type), (f"({d['xy'][0]:6.2f}, {d['xy'][1]:6.2f}) m", x_pos)]
        rows.append((cols, YELLOW if is_sel else WHITE, is_sel))
    return render_rows(rows, w)


class Plan:
    """平面図(上=+Y)。"""

    def __init__(self, world):
        self.world = world
        g = world.gym
        pts = np.array([[c["x"], c["y"]] for c in world.cam_defs.values()] + [(0, 0), (g["width"], g["depth"])])
        self.lo, hi = pts.min(0) - 1.5, pts.max(0) + 1.5
        self.s = PLAN_W / (hi - self.lo)[0]
        self.h = int((hi - self.lo)[1] * self.s)

    def px(self, xy):
        xy = np.asarray(xy, float)
        return np.stack([(xy[..., 0] - self.lo[0]) * self.s, self.h - (xy[..., 1] - self.lo[1]) * self.s], -1)

    def _background(self):
        img = np.full((self.h, PLAN_W, 3), 30, np.uint8)
        for _, segs, color, thick in self.world.layers:
            for a, b in self.px(segs[:, :, :2]):
                cv2.line(img, tuple(map(int, a)), tuple(map(int, b)), color, 1 if thick < 3 else 2, cv2.LINE_AA)
        return img

    def render(self, sel, cam, ids):
        img = self._background()
        c = self.px(cam.position[:2])
        for u in (0, cam.size[0]):                     # 画像左右端の視線を平面に投影(水平画角)
            ray = cam.R.T @ np.linalg.solve(cam.K, [u, cam.size[1] / 2, 1])
            end = self.px(cam.position[:2] + ray[:2] / np.linalg.norm(ray[:2]) * 60)
            cv2.line(img, tuple(map(int, c)), tuple(map(int, end)), YELLOW, 1, cv2.LINE_AA)
        for i, cid in enumerate(ids):
            cd = self.world.cam_defs[cid]
            p = tuple(map(int, self.px((cd["x"], cd["y"]))))
            cv2.circle(img, p, 5, self.world.floor_color_of(cid), -1, cv2.LINE_AA)
            if i == sel:
                cv2.circle(img, p, 9, YELLOW, 2, cv2.LINE_AA)
        return img

    def render_power(self, power_plan, flat_taps, sel_idx):
        img = self._background()
        for cid, cd in self.world.cam_defs.items():    # カメラは淡い点として背景に表示
            bright = self.world.floor_color_of(cid)
            p = tuple(map(int, self.px((cd["x"], cd["y"]))))
            cv2.circle(img, p, 4, dim(bright, 0.55), -1, cv2.LINE_AA)
            cv2.circle(img, p, 4, bright, 1, cv2.LINE_AA)

        for floor_id in self.world.floor_order:
            fc = tuple(map(int, self.px(power_plan[floor_id]["far_corner_xy"])))
            cv2.drawMarker(img, fc, RED, cv2.MARKER_TILTED_CROSS, 12, 1)   # そのフロアの配線禁止角

        sel_id = flat_taps[sel_idx]["id"] if flat_taps and 0 <= sel_idx < len(flat_taps) else None
        for floor_id in self.world.floor_order:
            bright = floor_color(self.world.floor_order.index(floor_id))
            for tap in power_plan[floor_id]["taps"]:
                is_sel = tap["id"] == sel_id
                color, thick = (bright, 3) if is_sel else (dim(bright), 1)
                for route in tap["cameras"]:
                    pts = [tuple(map(int, self.px(p))) for p in route["path"]]
                    for a, b in zip(pts[:-1], pts[1:]):
                        cv2.line(img, a, b, color, thick, cv2.LINE_AA)
                    if is_sel:
                        mid = pts[len(pts) // 2]
                        cv2.putText(img, f"{route['length']:.1f}m", (mid[0] + 4, mid[1] - 4),
                                    FONT, 0.4, WHITE, 1, cv2.LINE_AA)
                        cam_p = pts[0]  # path は常に camera -> tap の向き
                        cv2.circle(img, cam_p, 7, bright, -1, cv2.LINE_AA)
                        cv2.circle(img, cam_p, 10, YELLOW, 2, cv2.LINE_AA)
                tp = tuple(map(int, self.px(tap["xy"])))
                cv2.drawMarker(img, tp, bright, cv2.MARKER_SQUARE, 10 if is_sel else 8, 2)
                if is_sel:
                    cv2.drawMarker(img, tp, YELLOW, cv2.MARKER_SQUARE, 16, 2)
        return img

    def render_lan(self, lan_plan, flat_hubs, sel_idx):
        img = self._background()
        for cid, cd in self.world.cam_defs.items():    # カメラは淡い点として背景に表示
            bright = self.world.floor_color_of(cid)
            p = tuple(map(int, self.px((cd["x"], cd["y"]))))
            cv2.circle(img, p, 4, dim(bright, 0.55), -1, cv2.LINE_AA)
            cv2.circle(img, p, 4, bright, 1, cv2.LINE_AA)
        if lan_plan is None:
            return img

        for floor_id in self.world.floor_order:
            fc = tuple(map(int, self.px(lan_plan[floor_id]["far_corner_xy"])))
            cv2.drawMarker(img, fc, RED, cv2.MARKER_TILTED_CROSS, 12, 1)

        sel_id = flat_hubs[sel_idx]["id"] if flat_hubs and 0 <= sel_idx < len(flat_hubs) else None

        for floor_id in self.world.floor_order:
            bright = floor_color(self.world.floor_order.index(floor_id))
            for hub in lan_plan[floor_id]["hubs"]:
                is_sel = hub["id"] == sel_id
                color, thick = (bright, 3) if is_sel else (dim(bright), 1)
                for route in hub["cameras"]:
                    pts = [tuple(map(int, self.px(p))) for p in route["path"]]
                    for a, b in zip(pts[:-1], pts[1:]):
                        cv2.line(img, a, b, color, thick, cv2.LINE_AA)
                    if is_sel:
                        mid = pts[len(pts) // 2]
                        cv2.putText(img, f"{route['length']:.1f}m", (mid[0] + 4, mid[1] - 4),
                                    FONT, 0.4, WHITE, 1, cv2.LINE_AA)
                        cam_p = pts[0]  # path は常に camera -> hub の向き
                        cv2.circle(img, cam_p, 7, bright, -1, cv2.LINE_AA)
                        cv2.circle(img, cam_p, 10, YELLOW, 2, cv2.LINE_AA)
                hp = tuple(map(int, self.px(hub["xy"])))
                cv2.drawMarker(img, hp, bright, cv2.MARKER_SQUARE, 10 if is_sel else 8, 2)
                if is_sel:
                    cv2.drawMarker(img, hp, YELLOW, cv2.MARKER_SQUARE, 16, 2)
        return img

    def render_sync(self, sync_plan, flat_devices, sel_idx):
        img = self._background()
        for cid, cd in self.world.cam_defs.items():    # カメラは淡い点として背景に表示
            bright = self.world.floor_color_of(cid)
            p = tuple(map(int, self.px((cd["x"], cd["y"]))))
            cv2.circle(img, p, 4, dim(bright, 0.55), -1, cv2.LINE_AA)
            cv2.circle(img, p, 4, bright, 1, cv2.LINE_AA)

        sel_id = flat_devices[sel_idx]["id"] if flat_devices and 0 <= sel_idx < len(flat_devices) else None
        stage0 = sync_plan["stage0"]
        s0p = tuple(map(int, self.px(stage0["xy"])))

        for floor_id in self.world.floor_order:          # STAGE0 -> 各グループの1段目(壁沿い)
            g = sync_plan["groups"].get(floor_id)
            if g is None:
                continue
            bright = floor_color(self.world.floor_order.index(floor_id))
            stage1_dev = g["stage_devices"][0][0]
            edge0 = g["edges"][0]
            is_sel = sel_id in ("STAGE0", stage1_dev["id"])
            color, thick = (bright, 3) if is_sel else (dim(bright), 1)
            pts = [tuple(map(int, self.px(p))) for p in edge0["path"]]
            for a, b in zip(pts[:-1], pts[1:]):
                cv2.line(img, a, b, color, thick, cv2.LINE_AA)
            if is_sel:
                mid = pts[len(pts) // 2]
                cv2.putText(img, f"{edge0['cable_len_m']:.1f}m", (mid[0] + 4, mid[1] - 4),
                            FONT, 0.4, WHITE, 1, cv2.LINE_AA)

        cv2.drawMarker(img, s0p, WHITE, cv2.MARKER_DIAMOND, 14 if sel_id == "STAGE0" else 10, 2)

        for floor_id in self.world.floor_order:
            g = sync_plan["groups"].get(floor_id)
            if g is None:
                continue
            bright = floor_color(self.world.floor_order.index(floor_id))
            for devices in g["stage_devices"]:
                for dev in devices:
                    is_sel = dev["id"] == sel_id
                    color, thick = (bright, 3) if is_sel else (dim(bright), 1)
                    for member, path in dev["paths"].items():
                        pts = [tuple(map(int, self.px(p))) for p in path]
                        for a, b in zip(pts[:-1], pts[1:]):
                            cv2.line(img, a, b, color, thick, cv2.LINE_AA)
                        if is_sel:
                            mid = pts[len(pts) // 2]
                            cv2.putText(img, f"{dev['lengths'][member]:.1f}m", (mid[0] + 4, mid[1] - 4),
                                        FONT, 0.4, WHITE, 1, cv2.LINE_AA)
                    dp = tuple(map(int, self.px(dev["xy"])))
                    cv2.drawMarker(img, dp, bright, cv2.MARKER_SQUARE, 10 if is_sel else 8, 2)
                    if is_sel:
                        cv2.drawMarker(img, dp, YELLOW, cv2.MARKER_SQUARE, 16, 2)
        return img

    def render_sync_unequal(self, plan, flat_devices, sel_idx):
        img = self._background()
        for cid, cd in self.world.cam_defs.items():    # カメラは淡い点として背景に表示
            bright = self.world.floor_color_of(cid)
            p = tuple(map(int, self.px((cd["x"], cd["y"]))))
            cv2.circle(img, p, 4, dim(bright, 0.55), -1, cv2.LINE_AA)
            cv2.circle(img, p, 4, bright, 1, cv2.LINE_AA)

        sel_id = flat_devices[sel_idx]["id"] if flat_devices and 0 <= sel_idx < len(flat_devices) else None
        stage0 = plan["stage0"]
        s0p = tuple(map(int, self.px(stage0["xy"])))

        for floor_id in self.world.floor_order:          # STAGE0 -> 各グループの根(壁沿い)
            g = plan["groups"].get(floor_id)
            if g is None:
                continue
            bright = floor_color(self.world.floor_order.index(floor_id))
            root = g["root"]
            edge0 = g["stage0_edge"]
            is_sel = sel_id in ("STAGE0", root["id"])
            color, thick = (bright, 3) if is_sel else (dim(bright), 1)
            pts = [tuple(map(int, self.px(p))) for p in edge0["path"]]
            for a, b in zip(pts[:-1], pts[1:]):
                cv2.line(img, a, b, color, thick, cv2.LINE_AA)
            if is_sel:
                mid = pts[len(pts) // 2]
                cv2.putText(img, f"{edge0['cable_len_m']:.1f}m", (mid[0] + 4, mid[1] - 4),
                            FONT, 0.4, WHITE, 1, cv2.LINE_AA)

        cv2.drawMarker(img, s0p, WHITE, cv2.MARKER_DIAMOND, 14 if sel_id == "STAGE0" else 10, 2)

        def draw_device(device, bright):
            is_sel = device["id"] == sel_id
            color, thick = (bright, 3) if is_sel else (dim(bright), 1)
            for child in device["children"]:
                pts = [tuple(map(int, self.px(p))) for p in child["path"]]
                for a, b in zip(pts[:-1], pts[1:]):
                    cv2.line(img, a, b, color, thick, cv2.LINE_AA)
                if is_sel:
                    mid = pts[len(pts) // 2]
                    cv2.putText(img, f"{child['cable_len_m']:.1f}m", (mid[0] + 4, mid[1] - 4),
                                FONT, 0.4, WHITE, 1, cv2.LINE_AA)
            dp = tuple(map(int, self.px(device["xy"])))
            cv2.drawMarker(img, dp, bright, cv2.MARKER_SQUARE, 10 if is_sel else 8, 2)
            if is_sel:
                cv2.drawMarker(img, dp, YELLOW, cv2.MARKER_SQUARE, 16, 2)
            for child in device["children"]:
                if child["item"]["kind"] == "device":
                    draw_device(child["item"], bright)

        for floor_id in self.world.floor_order:
            g = plan["groups"].get(floor_id)
            if g is None:
                continue
            bright = floor_color(self.world.floor_order.index(floor_id))
            draw_device(g["root"], bright)
        return img

    def nearest(self, x, y, ids):
        d = [np.hypot(*(self.px((self.world.cam_defs[cid]["x"], self.world.cam_defs[cid]["y"])) - (x, y)))
             for cid in ids]
        return int(np.argmin(d))

    def nearest_tap(self, x, y, flat_taps):
        if not flat_taps:
            return 0
        d = [np.hypot(*(self.px(t["xy"]) - (x, y))) for t in flat_taps]
        return int(np.argmin(d))

    def nearest_hub(self, x, y, flat_hubs):
        if not flat_hubs:
            return 0
        d = [np.hypot(*(self.px(h["xy"]) - (x, y))) for h in flat_hubs]
        return int(np.argmin(d))

    def nearest_sync(self, x, y, flat_devices):
        if not flat_devices:
            return 0
        d = [np.hypot(*(self.px(dv["xy"]) - (x, y))) for dv in flat_devices]
        return int(np.argmin(d))

    def nearest_sync_unequal(self, x, y, flat_devices):
        return self.nearest_sync(x, y, flat_devices)


def tab_bounds(width):
    """タブバーをTABS数で等分した各タブの(x0,x1)を返す。"""
    seg = width / len(TABS)
    return [(int(round(i * seg)), int(round((i + 1) * seg))) for i in range(len(TABS))]


def tab_at(x, width):
    """タブバー上のクリックx座標が属するタブ番号を返す。"""
    seg = width / len(TABS)
    return min(int(x // seg), len(TABS) - 1)


def draw_tabs(width, active):
    img = np.full((TAB_H, width, 3), 50, np.uint8)
    bounds = tab_bounds(width)
    for i, (label, (x0, x1)) in enumerate(zip(TABS, bounds)):
        if i == active:
            cv2.rectangle(img, (x0, 0), (x1 - 1, TAB_H - 1), (90, 90, 90), -1)
        cv2.putText(img, label, (x0 + 16, TAB_H - 11), FONT, 0.6,
                    WHITE if i == active else GRAY_TXT, 1, cv2.LINE_AA)
        if i > 0:
            cv2.line(img, (x0, 0), (x0, TAB_H), (20, 20, 20), 1)
    return img


def compose_placement(world, plan, ids, sel, focal, fnum):
    cid = ids[sel]
    cam = world.make_camera(cid)
    cam = cam.with_K(intrinsics(focal, world.scene["camera_model"]["sensor_width_mm"], *cam.size))
    view, pl = render_view(world, cam, fnum), plan.render(sel, cam, ids)
    legend = "  ".join(f"{fid}" for fid in world.floor_order)
    help_ = ["click: select camera", "n / ->: next   p / <-: prev",
             "z / x: focal length -/+   a / s: F-number -/+   c: save image   q / Esc: quit",
             f"floors (plan dot color, in order): {legend}",
             "yellow lines: horizontal FOV"]
    h = max(view.shape[0], pl.shape[0] + 40 + 24 * len(help_))
    body = np.zeros((h, PLAN_W + view.shape[1], 3), np.uint8)
    body[:pl.shape[0], :PLAN_W] = pl
    body[:view.shape[0], PLAN_W:] = view
    for i, t in enumerate(help_):
        cv2.putText(body, t, (12, pl.shape[0] + 28 + 24 * i), FONT, 0.55, GRAY_TXT, 1, cv2.LINE_AA)
    return np.vstack([draw_tabs(body.shape[1], 0), body])


def compose_power(world, plan, power_plan, flat_taps, sel_idx):
    pl = plan.render_power(power_plan, flat_taps, sel_idx)
    tap = flat_taps[sel_idx] if flat_taps and 0 <= sel_idx < len(flat_taps) else None
    n_by_floor = "  ".join(f"{fid}={len(power_plan[fid]['taps'])}" for fid in world.floor_order)
    help_ = ["click: select power tap", "n / ->: next   p / <-: prev   c: save image   q / Esc: quit",
             "bright/thick cable = selected tap   dim/thin cable = other taps (length hidden)",
             "red X = farthest corner from target on that floor's wiring loop (no cable crosses it)",
             f"taps per floor: {n_by_floor}  (group size <= 4 cameras/tap, each floor wired separately)"]
    info = render_power_info(tap, flat_taps, VIEW_W)
    top_h = max(pl.shape[0], info.shape[0])
    h = top_h + 40 + 24 * len(help_)
    body = np.zeros((h, PLAN_W + VIEW_W, 3), np.uint8)
    body[:pl.shape[0], :PLAN_W] = pl
    body[:info.shape[0], PLAN_W:] = info
    for i, t in enumerate(help_):
        cv2.putText(body, t, (12, top_h + 28 + 24 * i), FONT, 0.55, GRAY_TXT, 1, cv2.LINE_AA)
    return np.vstack([draw_tabs(body.shape[1], 1), body])


def compose_lan(world, plan, lan_plan, lan_error, flat_hubs, sel_idx):
    pl = plan.render_lan(lan_plan, flat_hubs, sel_idx)
    hub = flat_hubs[sel_idx] if flat_hubs and 0 <= sel_idx < len(flat_hubs) else None
    if lan_plan is not None:
        n_by_floor = "  ".join(f"{fid}={len(lan_plan[fid]['hubs'])}" for fid in world.floor_order)
        summary = f"hubs per floor: {n_by_floor}"
    else:
        summary = "LAN plan could not be computed (see panel on the right)"
    help_ = ["click: select hub   n / ->: next   p / <-: prev   c: save image   q / Esc: quit",
             "bright/thick cable = selected hub   dim/thin cable = other hubs (length hidden)",
             "red X = farthest corner from target on that floor's wiring loop (no cable crosses it)",
             summary]
    info = render_lan_info(hub, flat_hubs, lan_plan, lan_error, VIEW_W)
    top_h = max(pl.shape[0], info.shape[0])
    h = top_h + 40 + 24 * len(help_)
    body = np.zeros((h, PLAN_W + VIEW_W, 3), np.uint8)
    body[:pl.shape[0], :PLAN_W] = pl
    body[:info.shape[0], PLAN_W:] = info
    for i, t in enumerate(help_):
        cv2.putText(body, t, (12, top_h + 28 + 24 * i), FONT, 0.55, GRAY_TXT, 1, cv2.LINE_AA)
    return np.vstack([draw_tabs(body.shape[1], 2), body])


def compose_sync(world, plan, sync_plan, flat_devices, sel_idx):
    pl = plan.render_sync(sync_plan, flat_devices, sel_idx)
    item = flat_devices[sel_idx] if flat_devices and 0 <= sel_idx < len(flat_devices) else None
    has_overage = bool(sync_plan["inventory_overage"]["splitters"] or sync_plan["inventory_overage"]["cables"])
    has_shortfall = bool(sync_plan["length_shortfall"])
    summary = "no inventory problems"
    if has_overage or has_shortfall:
        parts = []
        if has_overage:
            parts.append("INVENTORY EXCEEDED")
        if has_shortfall:
            parts.append("CABLE TOO SHORT somewhere")
        summary = " / ".join(parts) + " -- see panel on the right"
    help_ = ["click: select device (stage0 diamond, or a group's splitter square)   "
             "n / ->: next   p / <-: prev   c: save image   q / Esc: quit",
             "bright/thick cable = selected device's own links   dim/thin = other devices (length hidden)",
             "white diamond = shared stage0 splitter (feeds all groups' stage1; "
             "Lockit sits right next to it with a short jumper cable)",
             summary]
    info = render_sync_info(item, flat_devices, sync_plan, VIEW_W)
    top_h = max(pl.shape[0], info.shape[0])
    h = top_h + 40 + 24 * len(help_)
    body = np.zeros((h, PLAN_W + VIEW_W, 3), np.uint8)
    body[:pl.shape[0], :PLAN_W] = pl
    body[:info.shape[0], PLAN_W:] = info
    for i, t in enumerate(help_):
        cv2.putText(body, t, (12, top_h + 28 + 24 * i), FONT, 0.55, GRAY_TXT, 1, cv2.LINE_AA)
    return np.vstack([draw_tabs(body.shape[1], 3), body])


def compose_sync_unequal(world, plan, sync_unequal_plan, flat_devices, sel_idx):
    pl = plan.render_sync_unequal(sync_unequal_plan, flat_devices, sel_idx)
    item = flat_devices[sel_idx] if flat_devices and 0 <= sel_idx < len(flat_devices) else None
    overage = sync_unequal_plan["inventory_overage"]
    has_overage = bool(overage["splitters"] or overage["cables"])
    has_shortfall = bool(sync_unequal_plan["length_shortfall"])
    summary = "no inventory problems"
    if has_overage or has_shortfall:
        parts = []
        if has_overage:
            parts.append("INVENTORY EXCEEDED")
        if has_shortfall:
            parts.append("CABLE TOO SHORT somewhere")
        summary = " / ".join(parts) + " -- see panel on the right"
    help_ = ["click: select device (stage0 diamond, or a group's splitter square)   "
             "n / ->: next   p / <-: prev   c: save image   q / Esc: quit",
             "bright/thick cable = selected device's own links   dim/thin = other devices (length hidden)",
             "no equal-length constraint: branch depth, splitter model, and cable length are chosen "
             "per-branch (see SYNC_WIRING_UNEQUAL_DESIGN.md)",
             summary]
    info = render_sync_unequal_info(item, flat_devices, sync_unequal_plan, VIEW_W)
    top_h = max(pl.shape[0], info.shape[0])
    h = top_h + 40 + 24 * len(help_)
    body = np.zeros((h, PLAN_W + VIEW_W, 3), np.uint8)
    body[:pl.shape[0], :PLAN_W] = pl
    body[:info.shape[0], PLAN_W:] = info
    for i, t in enumerate(help_):
        cv2.putText(body, t, (12, top_h + 28 + 24 * i), FONT, 0.55, GRAY_TXT, 1, cv2.LINE_AA)
    return np.vstack([draw_tabs(body.shape[1], 4), body])


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=os.path.join(here, "scene.json"))
    ap.add_argument("--camera", default=None, help="初期選択カメラID")
    ap.add_argument("--export", metavar="DIR", help="全カメラの画像(Placement/FOVタブ)をDIRに書き出して終了")
    args = ap.parse_args()

    global world
    world = World(args.scene)
    plan = Plan(world)
    ids = world.ids
    sel = ids.index(args.camera) if args.camera else 0
    m = world.scene["camera_model"]
    lens = {cid: [FOCALS.index(world.cam_defs[cid]["focal_mm"]),
                  FNUMBERS.index(world.cam_defs[cid]["f_number"])] for cid in ids}
    params = lambda cid: (FOCALS[lens[cid][0]], FNUMBERS[lens[cid][1]])

    if args.export:
        os.makedirs(args.export, exist_ok=True)
        for i, cid in enumerate(ids):
            cv2.imwrite(os.path.join(args.export, f"{cid}.png"),
                        compose_placement(world, plan, ids, i, *params(cid)))
        print(f"{len(ids)} images -> {args.export}")
        return

    target_xy = (world.target[0], world.target[1])
    constraints = load_constraints(here)

    def recompute_power():
        pp = compute_power_plan(world.floors, target_xy, world.cam_defs,
                                 max_cable_len=constraints["power"]["max_cable_len"])
        flat = [tap for fid in world.floor_order for tap in pp[fid]["taps"]]
        return pp, flat

    def recompute_lan():
        try:
            lp = compute_lan_plan(world.floors, target_xy, world.cam_defs,
                                   constraints["lan"]["hub_inventory"],
                                   max_cable_len=constraints["lan"]["max_cable_len"])
        except LanPlanError as e:
            return None, [], str(e)
        flat = [h for fid in world.floor_order for h in lp[fid]["hubs"]]
        return lp, flat, None

    def recompute_sync():
        sp = compute_sync_plan(world.floors, world.cam_defs, constraints["sync"])
        return sp, flatten_sync_devices(sp)

    def recompute_sync_unequal():
        sp = compute_sync_unequal_plan(world.floors, world.cam_defs, constraints["sync"])
        return sp, flatten_sync_unequal_devices(sp)

    win = "multi-layer venue viewer"
    state = {"sel": sel, "tab": 0, "power_sel": 0, "lan_sel": 0, "sync_sel": 0, "syncu_sel": 0}
    power_plan, flat_taps = recompute_power()
    lan_plan, flat_hubs, lan_error = recompute_lan()
    sync_plan, flat_devices = recompute_sync()
    sync_unequal_plan, flat_devices_u = recompute_sync_unequal()

    def on_mouse(ev, x, y, *_):
        if ev != cv2.EVENT_LBUTTONDOWN:
            return
        if y < TAB_H:
            state["tab"] = tab_at(x, PLAN_W + VIEW_W)
            return
        yy = y - TAB_H
        if x >= PLAN_W:
            return
        if state["tab"] == 0:
            state["sel"] = plan.nearest(x, yy, ids)
        elif state["tab"] == 1:
            state["power_sel"] = plan.nearest_tap(x, yy, flat_taps)
        elif state["tab"] == 2:
            state["lan_sel"] = plan.nearest_hub(x, yy, flat_hubs)
        elif state["tab"] == 3:
            state["sync_sel"] = plan.nearest_sync(x, yy, flat_devices)
        else:
            state["syncu_sel"] = plan.nearest_sync_unequal(x, yy, flat_devices_u)

    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(win, on_mouse)
    shown = None
    while True:
        cid = ids[state["sel"]]
        cur = lens[cid]
        key_state = (state["tab"], cid, *cur, state["power_sel"], state["lan_sel"], state["sync_sel"],
                     state["syncu_sel"])
        if shown != key_state:
            shown = key_state
            if state["tab"] == 0:
                img = compose_placement(world, plan, ids, state["sel"], *params(cid))
            elif state["tab"] == 1:
                img = compose_power(world, plan, power_plan, flat_taps, state["power_sel"])
            elif state["tab"] == 2:
                img = compose_lan(world, plan, lan_plan, lan_error, flat_hubs, state["lan_sel"])
            elif state["tab"] == 3:
                img = compose_sync(world, plan, sync_plan, flat_devices, state["sync_sel"])
            else:
                img = compose_sync_unequal(world, plan, sync_unequal_plan, flat_devices_u, state["syncu_sel"])
            cv2.imshow(win, img)
        k = cv2.waitKeyEx(30)
        if k in (ord("q"), 27) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
            break
        if k == ord("1"):
            state["tab"] = 0
        elif k == ord("2"):
            state["tab"] = 1
        elif k == ord("3"):
            state["tab"] = 2
        elif k == ord("4"):
            state["tab"] = 3
        elif k == ord("5"):
            state["tab"] = 4
        elif k in (ord("n"), 2555904, 65363):            # n / → (Windows, Linux)
            if state["tab"] == 0:
                state["sel"] = (state["sel"] + 1) % len(ids)
            elif state["tab"] == 1 and flat_taps:
                state["power_sel"] = (state["power_sel"] + 1) % len(flat_taps)
            elif state["tab"] == 2 and flat_hubs:
                state["lan_sel"] = (state["lan_sel"] + 1) % len(flat_hubs)
            elif state["tab"] == 3 and flat_devices:
                state["sync_sel"] = (state["sync_sel"] + 1) % len(flat_devices)
            elif state["tab"] == 4 and flat_devices_u:
                state["syncu_sel"] = (state["syncu_sel"] + 1) % len(flat_devices_u)
        elif k in (ord("p"), 2424832, 65361):          # p / ←
            if state["tab"] == 0:
                state["sel"] = (state["sel"] - 1) % len(ids)
            elif state["tab"] == 1 and flat_taps:
                state["power_sel"] = (state["power_sel"] - 1) % len(flat_taps)
            elif state["tab"] == 2 and flat_hubs:
                state["lan_sel"] = (state["lan_sel"] - 1) % len(flat_hubs)
            elif state["tab"] == 3 and flat_devices:
                state["sync_sel"] = (state["sync_sel"] - 1) % len(flat_devices)
            elif state["tab"] == 4 and flat_devices_u:
                state["syncu_sel"] = (state["syncu_sel"] - 1) % len(flat_devices_u)
        elif state["tab"] == 0 and k == ord("z"):
            cur[0] = max(cur[0] - 1, 0)
        elif state["tab"] == 0 and k == ord("x"):
            cur[0] = min(cur[0] + 1, len(FOCALS) - 1)
        elif state["tab"] == 0 and k == ord("a"):
            cur[1] = max(cur[1] - 1, 0)
        elif state["tab"] == 0 and k == ord("s"):
            cur[1] = min(cur[1] + 1, len(FNUMBERS) - 1)
        elif k == ord("c"):
            cv2.imwrite(f"view_tab{state['tab']}.png", img)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
