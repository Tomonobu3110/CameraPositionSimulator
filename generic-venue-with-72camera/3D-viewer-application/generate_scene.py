"""汎用72カメラ配置ジェネレータ。

体育館(width, depth)と撮影対象エリア(width, depth, 位置x, y)を指定すると、以下の手順で scene.json を生成する。
入力は「--config に渡すJSONコンフィグファイル」または「個別のCLI引数」のどちらでも指定できる
(両方指定した場合はCLI引数を優先)。

1. 撮影対象エリアの位置(x, y)は指定がなければ体育館の中心に自動配置。中心点 (cx, cy, target_height) を
   「狙い点」とする(target_height の既定値は 1.5m)。
2. 360度を num_cameras(既定72)等分した角度ごとに、狙い点から見た水平方向へ光線を飛ばし、
   体育館の壁(4辺)との交点にカメラを配置する(wall_intersection)。
3. カメラ番号が奇数なら「1F」グループ(既定 Z=1.0m)、偶数なら「2F」グループ(既定 Z=5.0m)に割り当てる。
   これは暫定の初期値で、ビューア側で選択中カメラの高さを 1F/2F に切り替えられる。
4. 各カメラについて、撮影対象エリアの床面4隅が余白(margin)を残して画角内に収まる最長の焦点距離
   (basketball-court-with-72camera と同じ FOCALS 選択肢)を探索し、さらに被写界深度が
   対象エリアの奥行き全体を覆うよう F値(同じく FNUMBERS 選択肢)を調整する。
   収まりきらない場合は最も広角/絞り込んだ値のまま残し、ビューア側で
   OUT OF FRAME / PARTLY OUT OF FOCUS として表示する(basketball 版と同じ考え方)。

コンフィグファイルの形式 (例: configs/atsugi.json):
    {
      "gym": {"width": 45.5, "depth": 33.5},
      "target_area": {"width": 15.0, "depth": 10.382, "x": 4.7, "y": 19.418},
      "target_height": 1.5,
      "camera_height": {"1F": 1.0, "2F": 5.0},
      "num_cameras": 72,
      "margin": 0.05
    }
    target_area.x/y は体育館左下隅を原点とした矩形の左下隅の座標[m]。省略すると体育館中心に自動配置する。
    target_height・camera_height・num_cameras・margin は省略可(省略時は既定値)。

使用例:
    python generate_scene.py --config configs/atsugi.json --out scene.json
    python generate_scene.py --gym-width 40 --gym-depth 24 --target-width 18 --target-depth 9 --out scene.json
"""
import argparse
import json

import numpy as np

from camera import FNUMBERS, FOCALS, Camera, depth_of_field, intrinsics, look_at

SENSOR_W_MM = 35.6
IMG_W, IMG_H = 3840, 2160
COC_MM = 0.03


def wall_intersection(cx, cy, w, d, angle_deg):
    """中心(cx,cy)から角度angle_deg(+X基準, 反時計回り)の方向に光線を飛ばし、
    体育館の矩形[0,w]x[0,d]の壁との交点(x,y)と壁ラベル(E/W/N/S)を返す。"""
    a = np.radians(angle_deg)
    dx, dy = np.cos(a), np.sin(a)
    cands = []
    if dx > 1e-9:
        cands.append(((w - cx) / dx, "E"))
    if dx < -1e-9:
        cands.append(((0 - cx) / dx, "W"))
    if dy > 1e-9:
        cands.append(((d - cy) / dy, "N"))
    if dy < -1e-9:
        cands.append(((0 - cy) / dy, "S"))
    t, wall = min((t, wall) for t, wall in cands if t > 0)
    return cx + dx * t, cy + dy * t, wall


def fits_in_frame(cam, corners, w, h, margin):
    """対象エリアの床面4隅が、片側margin比率の余白を残して画角内に収まるか。"""
    Pc = cam.to_camera(corners)
    if np.any(Pc[:, 2] <= 0.05):
        return False
    u = Pc[:, 0] / Pc[:, 2] * cam.K[0, 0] + cam.K[0, 2]
    v = Pc[:, 1] / Pc[:, 2] * cam.K[1, 1] + cam.K[1, 2]
    lo_x, hi_x = w * margin, w * (1 - margin)
    lo_y, hi_y = h * margin, h * (1 - margin)
    return u.min() >= lo_x and u.max() <= hi_x and v.min() >= lo_y and v.max() <= hi_y


def best_lens(position, target, corners, margin):
    """対象エリア全体が画角内に収まる最長の焦点距離と、被写界深度を満たすF値を探索する。"""
    dist = float(np.linalg.norm(np.asarray(position) - np.asarray(target)))
    focal = FOCALS[0]
    for f in FOCALS:
        K = intrinsics(f, SENSOR_W_MM, IMG_W, IMG_H)
        cam = Camera("_", position, target, K, (IMG_W, IMG_H))
        if fits_in_frame(cam, corners, IMG_W, IMG_H, margin):
            focal = f
        else:
            break  # 焦点距離を伸ばすほど画角は単調に狭くなるため、最初に外れた時点で打ち切る

    K = intrinsics(focal, SENSOR_W_MM, IMG_W, IMG_H)
    cam = Camera("_", position, target, K, (IMG_W, IMG_H))
    d = cam.to_camera(corners)[:, 2]
    f_number = FNUMBERS[-1]
    for fn in FNUMBERS:
        if fn < 4.0:
            continue  # F4.0 を基準の開放値とし、不足分だけ絞る(basketball 版の運用と同じ)
        near, far = depth_of_field(focal, fn, dist, COC_MM)
        if near <= d.min() and d.max() <= far:
            f_number = fn
            break
    return focal, f_number


def generate(gym_w, gym_d, target_w, target_d, target_x=None, target_y=None, num_cameras=72,
             target_height=1.5, height_1f=1.0, height_2f=5.0, margin=0.05, camera_groups=None):
    """camera_groups: {"CAM01": "1F", ...} のように、カメラIDごとに1F/2Fを明示的に指定する上書き辞書。
    指定の無いカメラ(または camera_groups=None)は奇数番号=1F/偶数番号=2Fの既定ルールを使う。
    (ビューアの 't' キーでの切替結果を --config 先のファイルに保存すると、ここに反映される)"""
    if target_w >= gym_w or target_d >= gym_d:
        raise ValueError("撮影対象エリアは体育館より小さくしてください")

    tx = (gym_w - target_w) / 2 if target_x is None else target_x
    ty = (gym_d - target_d) / 2 if target_y is None else target_y
    if tx < 0 or ty < 0 or tx + target_w > gym_w or ty + target_d > gym_d:
        raise ValueError("撮影対象エリアが体育館の範囲からはみ出しています")
    cx, cy = tx + target_w / 2, ty + target_d / 2
    target = (cx, cy, target_height)
    corners = np.array([(tx, ty, 0), (tx + target_w, ty, 0),
                         (tx + target_w, ty + target_d, 0), (tx, ty + target_d, 0)])

    camera_groups = camera_groups or {}
    cameras = []
    for i in range(1, num_cameras + 1):
        cid = f"CAM{i:02d}"
        angle = (i - 1) * 360.0 / num_cameras
        x, y, wall = wall_intersection(cx, cy, gym_w, gym_d, angle)
        group = camera_groups.get(cid, "1F" if i % 2 == 1 else "2F")
        z = height_1f if group == "1F" else height_2f
        focal, fnum = best_lens((x, y, z), target, corners, margin)
        cameras.append({
            "id": cid, "x": round(x, 3), "y": round(y, 3),
            "angle_deg": round(angle, 1), "wall": wall, "group": group,
            "focal_mm": focal, "f_number": fnum,
        })

    return {
        "_comment": [
            "単位はメートル。原点=体育館床の左下隅、X=右方向、Y=奥方向、Z=鉛直上(右手系)。",
            "target_area の位置(x,y)は入力コンフィグ/CLI引数で指定(省略時は体育館中心に自動配置)。"
            "狙い点は target_area の中心(X,Y)・高さ target_height。",
            "cameras は狙い点から360度を num_cameras 等分した角度ごとに、体育館の壁との交点"
            "(generate_scene.py の wall_intersection)に配置。",
            "カメラ番号が奇数=group:1F(既定Z=1.0m)、偶数=group:2F(既定Z=5.0m)。"
            "ビューア側(viewer.py の t キー)で選択中カメラのグループを切り替え可能。",
            "focal_mm/f_number は、対象エリア全体が余白付きで画角内かつ被写界深度内に収まるように"
            "自動選択した初期値(basketball-court-with-72camera と同じ FOCALS/FNUMBERS 選択肢の中から探索)。",
        ],
        "gym": {"width": gym_w, "depth": gym_d},
        "target_area": {"x": round(tx, 3), "y": round(ty, 3), "width": target_w, "depth": target_d},
        "target_height": target_height,
        "camera_height": {"1F": height_1f, "2F": height_2f},
        "camera_model": {
            "body": "Sony ILCE-9M3 (α9 III) 4K動画 3840x2160 (クロップなし, センサー全幅)",
            "lens": "SELP1635G/SEL70200GM2/SEL100400GM2 相当(16-400mm, ビューア上で変更可)",
            "focal_length_mm": 16, "f_number": 4.0,
            "sensor_width_mm": SENSOR_W_MM, "image_width": IMG_W, "image_height": IMG_H, "coc_mm": COC_MM,
        },
        "cameras": cameras,
    }


def load_config(path):
    """入力コンフィグJSON(gym/target_area等)を generate() 向けのdictに変換する。

    camera_groups(カメラIDごとの1F/2F上書き。例 {"CAM01": "2F", ...})が含まれていれば、
    奇数/偶数による既定の割り当てより優先される。ビューアの 't' キーでの切替結果を
    --config 先のファイルに保存すると、このフィールドとして書き戻される。"""
    with open(path, encoding="utf-8") as f:
        c = json.load(f)
    g, t = c["gym"], c["target_area"]
    ch = c.get("camera_height", {})
    return {
        "gym_w": g["width"], "gym_d": g["depth"],
        "target_w": t["width"], "target_d": t["depth"],
        "target_x": t.get("x"), "target_y": t.get("y"),
        "num_cameras": c.get("num_cameras"),
        "target_height": c.get("target_height"),
        "height_1f": ch.get("1F"), "height_2f": ch.get("2F"),
        "margin": c.get("margin"),
        "camera_groups": c.get("camera_groups"),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", help="入力コンフィグJSON(gym/target_areaの寸法・位置をまとめて指定)")
    ap.add_argument("--gym-width", type=float, default=None, help="体育館の幅 [m]")
    ap.add_argument("--gym-depth", type=float, default=None, help="体育館の奥行き [m]")
    ap.add_argument("--target-width", type=float, default=None, help="撮影対象エリアの幅 [m]")
    ap.add_argument("--target-depth", type=float, default=None, help="撮影対象エリアの奥行き [m]")
    ap.add_argument("--target-x", type=float, default=None,
                     help="撮影対象エリア左下隅のX [m](省略時は体育館中心に自動配置)")
    ap.add_argument("--target-y", type=float, default=None, help="撮影対象エリア左下隅のY [m](同上)")
    ap.add_argument("--num-cameras", type=int, default=None, help="配置するカメラ台数(既定72)")
    ap.add_argument("--target-height", type=float, default=None, help="狙い点の高さ [m](既定1.5)")
    ap.add_argument("--camera-height-1f", type=float, default=None, help="奇数番号カメラ(1F)の高さ [m](既定1.0)")
    ap.add_argument("--camera-height-2f", type=float, default=None, help="偶数番号カメラ(2F)の高さ [m](既定5.0)")
    ap.add_argument("--margin", type=float, default=None, help="画角に残す片側の余白比率(既定0.05)")
    ap.add_argument("--out", default="scene.json", help="出力先scene.jsonのパス")
    args = ap.parse_args()

    cfg = load_config(args.config) if args.config else {}

    def pick(cfg_key, cli_val, default):
        if cli_val is not None:
            return cli_val
        v = cfg.get(cfg_key)
        return default if v is None else v

    gym_w = pick("gym_w", args.gym_width, None)
    gym_d = pick("gym_d", args.gym_depth, None)
    target_w = pick("target_w", args.target_width, None)
    target_d = pick("target_d", args.target_depth, None)
    if None in (gym_w, gym_d, target_w, target_d):
        ap.error("--config か、--gym-width/--gym-depth/--target-width/--target-depth を指定してください")

    scene = generate(
        gym_w, gym_d, target_w, target_d,
        target_x=pick("target_x", args.target_x, None),
        target_y=pick("target_y", args.target_y, None),
        num_cameras=pick("num_cameras", args.num_cameras, 72),
        target_height=pick("target_height", args.target_height, 1.5),
        height_1f=pick("height_1f", args.camera_height_1f, 1.0),
        height_2f=pick("height_2f", args.camera_height_2f, 5.0),
        margin=pick("margin", args.margin, 0.05),
        camera_groups=cfg.get("camera_groups"),
    )
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(scene, f, ensure_ascii=False, indent=2)
    print(f"{len(scene['cameras'])} cameras -> {args.out}")


if __name__ == "__main__":
    main()
