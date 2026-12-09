"""venue コンフィグ(自由配置・複数フロア対応)から scene.json を生成する。

generic-venue-with-72camera/generate_scene.py との違い:
  カメラの(x,y,フロア)は自動生成しない。コンフィグファイルで明示的に指定されたものをそのまま使う。
  このスクリプトが行うのは、各カメラについて「撮影対象エリア全体が画角内に収まる最長の焦点距離」と
  「被写界深度を満たすF値」を、basketball-court-with-72camera と同じ選択肢(FOCALS/FNUMBERS)の中から
  自動選定することだけ(コンフィグ側でカメラごとに focal_mm/f_number を明示していればそれを優先する)。

使用例:
    python generate_scene.py --config configs/blue_sakuya.json --out scene.json
"""
import argparse
import json

import numpy as np

from camera import FNUMBERS, FOCALS, Camera, depth_of_field, intrinsics

DEFAULT_CAMERA_MODEL = {
    "body": "Sony ILCE-9M3 (α9 III) 4K動画 3840x2160 (クロップなし, センサー全幅)",
    "lens": "SELP1635G/SEL70200GM2/SEL100400GM2 相当(16-400mm, ビューア上で変更可)",
    "focal_length_mm": 16, "f_number": 4.0,
    "sensor_width_mm": 35.6, "image_width": 3840, "image_height": 2160, "coc_mm": 0.03,
}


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


def best_lens(position, target, corners, margin, m):
    """対象エリア全体が画角内に収まる最長の焦点距離と、被写界深度を満たすF値を探索する。"""
    sensor_w, img_w, img_h, coc = m["sensor_width_mm"], m["image_width"], m["image_height"], m["coc_mm"]
    dist = float(np.linalg.norm(np.asarray(position) - np.asarray(target)))
    focal = FOCALS[0]
    for f in FOCALS:
        K = intrinsics(f, sensor_w, img_w, img_h)
        cam = Camera("_", position, target, K, (img_w, img_h))
        if fits_in_frame(cam, corners, img_w, img_h, margin):
            focal = f
        else:
            break  # 焦点距離を伸ばすほど画角は単調に狭くなるため、最初に外れた時点で打ち切る

    K = intrinsics(focal, sensor_w, img_w, img_h)
    cam = Camera("_", position, target, K, (img_w, img_h))
    d = cam.to_camera(corners)[:, 2]
    f_number = FNUMBERS[-1]
    for fn in FNUMBERS:
        if fn < 4.0:
            continue  # F4.0 を基準の開放値とし、不足分だけ絞る
        near, far = depth_of_field(focal, fn, dist, coc)
        if near <= d.min() and d.max() <= far:
            f_number = fn
            break
    return focal, f_number


def generate(config):
    g, ta = config["gym"], config["target_area"]
    target_height = config.get("target_height", 1.5)
    cx, cy = ta["x"] + ta["width"] / 2, ta["y"] + ta["depth"] / 2
    target = (cx, cy, target_height)
    corners = np.array([(ta["x"], ta["y"], 0), (ta["x"] + ta["width"], ta["y"], 0),
                         (ta["x"] + ta["width"], ta["y"] + ta["depth"], 0), (ta["x"], ta["y"] + ta["depth"], 0)])

    floors = config["floors"]
    heights = {fl["id"]: fl["height"] for fl in floors}
    margin = config.get("margin", 0.05)
    m = config.get("camera_model", DEFAULT_CAMERA_MODEL)

    cameras = []
    for c in config["cameras"]:
        z = heights[c["floor"]]
        focal = c.get("focal_mm")
        fnum = c.get("f_number")
        if focal is None or fnum is None:
            auto_focal, auto_fnum = best_lens((c["x"], c["y"], z), target, corners, margin, m)
            focal = focal if focal is not None else auto_focal
            fnum = fnum if fnum is not None else auto_fnum
        cameras.append({**c, "focal_mm": focal, "f_number": fnum})

    return {
        "_comment": [
            "単位はメートル。原点=体育館床の左下隅、X=右方向、Y=奥方向、Z=鉛直上(右手系)。",
            "cameras の(x,y,floor)はコンフィグで明示指定されたもの(自動生成しない)。",
            "focal_mm/f_number はコンフィグで未指定の場合のみ、対象エリア全体が余白付きで画角内かつ"
            "被写界深度内に収まるように自動選択する(generic-venue-with-72camera と同じ FOCALS/FNUMBERS)。",
            "floors はフロアごとの高さ(height)と、電源配線に使う壁ループ(wiring_perimeter)を持つ。",
        ],
        "gym": g,
        "target_area": ta,
        "target_height": target_height,
        "floors": floors,
        "camera_model": m,
        "cameras": cameras,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True, help="venueコンフィグJSON")
    ap.add_argument("--margin", type=float, default=None, help="画角に残す片側の余白比率(既定0.05。configを上書き)")
    ap.add_argument("--out", default="scene.json", help="出力先scene.jsonのパス")
    args = ap.parse_args()

    with open(args.config, encoding="utf-8") as f:
        config = json.load(f)
    if args.margin is not None:
        config["margin"] = args.margin

    scene = generate(config)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(scene, f, ensure_ascii=False, indent=2)
    print(f"{len(scene['cameras'])} cameras -> {args.out}")


if __name__ == "__main__":
    main()
