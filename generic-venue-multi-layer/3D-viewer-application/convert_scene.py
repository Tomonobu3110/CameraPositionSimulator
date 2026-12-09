"""generic-venue-with-72camera または basketball-court-with-72camera が持つ scene.json を、
generic-venue-multi-layer の venueコンフィグ形式に変換する。

厚木(configs/atsugi.json、壁沿い自動配置)や、basketball-court-with-72camera(写真から手動で
プロットした厚木のオリジナル配置)のシーンを、自由配置・複数フロア対応のこちらのビューアでも
そのまま確認したいときに使う。カメラの(x,y)・フロア(group)・レンズ(focal_mm/f_number)は変換元の
値をそのまま使う(再計算しない)ため、見え方は変換元と変わらない。撮影対象エリアが "target_area"
という名前(generic-venue-with-72camera)でも "red_area" という名前(basketball-court-with-72camera)
でも読める。

使用例:
    # 1) generic-venue-with-72camera 側で先にシーンを生成しておく
    cd ../../generic-venue-with-72camera/3D-viewer-application
    python generate_scene.py --config configs/atsugi.json --out scene.json

    # 2) それをこちら用のコンフィグに変換する
    cd ../../generic-venue-multi-layer/3D-viewer-application
    python convert_scene.py --in ../../generic-venue-with-72camera/3D-viewer-application/scene.json \
        --out configs/atsugi_converted.json

    # または、basketball-court-with-72camera の手動プロット済みシーン(scene.jsonが既にある)を直接変換
    python convert_scene.py --in ../../basketball-court-with-72camera/3D-viewer-application/scene.json \
        --out configs/atsugi_original.json

    # 3) いつも通り scene.json を生成してビューアで開く
    python generate_scene.py --config configs/atsugi_converted.json --out scene.json
    python viewer.py
"""
import argparse
import json


def convert(src):
    camera_height = src.get("camera_height", {})
    floor_ids = list(camera_height.keys()) or sorted({c["group"] for c in src["cameras"]})
    gym = src["gym"]
    # basketball-court-with-72camera の scene.json は撮影対象エリアを "red_area" という名前で
    # 持っている(target_height も持たず、狙い点は常にZ=0=床面)。どちらの形式でも読めるようにする。
    target_area = src.get("target_area") or src["red_area"]
    target_height = src.get("target_height", 0.0)
    # 変換元は体育館1棟ぶんの壁を全フロア共通で使っていたので、そのまま各フロアの
    # wiring_perimeter にも流用する(壁沿い配置なのでこれで問題ない)。
    wp = {"x": 0, "y": 0, "width": gym["width"], "depth": gym["depth"]}
    floors = [{"id": fid, "height": camera_height.get(fid, 0.0), "wiring_perimeter": wp} for fid in floor_ids]

    cameras = []
    for c in src["cameras"]:
        cam = {"id": c["id"], "floor": c["group"], "x": c["x"], "y": c["y"]}
        if "focal_mm" in c:
            cam["focal_mm"] = c["focal_mm"]
        if "f_number" in c:
            cam["f_number"] = c["f_number"]
        cameras.append(cam)

    return {
        "_comment": [
            "generic-venue-with-72camera または basketball-court-with-72camera が持つ scene.json から"
            "convert_scene.py で変換したコンフィグ。壁沿い配置の(x,y)と、選定済みのfocal_mm/f_numberを"
            "そのままカメラとして使っている(このアプリ側では再計算しない)。",
            "wiring_perimeter は元シーンの gym 矩形をそのまま各フロアで共用している。壁沿い配置なので"
            "これで問題ないが、自由配置・ティア(バルコニー)が外壁よりさらに外側にある会場では"
            "configs/blue_sakuya.json のように、フロアごとに実カメラ範囲へフィットさせた矩形に"
            "調整すること(でないとタップがカメラ列から離れる)。",
        ],
        "gym": gym,
        "target_area": target_area,
        "target_height": target_height,
        "floors": floors,
        "camera_model": src.get("camera_model"),
        "cameras": cameras,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--in", dest="inp", required=True,
                    help="変換元の scene.json (generic-venue-with-72camera の出力)")
    ap.add_argument("--out", default="configs/converted.json", help="出力先のvenueコンフィグJSON")
    args = ap.parse_args()

    with open(args.inp, encoding="utf-8") as f:
        src = json.load(f)
    cfg = convert(src)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2)
    print(f"{len(cfg['cameras'])} cameras, {len(cfg['floors'])} floors -> {args.out}")


if __name__ == "__main__":
    main()
