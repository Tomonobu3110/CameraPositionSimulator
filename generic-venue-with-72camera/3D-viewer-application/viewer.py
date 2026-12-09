"""汎用72カメラ配置ビューア: 平面図でカメラを選ぶと、そのカメラから見た撮影対象エリア(赤)を描画する。

basketball-court-with-72camera/3D-viewer-application/viewer.py がベース。体育館・撮影対象エリアの
寸法に応じて generate_scene.py が自動配置した72台のカメラを対象とする点、カメラの高さ(1F/2F)を
ビューア上で切り替えられる点が異なる。--config を指定すると、't'キーで切り替えた1F/2Fの結果を
そのコンフィグファイルの camera_groups フィールドに自動保存する(次回 generate_scene.py 実行時に反映される)。

操作: 平面図クリック=カメラ選択 / n,→=次 / p,←=前 / z,x=焦点距離 -/+ / a,s=F値 -/+ /
      t=1F/2F高さ切替(--config指定時は自動保存) / c=画像保存 / q,Esc=終了
"""
import argparse
import json
import os

import cv2
import numpy as np

from camera import FNUMBERS, FOCALS, depth_of_field, intrinsics
from world import RED, World

VIEW_W = 1024        # カメラビューの表示幅 [px] (3840x2160 を縮小)
PLAN_W = 560         # 平面図の幅 [px]
PINK, GREEN, YELLOW = (240, 200, 248), (155, 219, 155), (0, 230, 255)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def draw_segments(img, uv, color, thick):
    h, w = img.shape[:2]
    uv = np.clip(uv, -1e6, 1e6).astype(np.int64)
    for (x1, y1), (x2, y2) in uv:
        ok, p1, p2 = cv2.clipLine((0, 0, w, h), (int(x1), int(y1)), (int(x2), int(y2)))
        if ok:
            cv2.line(img, p1, p2, color, thick, cv2.LINE_AA)


def render_view(world, cam_full, fnum, group):
    """ワールド → カメラ → スクリーン。"""
    cam = cam_full.scaled(VIEW_W / cam_full.size[0])
    w, h = cam.size
    img = np.full((h, w, 3), 40, np.uint8)
    for _, segs, color, thick in world.layers:
        draw_segments(img, cam.project_segments(segs), color, thick)

    # 撮影対象エリアのスクリーン上の範囲(フル解像度換算)
    uv = cam_full.project_segments(world.red).reshape(-1, 2)
    W, H = cam_full.size
    x0, y0 = uv.min(0)
    x1, y1 = uv.max(0)
    inside = x0 >= 0 and y0 >= 0 and x1 <= W and y1 <= H
    # 被写界深度(ピントは対象エリア中心)と、対象エリアまでの距離範囲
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
    info = [f"{cam_full.id}  pos=({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) m  group={group}  "
            f"wall={cdef['wall']}  angle={cdef['angle_deg']:.1f} deg  dist={dist:.1f} m",
            f"yaw={yaw:.1f} deg  pitch(down)={pitch:.1f} deg  FOV={hf:.1f}x{vf:.1f} deg",
            f"target area bbox @{W}x{H}: {x1 - x0:.0f}x{y1 - y0:.0f} px  "
            + ("in frame" if inside else "OUT OF FRAME"),
            f"lens {focal:.0f}mm F{fnum:g}  DoF {near:.1f}-{far:.1f} m (target {d.min():.1f}-{d.max():.1f} m)  "
            + ("in focus" if sharp else "PARTLY OUT OF FOCUS")]
    ok = [True, True, inside, sharp]
    img[:12 + 24 * len(info)] //= 3                   # 文字の背景を暗くして読みやすくする
    for i, t in enumerate(info):
        cv2.putText(img, t, (12, 26 + 24 * i), FONT, 0.55, (255, 255, 255) if ok[i] else RED, 1, cv2.LINE_AA)
    return img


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

    def render(self, sel, cam, ids, groups):
        img = np.full((self.h, PLAN_W, 3), 30, np.uint8)
        for _, segs, color, thick in self.world.layers:
            for a, b in self.px(segs[:, :, :2]):
                cv2.line(img, tuple(map(int, a)), tuple(map(int, b)), color, 1 if thick < 3 else 2, cv2.LINE_AA)
        c = self.px(cam.position[:2])
        for u in (0, cam.size[0]):                     # 画像左右端の視線を平面に投影(水平画角)
            ray = cam.R.T @ np.linalg.solve(cam.K, [u, cam.size[1] / 2, 1])
            end = self.px(cam.position[:2] + ray[:2] / np.linalg.norm(ray[:2]) * 60)
            cv2.line(img, tuple(map(int, c)), tuple(map(int, end)), YELLOW, 1, cv2.LINE_AA)
        for i, cid in enumerate(ids):
            cd = self.world.cam_defs[cid]
            p = tuple(map(int, self.px((cd["x"], cd["y"]))))
            cv2.circle(img, p, 5, GREEN if groups[cid] == "1F" else PINK, -1, cv2.LINE_AA)
            if i == sel:
                cv2.circle(img, p, 9, YELLOW, 2, cv2.LINE_AA)
        return img

    def nearest(self, x, y, ids):
        d = [np.hypot(*(self.px((self.world.cam_defs[cid]["x"], self.world.cam_defs[cid]["y"])) - (x, y)))
             for cid in ids]
        return int(np.argmin(d))


def save_camera_groups(config_path, groups):
    """現在の1F/2F割り当てを、入力コンフィグJSONの camera_groups フィールドへ書き戻す。

    gym/target_area など他のフィールドはそのまま保持し、camera_groups だけ置き換える。
    次回 generate_scene.py --config <このファイル> を実行すると、奇数/偶数の既定ルールより
    この割り当てが優先される。"""
    with open(config_path, encoding="utf-8") as f:
        cfg = json.load(f)
    cfg["camera_groups"] = dict(groups)
    with open(config_path, "w", encoding="utf-8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2)


def compose(world, plan, ids, sel, groups, focal, fnum, config_path=None):
    cid = ids[sel]
    group = groups[cid]
    cam = world.make_camera(cid, group)
    cam = cam.with_K(intrinsics(focal, world.scene["camera_model"]["sensor_width_mm"], *cam.size))
    view, pl = render_view(world, cam, fnum, group), plan.render(sel, cam, ids, groups)
    h = max(view.shape[0], pl.shape[0])
    out = np.zeros((h, PLAN_W + view.shape[1], 3), np.uint8)
    out[:pl.shape[0], :PLAN_W] = pl
    out[:view.shape[0], PLAN_W:] = view
    help_ = ["click: select camera", "n / ->: next   p / <-: prev",
             "z / x: focal length -/+   a / s: F-number -/+",
             "t: toggle 1F/2F height   c: save image   q / Esc: quit",
             "pink=2F (Z={2F}m)  green=1F (Z={1F}m)".format(**world.scene["camera_height"]),
             "yellow lines: horizontal FOV",
             f"config: {config_path} (t key auto-saves 1F/2F)" if config_path else
             "config: (none) -- 't' only changes height in memory"]
    for i, t in enumerate(help_):
        cv2.putText(out, t, (12, pl.shape[0] + 28 + 24 * i), FONT, 0.55, (200, 200, 200), 1, cv2.LINE_AA)
    return out


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=os.path.join(here, "scene.json"))
    ap.add_argument("--camera", default=None, help="初期選択カメラID (例: CAM01)")
    ap.add_argument("--export", metavar="DIR", help="全カメラの画像をDIRに書き出して終了")
    ap.add_argument("--config", default=None,
                     help="入力コンフィグJSON(generate_scene.pyに渡したもの)。指定すると"
                          "'t'キーでの1F/2F切替結果をこのファイルのcamera_groupsに自動保存する")
    args = ap.parse_args()

    world = World(args.scene)
    plan = Plan(world)
    ids = world.ids
    sel = ids.index(args.camera) if args.camera else 0
    m = world.scene["camera_model"]
    # カメラごとのレンズ設定 [焦点距離index, F値index]。未指定は camera_model の値
    lens = {cid: [FOCALS.index(world.cam_defs[cid].get("focal_mm", m["focal_length_mm"])),
                  FNUMBERS.index(world.cam_defs[cid].get("f_number", m["f_number"]))] for cid in ids}
    # カメラごとの現在のグループ(1F/2F)。初期値は配置時のgroupで、't'キーで切替可能
    groups = {cid: world.cam_defs[cid]["group"] for cid in ids}
    params = lambda cid: (FOCALS[lens[cid][0]], FNUMBERS[lens[cid][1]])

    if args.export:
        os.makedirs(args.export, exist_ok=True)
        for i, cid in enumerate(ids):
            cv2.imwrite(os.path.join(args.export, f"{cid}.png"),
                        compose(world, plan, ids, i, groups, *params(cid), config_path=args.config))
        print(f"{len(ids)} images -> {args.export}")
        return

    win = "generic 72-camera viewer"
    state = {"sel": sel}

    def on_mouse(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and x < PLAN_W:
            state["sel"] = plan.nearest(x, y, ids)

    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(win, on_mouse)
    shown = None
    while True:
        cid = ids[state["sel"]]
        cur = lens[cid]
        key_state = (cid, *cur, groups[cid])
        if shown != key_state:
            shown = key_state
            img = compose(world, plan, ids, state["sel"], groups, *params(cid), config_path=args.config)
            cv2.imshow(win, img)
        k = cv2.waitKeyEx(30)
        if k in (ord("q"), 27) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
            break
        if k in (ord("n"), 2555904, 65363):            # n / → (Windows, Linux)
            state["sel"] = (state["sel"] + 1) % len(ids)
        elif k in (ord("p"), 2424832, 65361):          # p / ←
            state["sel"] = (state["sel"] - 1) % len(ids)
        elif k == ord("z"):
            cur[0] = max(cur[0] - 1, 0)
        elif k == ord("x"):
            cur[0] = min(cur[0] + 1, len(FOCALS) - 1)
        elif k == ord("a"):
            cur[1] = max(cur[1] - 1, 0)
        elif k == ord("s"):
            cur[1] = min(cur[1] + 1, len(FNUMBERS) - 1)
        elif k == ord("t"):
            groups[cid] = "2F" if groups[cid] == "1F" else "1F"
            if args.config:
                save_camera_groups(args.config, groups)
                print(f"{cid} -> {groups[cid]}  (saved to {args.config})")
        elif k == ord("c"):
            f, n = params(cid)
            cv2.imwrite(f"{cid}_{groups[cid]}_{f}mm_F{n:g}.png", img)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
