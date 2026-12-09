# generic-venue-multi-layer

任意の体育館・**自由なカメラ配置・任意の階数(1F/2F/3F...)** に対応した3Dシミュレータ。
`generic-venue-with-72camera`(体育館の壁沿いに72台を自動生成)をさらに一般化したもの。

## generic-venue-with-72camera との違い

| | generic-venue-with-72camera | generic-venue-multi-layer |
|---|---|---|
| カメラ配置 | 体育館と撮影対象エリアの寸法から自動生成(壁との交点) | **コンフィグで(x,y,フロア)を明示指定**(壁沿い以外の自由な位置も可) |
| フロア数 | 1F/2Fの2つ固定 | **任意の数・任意の名前**(1F/2F/3F...)をコンフィグの`floors`で定義 |
| カメラ高さ | フロアごとに固定のZ(1F=1.0m/2F=5.0m) | 同様にフロアごとのZだが、フロア数に応じて何段でも定義可 |
| 1F/2F切替 | ビューア上で選択中カメラの高さを切替可能(`t`キー) | **なし**(位置・フロアはコンフィグで固定。変えたい場合はコンフィグを編集) |
| 電源配線のループ | 体育館1棟ぶんの壁を1本のループとして展開 | **フロアごとに独立したループ**(`wiring_perimeter`)。配線禁止角もフロアごとに個別 |
| カメラ→配線ループの関係 | カメラは常にループ(壁)の上にある前提 | カメラがループから離れていてもよい(**最近接点への引き込み線(drop)** を自動計算してケーブル長に加算) |
| レンズ選択肢 | 16〜35mm(1mm刻み)+70〜400mm(10mm刻み)、F2.8〜F16(1/3段) | **同一**(`camera.py`は共通) |

## 使い方

```
cd 3D-viewer-application
pip install -r requirements.txt

# 1) venueコンフィグからレンズを自動選定して scene.json を生成(桷志田体育館の解析結果を同梱)
python generate_scene.py --config configs/blue_sakuya.json --out scene.json

# 2) ビューアで確認
python viewer.py                      # GUIを起動
python viewer.py --camera CAM_1F_01   # 最初に選択するカメラを指定して起動
python viewer.py --export out         # 全カメラの画像(Placement/FOVタブ)を out/ に書き出す
```

`run_viewer.bat` をダブルクリックしても起動できる(事前に `generate_scene.py` で `scene.json` を作っておくこと)。

### 操作

ビューアは2つのタブを持つ。上部のタブをクリック、または `1`/`2` キーで切り替える。

- **タブ1: Placement / FOV** — 平面図クリック=カメラ選択／`n`・→＝次へ／`p`・←＝前へ／
  `z`・`x`＝焦点距離 −/＋／`a`・`s`＝F値 −/＋／`c`＝画像保存／`q`・Esc＝終了
- **タブ2: Power Wiring** — 平面図クリック=電源タップ選択／`n`・→＝次へ／`p`・←＝前へ。
  選択中タップのケーブルだけ濃い色＋配線長表示、他のタップは目立たない色で配線長は非表示。

カメラの位置・フロアはコンフィグ/scene.json側で固定のため、このビューアに編集機能はない
(1F/2F切替のような機能は持たせていない)。配置を変えたい場合はコンフィグを編集して
`generate_scene.py` を再実行する。

## コンフィグファイル (`configs/*.json`)

```json
{
  "gym": {"width": 34.06, "depth": 50.48},
  "target_area": {"x": 7.31, "y": 36.57, "width": 19.79, "depth": 8.74},
  "target_height": 1.5,
  "floors": [
    {"id": "1F", "height": 1.0, "wiring_perimeter": {"x": 0, "y": 0, "width": 34.06, "depth": 50.48}},
    {"id": "2F", "height": 5.0, "wiring_perimeter": {"x": 0, "y": 0, "width": 34.06, "depth": 50.48}},
    {"id": "3F", "height": 10.0, "wiring_perimeter": {"x": 0, "y": 0, "width": 34.06, "depth": 50.48}}
  ],
  "cameras": [
    {"id": "CAM_1F_01", "floor": "1F", "x": 7.01, "y": 48.79},
    ...
  ]
}
```

| フィールド | 内容 |
|---|---|
| `gym.width` / `gym.depth` | 体育館の幅・奥行き [m](平面図の描画範囲として使用) |
| `target_area` | 撮影対象エリアの矩形(`x`,`y`=左下隅, `width`, `depth`) [m] |
| `target_height` | 狙い点(カメラが向く点)の高さ [m] |
| `floors` | フロアのリスト。各フロアは `id`(任意の名前)・`height`(Z座標 [m])・`wiring_perimeter`(そのフロアの電源配線ループとなる矩形)を持つ |
| `cameras` | カメラのリスト。各カメラは `id`・`floor`(floorsのidと対応)・`x`・`y` [m] を持つ。`focal_mm`/`f_number` を明示すればその値を使い、省略すれば `generate_scene.py` が自動選定する |

### `configs/blue_sakuya.json` について

`blue_sakuya/桷志田体育館.pptx` の解析結果(`blue_sakuya/ANALYSIS.md` 参照)から作成したコンフィグ。

- 体育館寸法(34.06m×50.48m)は、ハンドボールコート(規格40m×20m)を基準スケールとして
  俯瞰図画像のピクセル座標から推定した近似値。
- `target_area` はスライド3「メインの撮影範囲」(ゴールエリア、床の赤+濃い黄色のゾーン)を
  同じ方法で画像から測定したもの。
- カメラの(x,y)は、スライド4〜5〜6で視認した壁沿いのクラスタ(帯)ごとに、実際に確認した台数
  (1F=12、2F=50、3F=10、合計72台)を**均等配置で近似**したもので、1台ごとの正確な実測座標ではない。
  台数・フロアの割り当て・おおよその分布(密集している壁/していない壁)は実際の計画図と一致するよう
  検証済みだが、各カメラの正確な位置が必要な場合はコンフィグを直接修正すること。
- フロアの高さ(1F=1.0m/2F=5.0m/3F=10.0m)は実測値ではなく、階高の一般的な想定値。

## `power.py` の電源配線ロジック(フロア別・自由配置対応)

基本的な制約は `generic-venue-with-72camera` と同じ(1タップ4台まで／タップ位置はそのグループの
真ん中／配線は壁沿いのみ／撮影対象から最も遠い角をまたがない／フロアが違えば別系統)。

違いは、各フロアの配線ループ(`wiring_perimeter`)を**フロアごとに独立**させたことと、
カメラがそのループの上にあるとは限らない(自由配置)前提に対応したこと。具体的には:

1. 各カメラについて、そのフロアの `wiring_perimeter`(矩形)上の最も近い点(垂線の足)を求める。
2. その投影点を使って、`generic-venue-with-72camera` と同じ「周長座標でソートして4台ずつ」
   「配線禁止角を起点に周長をほどく」処理を行う。
3. 実際のケーブル長は「カメラの実位置→投影点(引き込み線, drop)」＋「投影点→タップ(壁沿い)」の合計。
   カメラがちょうど壁上にあれば drop=0 になり、壁沿い配置(旧版)と同じ結果になる。

## ファイル

- `generate_scene.py` — venueコンフィグから、各カメラのレンズ(焦点距離・F値)を自動選定して `scene.json` を生成
- `configs/blue_sakuya.json` — 桷志田体育館(ハンドボール、1F/2F/3F・自由配置)のコンフィグ例
- `scene.json` — 生成されたシーン定義データ(`generate_scene.py`の出力。手で編集しても可)
- `world.py` — `scene.json` からワールド座標系の線分ジオメトリとカメラを構築(フロア数は可変)
- `power.py` — フロアごとに独立した電源配線の自動計画(自由配置対応)
- `camera.py` — 内部・外部パラメータと投影、レンズ選択肢(`generic-venue-with-72camera`と同一)
- `viewer.py` — GUI。タブ1(Placement/FOV)とタブ2(Power Wiring)を持つ

座標系・内部/外部パラメータ・被写界深度の計算式などの詳細は
[`../basketball-court-with-72camera/3D-viewer-application/README.md`](../basketball-court-with-72camera/3D-viewer-application/README.md)
を参照(本プロジェクトも同じモデルを使用)。
