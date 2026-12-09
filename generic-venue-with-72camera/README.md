# generic-venue-with-72camera

任意の体育館・任意のスポーツに使える、72台カメラ配置の自動生成＋3Dシミュレータ。
`basketball-court-with-72camera`（厚木の体育館・事前決定済みの配置）を汎用化したもの。

## 厚木版との違い

| | basketball-court-with-72camera | generic-venue-with-72camera |
|---|---|---|
| カメラ配置 | 写真から手動でプロットした固定配置(1F20台+2F51台=71台) | **体育館と撮影対象エリアの寸法だけから自動生成**(`generate_scene.py`) |
| カメラ台数 | 71台 | 既定72台(`--num-cameras`で変更可) |
| 配置ロジック | なし(事前に決め打ち) | 撮影対象エリア中心から360°/72台=5°刻みに光線を飛ばし、体育館の壁との交点に配置 |
| カメラ高さ | 1F=1.0m/2F=5.0m で固定 | 既定は奇数番号=1F(1.0m)/偶数番号=2F(5.0m)。**ビューア上で選択中カメラの高さを1F⇔2Fに切替可能** |
| 狙い点 | 撮影対象エリア中心、Z=0(床面) | 撮影対象エリア中心、**Z=1.5m**(`--target-height`で変更可) |
| レンズ選択肢 | 16〜35mm(1mm刻み)+70〜400mm(10mm刻み)、F2.8〜F16(1/3段) | **同一**(`camera.py`は厚木版と同じ内容) |
| 初期レンズ値 | 手作業で選定(`data/preset-params-for-each-cameras.png`) | 対象エリア全体が画角内＋被写界深度内に収まるよう自動探索 |
| コート/ゴールの描画 | バスケットコート・ゴールの形状を描画 | スポーツ非依存のため、撮影対象エリアの矩形のみ描画 |

## 使い方

体育館・撮影対象エリアの寸法/位置は、**コンフィグJSONファイル**で与える(CLI引数で個別に与えることも可能)。

```
cd 3D-viewer-application
pip install -r requirements.txt

# 1) コンフィグファイルから scene.json を自動生成(厚木の体育館の実寸を使った例を同梱)
python generate_scene.py --config configs/atsugi.json --out scene.json

# 1') コンフィグを使わずCLI引数だけで指定することも可能
python generate_scene.py --gym-width 40 --gym-depth 24 --target-width 18 --target-depth 9 --out scene.json

# 2) ビューアで確認
python viewer.py                 # GUIを起動
python viewer.py --camera CAM01  # 最初に選択するカメラを指定して起動
python viewer.py --export out    # 全カメラの画像を out/ に書き出す
```

`run_viewer.bat` をダブルクリックしても起動できる(事前に `generate_scene.py` で `scene.json` を作っておくこと)。

### コンフィグファイル (`configs/*.json`)

体育館のwidth/depthと、撮影対象エリアのwidth/depth・位置(x, y)をまとめて指定する。

```json
{
  "gym": {"width": 45.5, "depth": 33.5},
  "target_area": {"width": 15.0, "depth": 10.382, "x": 4.7, "y": 19.418},
  "target_height": 1.5,
  "camera_height": {"1F": 1.0, "2F": 5.0},
  "num_cameras": 72,
  "margin": 0.05
}
```

| フィールド | 内容 |
|---|---|
| `gym.width` / `gym.depth` | 体育館の幅・奥行き [m] |
| `target_area.width` / `target_area.depth` | 撮影対象エリアの幅・奥行き [m] |
| `target_area.x` / `target_area.y` | 撮影対象エリア左下隅の座標 [m](体育館左下隅が原点)。**省略すると体育館の中心に自動配置** |
| `target_height` | 狙い点(カメラが向く点)の高さ [m]。省略時 1.5 |
| `camera_height.1F` / `camera_height.2F` | 奇数/偶数番号カメラの高さ [m]。省略時 1.0 / 5.0 |
| `num_cameras` | カメラ台数。省略時 72 |
| `margin` | 画角に残す片側の余白比率。省略時 0.05(5%) |

`configs/atsugi.json` は厚木の体育館(`basketball-court-with-72camera`)の実寸(体育館45.5m×33.5m、
3on3撮影エリア15.0m×10.382m、位置x=4.7,y=19.418)をそのまま使ったコンフィグ例。
`target_height`等は省略しており、既定値(1.5m / 1.0m・5.0m / 72台 / 5%)が使われる。

### 操作

平面図をクリック＝カメラ選択／`n`・→＝次へ／`p`・←＝前へ／`z`・`x`＝焦点距離 −/＋／`a`・`s`＝F値 −/＋／
**`t`＝選択中カメラの高さを1F(1.0m)⇔2F(5.0m)に切替**／`c`＝画像保存／`q`・Esc＝終了

## `generate_scene.py` のロジック

1. **撮影対象エリアの配置**: 体育館の中心に、指定したwidth×depthの矩形を置く。狙い点(look-at target)は
   その矩形の中心(X,Y)、高さ `--target-height`(既定1.5m)。
2. **カメラの水平位置**: 狙い点を中心に、360度を `--num-cameras`(既定72)等分した角度ごとに、
   体育館の矩形(4辺の壁)との交点を計算し、そこにカメラを置く(`wall_intersection`)。
   体育館が正方形でない場合、角度は均等でも壁沿いの間隔は均等にならない(辺までの距離が角度によって
   変わるため)。これは仕様どおりの挙動。
3. **カメラの高さ**: 1〜72の番号を振り、奇数番号を「1F」グループ(既定Z=1.0m)、偶数番号を
   「2F」グループ(既定Z=5.0m)として初期配置する(`--camera-height-1f`/`--camera-height-2f`で変更可)。
   暫定ルールのため、ビューア側で任意のカメラの高さをその場で1F/2Fに切り替えて見え方を比較できる。
4. **レンズの初期値**: `camera.py` の `FOCALS`(16〜35mm 1mm刻み＋70〜400mm 10mm刻み、basketball版と同一)
   の中から、撮影対象エリアの床面4隅が余白`--margin`(既定5%)を残して画角に収まる**最長**の焦点距離を選ぶ。
   さらにその焦点距離で被写界深度(ピントは狙い点、許容錯乱円0.03mm)が対象エリアの奥行き全体を
   覆うように、`FNUMBERS`(F2.8〜F16、basketball版と同一)の中からF値を絞り込む。
   体育館が極端に小さい/対象エリアが大きいなど、どう頑張っても画角や被写界深度に収まらないカメラは
   最も広角・絞り込んだ値のまま残し、ビューア上で `OUT OF FRAME` / `PARTLY OUT OF FOCUS` と表示する
   (basketball版で23台が同様の理由で画角外になっていたのと同じ考え方)。

## ファイル

- `generate_scene.py` — コンフィグJSON(またはCLI引数)から `scene.json` を生成
- `configs/atsugi.json` — 厚木の体育館の実寸を使ったコンフィグファイルの例
- `scene.json` — 生成された体育館・撮影対象エリア・カメラ配置とレンズ初期値の定義データ(`generate_scene.py`の出力。手で編集しても可)
- `world.py` — `scene.json` からワールド座標系の線分ジオメトリとカメラを構築(1F/2F切替に対応)
- `camera.py` — 内部・外部パラメータと投影、レンズ選択肢(`basketball-court-with-72camera`と同一)
- `viewer.py` — GUI(平面図＋カメラビュー、1F/2F高さ切替キー `t` を追加)

座標系・内部/外部パラメータ・被写界深度の計算式などの詳細は
[`../basketball-court-with-72camera/3D-viewer-application/README.md`](../basketball-court-with-72camera/3D-viewer-application/README.md)
を参照(本プロジェクトも同じモデルを使用)。
