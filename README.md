# CameraPositionSimulator

体育館の撮影対象エリアを囲むように多数のカメラを配置し、各カメラからの見え方(画角・被写界深度)を
事前にシミュレーションするためのツール群。

## generic-venue-with-72camera

任意の体育館・任意のスポーツに使える、72台カメラ配置の自動生成＋3Dシミュレータ。
体育館と撮影対象エリアの寸法・位置をコンフィグファイルで与えるだけで、対象エリア中心を囲むように
360度を等分した角度でカメラを壁際に自動配置し、各カメラのレンズ(焦点距離・F値)も
画角内＋被写界深度内に収まるよう自動選定する。

詳細は [`generic-venue-with-72camera/README.md`](./generic-venue-with-72camera/README.md) を参照。

```
cd generic-venue-with-72camera/3D-viewer-application
pip install -r requirements.txt
python generate_scene.py --config configs/atsugi.json --out scene.json
python viewer.py --config configs/atsugi.json
```
