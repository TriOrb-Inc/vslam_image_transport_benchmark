# 画像配信とSLAM評価

リポジトリのルートで実行します。画像を配信する場合は、手元のROS 2のbagを `assets/` 配下に置いてください。

```bash
cp -n .env.example .env
docker compose up --build -d
```

ブラウザで [http://localhost:8000](http://localhost:8000) を開きます。設定や操作の詳細は [README](README.md) を参照してください。

## 任意のSLAMで計測する

1. 画像の配信先をSLAMの購読トピックに合わせます。別ホストの場合は各側の `ROS_LOCALHOST_ONLY=0` と `ROS_DOMAIN_ID` を確認します。H.264の外部復号では、GUIに表示される受信コマンドを復号側で先に実行します。
2. 「姿勢ログを保存」をONにし、SLAMの姿勢トピック・型・基準カメラを指定します。返す姿勢の `header.stamp` は対応する基準画像と同じ時刻にしてください。
3. 配信終了後に「SLAM評価」でGTと「推定軌跡 → ホスト」から同じ走行の軌跡を選びます。「評価を自動保存」の印がある軌跡は、実験結果と同じ [`result/runs/<run_id>/`](README.md#実験idごとの保存先) にXY平面とヨー角の評価を記録します。

## TriOrb用の補助スクリプト（任意）

以下の手順では、別途用意した `result/triorb_adapter/` のスクリプトを使います。これらのスクリプトは本リポジトリに含まれません。

### SLAMの起動

`bash result/triorb_adapter/slam.sh [start|restart|status|stop] [地図ファイル]`

```bash
bash result/triorb_adapter/slam.sh
```

### SLAMの記録

```bash
bash result/triorb_adapter/record_docker.sh --output captures/raw.txt
```

### キーフレームの出力

```bash
python3 result/triorb_adapter/export_keyframes.py
```

### その他の操作

| 操作 | コマンド |
|---|---|
| 状態確認 | `bash result/triorb_adapter/slam.sh status` |
| 地図再読み込み・再起動 | `bash result/triorb_adapter/slam.sh restart` |
| 停止 | `bash result/triorb_adapter/slam.sh stop` |
