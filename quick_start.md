# 画像配信とSLAM評価

リポジトリのルートで実行します。画像を配信する場合は、手元のROS 2のbagを `assets/` 配下に置いてください。

```bash
cp -n .env.example .env
docker compose up --build -d
```

ブラウザで [http://localhost:8000](http://localhost:8000) を開きます。設定や操作の詳細は [README](README.md) を参照してください。

## 外部SLAMとの連携（任意）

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
