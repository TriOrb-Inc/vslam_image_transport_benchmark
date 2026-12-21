# vslam_image_transport_benchmark

`assets/` にあるROS 2の画像bagを、raw配信・遅延配信・H.264配信の3タブで切り替えて配信し、TUM形式の基準軌跡（GT）と推定軌跡（SLAM）を比較するツールです。ROS 2 JazzyのDockerコンテナで配信APIとWeb UIを起動し、標準の `ros2 bag play` から通常のROS入力経路で画像を送ります。SLAMへの起動・停止・リセットなどの指令は行いません。

配信から推定姿勢の受信までの遅延（E2E）と情報の古さ（AoI）も計測できます。

## 起動

LinuxホストのDocker EngineとDocker Composeを使用します。SLAMとDDS通信するため、コンテナはホストネットワーク・IPC名前空間を共有します。画像配信用のbagは同梱していないため、手元のROS 2のbagを `assets/` 配下に置いてください。

```bash
cd ~/MyWorkspace/vslam_image_transport_benchmark
cp .env.example .env
docker compose up --build -d
```

ブラウザで **http://localhost:8000** を開きます。

1. 上部の「raw配信」「遅延配信」「H.264配信」からタブを選びます。
2. `assets/` 配下のbagを選びます。配信する画像や配信先topicを変更する場合は、サイドバーの「トピック変換」を開きます。
3. 「トピック変換」の下にある「再生設定」で再生速度などを指定します。遅延配信とH.264配信では、共通設定の下に各モードの条件が表示されます。姿勢を計測する場合は「SLAMの遅延・鮮度を計測」を有効にし、姿勢トピックと基準カメラを指定します。
4. 「配信開始」を押します。変換ノードの準備後、DDSの接続待ちとして2秒待って再生します。
5. 「画像配信」で画像を、「SLAM評価」で計測値を確認します。終了時に実験条件と統計が `result/runs/` に自動保存されます。終了後は「SLAM評価」の「実験結果」で「ホスト」を選び、保存されたJSONを読み込みます。
6. 途中で中止するときは「停止」を押します。未送出の画像は破棄し、最後のプレビューは残します。

「トピック変換」では、bagの画像トピックを一覧の順に `camera1`、`camera2`、… と表示します。番号はbagごとに決まり、取り付け位置やトピック名、`frame_id` に依存しません。`camera1` のチェックを外しても、基準カメラの選択や追加遅延の設定、実験結果には `camera2` がそのままの番号で表示されます。

`SOURCE` はbagに記録されたトピック名です。配信先欄が空欄（`-`）のときは同じ名前で配信します。変更するカメラだけ配信先を入力してください。Previewの `topic` には実際に使う配信先を表示します。

Previewの解像度と画像形式は、bag選択時にトピックごとの先頭画像から取得します。配信中は受信した画像の値を優先します。`Image` では幅・高さ・`encoding` を読み、`CompressedImage` では画像ヘッダーのサイズと、`format` に記録された元の画像形式を使います。元の形式がない場合は圧縮形式と画像のカラーモードを表示します。取得できない項目は `—` で表示します。

再生中・終了処理中はタブと条件を固定します。モードを変更するときは停止または自然終了を待ってください。

```bash
docker compose logs -f benchmark
docker compose down
```

`assets/` は読み取り専用でマウントされ、Dockerビルドには含めません。Web UIの変更後は再ビルドしてください。ホスト側にROSやNode.jsをインストールする必要はありません。

Dockerソケットへのアクセスが拒否される環境では、Dockerを実行できるユーザーで上記コマンドを実行してください。

## 3つの配信モード

| モード | ROS上の経路 | 画像の扱い |
| --- | --- | --- |
| raw配信 | bag → 指定topic | 記録したメッセージをそのまま配信 |
| 遅延配信 | bag → 内部topic → 遅延ノード → 指定topic | 撮影stamp・frame ID・画素を保持して送出だけ遅らせる |
| H.264配信 | bag → 内部topic → encoder → 共有帯域制限（任意） → `指定topic/ffmpeg` → decoder → 指定topic | 撮影stamp・frame ID・解像度・元のencodingを保持し、画素をH.264圧縮 |

変換処理はカメラごとに独立したC++ノードで動かし、Web APIやJPEGプレビューから分離しています。内部入力topicは実行ごとに変え、前回の画像が次回の入力に入らないようにしています。

### 遅延配信

- 基本遅延: 0〜5000 ms。0 msは同じ変換経路を通す対照実験です。
- カメラ別の追加遅延: 選択したsource topicごとに0〜5000 ms。基本遅延に加算します。
- 揺らぎ: ±0〜1000 msの一様乱数。各カメラの基本＋追加遅延は揺らぎの幅以上にします。
- 「揺らぎの与え方」の「共通」（`common`）はseedと撮影時刻から揺らぎを決めます。画像が途中で欠けても、同じ `header.stamp` の画像には全カメラで同じ揺らぎが加わります。撮影時刻が1 nsでも異なる場合は共通になりません。
- 「独立」（`independent`、既定）はカメラごとに別の乱数列を使います。seedは0〜2147483647です。同じカメラ順・受信順・seedなら要求遅延列を再現できます。実際の送出時刻にはOSやDDSの処理も影響します。
- 保留数: カメラごと1〜10000枚（既定200）。メモリ上限は全カメラ合計16〜4096 MiB（既定256）をカメラ数で均等に割り当てます。これは保留する画素の上限で、DDS・プロセス全体のメモリ上限ではありません。

受信callbackではsleepせず、単調時計で送出期限を管理します。揺らぎが大きくてもカメラ内のFIFO順を保ちます。そのため要求した揺らぎと実測の滞留時間は一致しないことがあります。上限に達した場合は新しく到着した画像を破棄し、破棄数へ加算します。

`header.stamp` の変更やフレーム順序逆転は行いません。IMU・LiDARとの時計ずれを再現する機能ではありません。自然終了時は `/clock` が止まっても単調時計で保留画像を排出します。

### H.264の品質とI/Pフレーム

`ffmpeg_image_transport` と共通の `ffmpeg_encoder_decoder` ライブラリと `FFMPEGPacket` メッセージを使用します。現在のencoderはCPUの `libx264`、カメラごとに1 threadです。GPU encoderへの切替は未実装です。

| 設定 | 範囲・動作 |
| --- | --- |
| CRF | 0〜51。小さい値ほど高品質。小数も指定可能 |
| QP | 整数0〜51。量子化値を固定して比較 |
| 目標ビットレート | 64〜100000 kbit/s、カメラごと。平均ビットレートの目標であり厳密なCBRではない |
| GOP | 1〜300。1は全I、NはIフレーム1枚＋Pフレーム最大N−1枚 |
| preset | ultrafast〜veryslow。圧縮効率とCPU負荷を比較 |
| decoder | 配信ホスト内、または別ホスト |

`B-frame=0`、`tune=zerolatency`、先読み無効、シーン切替によるIフレーム自動挿入無効、closed GOPで動作します。各実行の先頭はキーフレームです。GOPは**encoderが受け取ったフレーム列**に対する間隔で、bag内の欠落前のフレーム数ではありません。

ビットレート制御に使うfpsは、topicごとのbag記録時刻から `(枚数−1)/(最終時刻−先頭時刻) × 再生速度` で算出し、JSONの `source_frame_rates` に残します。1枚だけなど推定不能な場合は20 Hz×再生速度を使い、対象を `frame_rate_fallback_sources` に記録します。

入力は `mono8`・`rgb8`・`bgr8`、正の偶数幅・偶数高さに対応します。途中で解像度・encodingが変わるbagはエラーにします。内部画素形式は `yuv420p` なので、CRF/QP=0でも色変換を含めた元画素の完全一致を保証しません。

H.264区間はreliable / depth 64、変換ノードのraw入出力はreliable / depth 5です。受信側はPTSの不連続や巻き戻りを検出するとdecoderを再初期化し、次のキーフレームから復帰します。送信側を途中から購読する場合もキーフレームを待ちます。ネットワーク損失・再接続時の結果は別条件として評価してください。

### 送信帯域を全カメラで共有する

「送信帯域の上限（全カメラ合計）」は0で無制限、1〜1,000,000 kbpsで制限ありです。1眼あたりの符号化目標と個別に設定します。例えば4眼とも目標200 kbps、合計上限1,000 kbpsにすると、平均目標が800 kbpsでも大きなIフレームが重なると送信待ちが発生します。

上限を指定すると、圧縮パケットを受け取った順に1本のFIFOで処理します。ペイロードのバイト数 × 8 ÷ 上限（kbps）に相当するミリ秒を単調時計で待ってから、パケット単位で送出します。実回線でのパケット分割、DDSヘッダ、再送、下りの姿勢通信はモデルに含みません。別ホスト構成ではこの待ち時間に実際のネットワーク遅延も加わります。

共有バッファの上限（16〜4096 MiB、既定256）または送信完了までの計算上の待ち時間30秒を超える新着パケットを破棄します。自然終了ではキューを排出し、途中停止では保留分を破棄します。`run.transport.bandwidth` に合計の受信・送出量、最初の受信から最後の送出までの実効ペイロード速度（`payload_kbps`）、待ちを含む滞留時間、バッファ不足・待ち時間超過・停止による破棄数を分けて保存します。

## 別ホストでH.264を受信する

送信側・受信側の両方に本ツールのDockerイメージを用意します。H.264タブでdecoderを別ホストにすると、配信開始前に受信コマンドを取得できます。受信側で先に起動してから配信してください。H.264は本ツールのdecoder購読とDDS接続の成立を確認してからbagを再生し、準備後10秒以内に接続が確認できなければ開始をエラーにします。単なる圧縮packetの観測ノードではこの確認を満たしません。

次の例では `camera1` の配信先を `/triorb/camera1/image` に設定しています。実際の配信先に合わせて `--input` と `--output` を変更してください。

```bash
# 受信ホスト: SLAMと同じROS_DOMAIN_ID / RMWを設定する
docker compose run --rm --no-deps \
  -e ROS_LOCALHOST_ONLY=0 -e ROS_DOMAIN_ID=0 benchmark \
  python3 -m benchmark.receiver \
  --input /triorb/camera1/image/ffmpeg \
  --output /triorb/camera1/image
```

各カメラにつき1つ起動します。送信側も `.env` の `ROS_LOCALHOST_ONLY=0` にして、DDSが相互に通信できるネットワークを使います。受信側が同じホストならlocalhost制限を解除する必要はありません。

外部decoder使用時は送信側でraw画像を生成・購読しないため、送信側画面の画像プレビューとdecode統計は表示しません。送信のI/P枚数・圧縮サイズ・encoder処理時間は確認できます。SLAMは従来どおりraw `Image` を購読します。

受信側の計測値を残す場合は、receiverへ `--stats-output /results/camera1.json` を追加し、コンテナの `/results` をホストへマウントしてください。JSONは定期更新され、停止後も残ります。外部受信は固定topicを使うため、強い通信滞留や送信側の重複を含む試験では、実験間に送受信ノードと滞留を解消してから再開してください。通常の再生し直しはPTSの巻き戻りを検出しますが、複数送信元の混在をrun IDで排除する仕組みではありません。

## 計測値と実験結果

[SLAM評価](http://localhost:8000/#evaluation) では、XY軌跡の下に配信条件と各段階の統計を表示します。実験結果JSONを選んでいない場合は、配信中だけ「計測中」として現在の試行を表示します。保存済みの結果を見ているときは、その選択を解除すると配信中の計測値に戻ります。

自然終了・途中停止・エラー終了時に、配信サーバーが試行ごとに **`result/runs/benchmark-<run_id>.json`** を自動保存します。ブラウザを閉じても保存されます。終了済みの試行は画面に自動表示されません。左の「評価ファイル」で「実験結果」の「ホスト」を開き、対象のJSONを選んで「読み込む」を押してください。手元にある実験結果JSONは「クライアント」からも開けます。軌跡ファイルは不要です。

JSONには実験条件・時刻・ROS環境・sourceの予定枚数・各段階の統計・ログを収録します。プレビュー画像は保存しません。サーバーを再起動すると、保存済みの最新の試行をAPIの状態として復元します。`GET /api/status` の `result_file` と `result_save_error` で保存先と書き込みエラーを確認できます。`GET /api/run-export` からも実行中の途中経過または直近の結果を取得できます。

`GET /api/bags` の `topics[].camera_number` は1から始まるカメラ番号です。`GET /api/status` の `camera_numbers` と保存JSONの `run.camera_numbers` には、その試行で選択した配信元トピック名と番号の対応が入ります。番号の記録がない過去の結果は、元のbagの画像トピック順で表示します。元のbagが見つからない場合は結果に残った配信元の順で表示します。

- `received_frames` / `published_frames` / `dropped_frames`: 各変換ノードで観測した枚数。DDSへ届く前の欠落はこの破棄数に含まれないため、bagの `expected_source_frames` とも比較します。
- `keyframes` / `pframes`: H.264の実際の出力枚数。設定したGOPと合わせて確認します。
- `input_bytes` / `output_bytes`: 画像または圧縮payloadの総バイト数。DDS・ネットワークヘッダは含みません。
- `duration_mean_ms` / `duration_max_ms`: 全実行期間の平均・最大。遅延モードは受信callbackからpublishまでの滞留、H.264はencoder／decoder各処理の時間です。
- `duration_p95_ms`: 直近最大2048件の95パーセンタイル。端末間の通信時間やSLAM処理時間は含みません。
- `queued_frames` / `buffer_bytes` / `peak_buffer_bytes`: 遅延キューの保留数・画素バイト数。

### 姿勢の遅延と鮮度を測る

3つの配信モードで「SLAMの遅延・鮮度を計測」を有効にできます（既定OFF）。有効時は再生前に姿勢トピックの接続を最大5秒待ちます。画像入力後に配信を始める推定器にも対応するため、未接続の場合はログに残して再生し、購読を続けます。部分オフロードでは配信ホストを車載側に置き、サーバーから戻る補正姿勢のトピックを選びます。メッセージは `geometry_msgs/msg/PoseStamped` または `nav_msgs/msg/Odometry` を使います。

**姿勢の `header.stamp` は基準画像の撮影時刻とナノ秒まで一致させてください。** 現在時刻に外挿した姿勢や受信時刻に書き換えた姿勢は、元の画像と照合できません。基準画像は変換前に購読します。通常配信では配信先がそのまま観測点です。計測用の基準画像はreliable / depth 10、姿勢はbest effort / depth 100で購読します。計測時は基準画像の購読負荷が加わるため、比較する全条件で同じ計測設定を使ってください。

| 指標 | 計算と解釈 |
| --- | --- |
| E2E 遅延 | 同じ撮影時刻の姿勢を配信ホストで最初に受信した時刻から、基準画像のbag配信時刻を引きます。撮影からbag記録までや、ロボットが実際に補正を適用するまでの時間は含みません。 |
| AoI | 最初から最後の基準画像の配信まで一定周期（既定50 ms）で、その時点で受信済みの最新の撮影時刻に対応する画像を探し、配信からの経過時間を求めます。姿勢が途切れても増加します。 |
| しきい値超過率 | 有効なAoIのうち、しきい値（既定200 ms）を超えた割合です。初回姿勢より前は未定義（`null`）で、未受信の周期数と初回姿勢までの時間を別に表示します。 |
| 姿勢の更新間隔 | 最新の撮影時刻を更新した姿勢の受信間隔です。古い姿勢が遅れて届いた場合もE2Eには含め、最新の姿勢は維持します。 |

bagの過去の撮影日時は照合にだけ使います。配信時刻は同一ホストのDDS送信時刻を単調時計に換算し、取得できない場合や現在との差が0〜10秒の範囲外の場合は画像購読時刻で代用します（`fallback_frames`）。姿勢は計測用コールバックの開始時刻で記録します。画像stampの重複、対応画像なし、送信より前の受信、同一stampの姿勢の再受信はE2Eの集計対象から外し、件数を記録します。

自然終了ではキュー排出後も姿勢を待ちます（既定2秒）。最後の画像より後の応答もE2E・更新間隔に含め、AoIの評価期間は延長しません。途中停止では追加の待機を省きます。「実験結果」に平均・中央値・P95・最大を表示し、グラフは最大400区間の各最大値を示します。

保存JSONの `run.timing_metrics` に統計、`run.timing_trace` に画像・姿勢の時刻と照合結果、AoIの各周期の値を収録します。nsの時刻は精度維持のため文字列です。画像・姿勢は各25万件、AoIは100万周期が上限で、超過時は `timing_metrics.error` に記録します。姿勢の座標は保存しないため、ATE・RPE用には同じ試行の軌跡を別途TUM形式で保存してください。

### 処理段階別のフレーム数と診断JSON

「処理段階別のフレーム数」（`run.frame_counts`）で各カメラの受信・送出・破棄を確認します。「未着」は前段の送出数を下回った分で、処理中の画像や観測側の取りこぼしも含みます。bag予定枚数との差は自然終了後に計算します。基準画像の観測とプレビューは独立した購読点です。SLAM内部の件数は未観測なら「—」となります。

診断JSONを取り込めるのは、**このホストで直近に自然終了または途中停止した試行**だけです。次の配信を始める前に「SLAM評価」で「実験結果」の「ホスト」を開き、その試行の保存済みJSONを読み込みます。「診断JSONを取り込む」から同じ試行の件数を指定すると、保存済みJSONが自動更新されます。それ以前の試行と「クライアント」から開いた実験結果は閲覧専用です。

以下は外部デコーダを使う場合の診断JSONの例です。SLAMの項目は取得できたものだけで構いません。再度取り込むと前の診断値を置き換えます。

```json
{
  "diagnostics": {
    "received_images": 248,
    "synced_bundles": 62,
    "dispatched_bundles": 61,
    "dropped_overflow": 1,
    "dropped_stale": 0,
    "processed_bundles": 61,
    "successful_poses": 60
  },
  "external_receivers": {
    "/triorb/camera1/image": {
      "received_frames": 62, "published_frames": 62, "dropped_frames": 0
    }
  }
}
```

- `received_images` は画像枚数、`successful_poses` は姿勢数、ほかのSLAM項目は画像の組数です。同期成立数に対し、引き渡し数と、キューあふれ・期限切れで破棄した組数を記録します。各項目は0以上の整数で、`diagnostics` の中またはJSON直下に置けます。
- `external_receivers` は任意です。外部デコーダを使った場合に限り、配信先raw topicをキーに `--stats-output` の受信・送出・破棄の3項目をまとめます。連続起動した場合は試行前後の差を使います。
- APIでは `POST /api/run-counters` に `{"run_id":"対象の試行ID","counters":{...}}` としてファイルの内容を渡します。ファイル内にも `run_id` があれば一致を確認します。保存JSONの `run.slam_counts` には対応する件数だけを残します。
- 遅延・H.264では `run.frame_records` に配信元、撮影時刻、出力サイズ、処理時間、要求遅延またはキーフレーム判定を保存します。H.264の出力サイズは共有帯域制限に入る前の値です。帯域制限を有効にすると、カメラとパケットの `pts` を照合して待ちを含む送信時間 `bandwidth_ms` または破棄理由 `bandwidth_drop` を追記します。両キーがない場合は帯域制限ノードの記録がありません。
- フレーム記録の上限は送信側が1眼あたり10万件と20万件の全眼均等配分のうち小さい方、帯域制限側が合計20万件です。超過時は各 `sender.frame_records_truncated` または `bandwidth.frame_records_truncated` が真になります。

比較は原則rate=1、同じ校正・初期状態・同期設定で行います。配信側はSLAMを自動リセットしません。通常配信→遅延0→固定遅延→カメラ別遅延→揺らぎ→H.264品質/GOP比較の順で、条件を1つずつ変えると解釈しやすくなります。

## SLAM評価

画面上部の [SLAM評価](http://localhost:8000/#evaluation) を開きます。左の「評価ファイル」で、項目ごとに読み込み元を選びます。基準軌跡をホストから、推定軌跡をクライアントから読み込むなど、両方を組み合わせて使えます。

- **ホスト** を押すと、配信サーバー上の対象ディレクトリ直下のファイルが更新日時の新しい順に表示されます。ファイルを選んで「読み込む」を押します。
- **クライアント** を押すと、ブラウザを開いている端末のファイルを選べます。対象の欄へのドラッグ＆ドロップにも対応します。

| 評価ファイル | 形式・選択数 | ホスト上のディレクトリ | APIの `kind` |
| --- | --- | --- | --- |
| 基準軌跡（GT） | TUM、1件 | `assets/trajectory/` | `gt` |
| 推定軌跡（SLAM） | TUM、複数可 | `result/triorb_adapter/captures/` | `estimate` |
| 地図のキーフレーム | TUM、1件 | `result/triorb_adapter/keyframes/` | `keyframe` |
| 実験結果 | 配信サーバーが保存したJSON、1件 | `result/runs/` | `run` |

TUMファイルの拡張子は `.txt`、`.tum`、`.traj`、`.dat`、`.csv` です。`.csv` も空白区切りのTUM形式で用意してください。実験結果には `.json` を使います。

**Web UIやAPIの利用者は、上の4ディレクトリ直下にある対象ファイルの一覧と内容を認証なしで読み出せます。** 共有できるファイルだけを配置してください。空ファイル、隠しファイル、シンボリックリンクは一覧に含まれません。

各ファイルの「×」で個別に、「すべて解除」でまとめて選択を解除できます。元のファイルは残ります。画像配信との画面切り替えで選択は維持され、ページを再読み込みすると解除されます。

### 軌跡を比較する

1. 「基準軌跡（GT）」にTUMファイルを1件指定します。GTだけでもXY軌跡、点数、時刻範囲を確認できます。
2. 「推定軌跡（SLAM）」に同じ映像から推定した軌跡を追加します。`raw.txt`、`delay-100ms.txt`、`h264-crf23-gop20.txt` など複数のファイルを読み込むと、自動で比較します。
3. 「時系列誤差」で指標を切り替え、グラフ上でポインタを動かすか「経過時間」を操作して、軌跡上の位置と誤差を確認します。経過時間はGTの先頭を0秒とし、各推定軌跡の最寄りの点を表示します。
4. 「集計JSON」でevoのバージョン、評価条件、各指標の件数・RMSE・平均・中央値・P95・最大値を、「時系列CSV」で対応した時刻ごとのGT・座標合わせ後の姿勢・誤差を保存できます。角度の集計は絶対値、グラフとCSVは符号付きです。

GTと推定軌跡がそろうと、ブラウザからこのアプリのFastAPIサーバーに両方のTUMテキストと評価条件を送信し、[evo](https://github.com/MichaelGrupp/evo) のPython APIで評価します。SSHポート転送で開いた場合の処理先はSSH接続先です。軌跡評価APIは入力と評価結果をメモリ上で処理し、ファイルには保存しません。キーフレームはブラウザ内だけで表示します。録画データやROS環境がなくても、評価APIとTUMファイルがあれば評価できます。

### 地図のキーフレームを重ねる

「地図のキーフレーム」に、地図上の各キーフレームの位置と姿勢を1行ずつ記録したTUMファイルを指定します。XY図の黄色い矢印が機体の位置と向き（ヨー角）です。「キーフレームを表示」のチェックで表示を切り替えられます。矢印にポインタを合わせるか、図を選択して左右キーを押すと、ファイル内の順番、XYZ座標、方位を確認できます。キーフレームだけでも表示できます。

矢印はファイルの座標のまま表示するため、重ねるときはGTと同じ座標系の地図を使ってください。推定軌跡の座標合わせはキーフレームには適用しません。地図作成時と評価時の時刻が異なっても、同じ時刻のキーフレームが複数あっても全点を表示します。誤差の計算や集計JSON・時系列CSVには含めません。

### 入力ファイル

GT、推定軌跡、キーフレームはTUM形式のテキストを使います。1行に1姿勢、空白区切りの8列です。時刻は秒単位で小数点以下9桁まで、位置はm、姿勢はクォータニオンで指定します。

```text
# timestamp tx ty tz qx qy qz qw
1700000000.000000001 0 0 0 0 0 0 1
1700000000.050000001 0.01 0 0 0 0 0 1
```

GTと推定軌跡は撮影時刻と機体の基準点・軸の定義をそろえてください。時刻はナノ秒の整数で照合し、自動シフトや外挿は行いません。同一時刻が連続すると最後の姿勢を採用します。時刻の巻き戻りや不正な行がある場合は、該当ファイルの行番号を表示します。

### 比較方法

- AMRの平面移動を想定し、XY位置とヨー角を評価します。高さ・ロール・ピッチの誤差は集計しません。「座標合わせ」の既定値は「補正なし（共通座標系）」で、入力座標をそのまま比較します。座標系が異なる場合は、最初に時刻が対応した姿勢の位置と方位を合わせる方法や、全対応点のXY二乗誤差を最小にする剛体変換（SE(2)）を選べます。いずれも縮尺は変えません。
- 推定時刻にGT点がない場合、前後のGT点の間隔が「最大欠測間隔」（既定100 ms）以内なら位置を線形補間し、方位は最短方向に補間します。時刻範囲が重ならない推定軌跡は集計から除外し、理由を表示します。
- 位置ATEと方位にはevoの絶対姿勢誤差（APE）を使い、同時刻のXY距離とヨー角差を評価します。移動・回転RPEにはevoの相対姿勢誤差を使い、始点の姿勢から見た相対移動と相対回転を比較します。GTか推定軌跡の欠測が上限を超えた区間をまたぐ組は使いません。組がないときは「—」と表示します。
- 各結果をそれぞれの対応区間で評価します。「対応数／推定数」は評価できた推定点の割合、「GT対応率」は各推定点に最も近いGT点の重複を除いた数を全GT点数で割った割合です。推定頻度や追跡が途切れた区間の影響を受けるため、誤差と併せて確認してください。

「評価条件」の「RPEの基準」で、比較する2点の選び方を変更できます。

| 基準 | 間隔 | 比較する組 |
| --- | --- | --- |
| 時間（既定） | 500 ms、許容幅 ±50 ms | 各終点から指定時間だけ前の最寄りの対応点を始点とする従来の方式 |
| フレーム数 | 1以上の整数 | 対応した推定点を指定数ずつ進めた組。例えば5なら点番号0→5、5→10 |
| 移動距離 | 正の値（m） | 推定軌跡の累積移動距離が指定値に達するたびに区切る |
| 回転角度 | 0°より大きく180°以下 | 推定軌跡の累積回転角度が指定値に達するたびに区切る |

時間以外の3方式は、各連続区間の先頭からevoの標準の組選択（`all_pairs=False`）を適用します。各組の誤差は終点の時刻に記録します。推定頻度や欠落率が異なる実験で同じ時間幅を比べるには「時間」を使います。時刻照合・欠測処理、時間基準の組選択、GT対応率、符号付きの角度表示、P95はアプリ側で補っています。

## トピック設定と接続の確認

「トピック変換」を開き、各カメラの `SOURCE` でbagの画像トピック名を確認します。「配信先トピック」はSLAMが購読する名前に合わせてください。カメラ番号は画面上の表示に使い、ROSのトピック名と画像の `header.frame_id` はその番号から独立しています。

SLAMのカメラ入力と配信元のトピック名が一致する場合は、配信先を初期値のまま使えます。以下は接続確認に使用した4眼bagでの表示名と画像に記録された `header.frame_id` の対応例です。

| 表示名 | `header.frame_id` |
| --- | --- |
| `camera1` | `cam2` |
| `camera2` | `cam0` |
| `camera3` | `cam4` |
| `camera4` | `cam3` |

各カメラの画像は62枚、20 Hz、記録時間3.05秒、1600 × 1300の`mono8`です。併記されている`/ground_truth/pose`は今回の配信対象に含めません。

`.env` の `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY`、`RMW_IMPLEMENTATION` を受信側と合わせます。既定値はSLAMの `slam-core/start.sh` に合わせてdomain `0`、localhost限定 `1` です。別ホストへ配信する場合は双方のlocalhost制限を解除し、DDSが通信できるネットワークを用意してください。

受信側のROS環境で接続と配信頻度を確認します。以下の `/triorb/camera1/image` は実際の配信先に置き換えてください。

```bash
ros2 topic info /triorb/camera1/image --verbose
ros2 topic hz /triorb/camera1/image
```

SLAM側のraw画像購読は `SensorDataQoS().keep_last(1)` です。配信側のraw出力はreliable / volatile / keep last 5、プレビュー側はbest effort / volatile / keep last 1で、SLAM側のbest effort購読と互換にしています。「Preview」の「配信済み画像」は、このアプリのプレビューで受信した画像の合計です。SLAMが全画像を処理したことや、欠落なく配信できたことを保証する計測値ではありません。

調査時のSLAMの既定 `config.json` はLiDARとIMUも有効で、`config_camera_only.json` の校正サイズは800 × 650でした。bagの1600 × 1300とはサイズが異なります。画像と校正を一致させ、入力がないIMU・LiDARは受信設定で無効にする必要があります。受信側の構成・校正・動作管理は本ツールの対象外です。本ツールは原画像をリサイズせず配信します。

精度評価には十分な移動・旋回を含む長いbagを使ってください。4眼×1600×1300×mono8×20 Hzのraw画素は約166.4 MB/s（1.33 Gbit/s）なので、1 GbE越しでは通常配信自体が帯域上限を超えます。

## 再生と時刻

- ROS配信は標準の `ros2 bag play` を使用します。通常配信・遅延モードでは画像データ、header stamp、frame IDを記録時のまま保持します。
- H.264では画素は圧縮により変わりますが、header stampとframe IDは元の値を往復保持します。
- 再生速度は0.1〜4倍。1回再生して終了します。
- `/clock`配信は初期値OFFです。有効にすると40 Hzで配信します。受信側でシミュレーション時刻を使う場合のためのオプションであり、受信ノードの `use_sim_time` 設定を変更する処理は行いません。
- 同じbagを再度再生すると、同じ記録時刻の画像を送ります。時刻の巻き戻りに対する処理は受信側の仕様に依存します。
- 配信先topicを別のpublisherも使用していると、プレビューにはそのpublisherの画像も混ざります。検証では配信先とROS domainを分けてください。
- プレビューは最大4回／秒／topic、640 × 480以内のJPEGです。縮小とJPEG圧縮はプレビュー専用で、ROS上の原画像には適用しません。

## 対応範囲

- 単独の`.db3`（`metadata.yaml`不要）と、`metadata.yaml`を含むSQLite形式の分割rosbag2ディレクトリ。
- 通常配信は `sensor_msgs/msg/Image` と `sensor_msgs/msg/CompressedImage`。遅延・H.264モードはraw `Image` のbagに対応します。今回のSLAMはraw `Image` を購読するため、接続にはraw画像bagを使ってください。
- 非画像topic（IMU・LiDAR・GT・CameraInfo等）の配信は対象外です。複合センサ評価では、同じ時間軸でこれらも供給する構成を別途用意してください。SLAMの現行校正はJSON設定にあります。
- MCAP、bagファイル／メッセージ自体のzstd圧縮、ROS 1の`.bag`は初期版の対象外です。
- 変換設定はbag・モードごとにブラウザのlocalStorageへ保存します。
- 配信プロセスは一度に1つです。APIは必ず単一workerで実行してください。

## ディレクトリ

```text
assets/                  # 元のbag・trajectory（読み取り専用）
result/runs/             # 試行ごとの実験条件と計測値（JSON）
backend/benchmark/       # FastAPI、SQLite bagカタログ、ROS配信制御・プレビュー
ros/benchmark_transport/ # 遅延・H.264送受信のC++ ROSノード
web-ui/                  # 独立したHTML / CSS / JavaScriptのWeb UI
docker/entrypoint.sh     # Jazzy環境の初期化
tests/                   # API・カタログ・プロセス制御、実ROSのsmoke test
Dockerfile
compose.yaml
```

画面右上の「ホスト」は配信サーバーのIPアドレスです。直接接続ではリクエストを受けたIPを、localhostやSSHポート転送でのループバック接続では通常のIPv4通信に使うIPを表示します。青緑の点はブラウザが配信サーバーと通信できていることを示し、通信が途切れると「未接続」に変わります。

HTTPは既定でホストの `127.0.0.1:8000` にbindします。右上に別のIPが表示されていても、既定ではそのIPからWeb UIに接続できません。ポートは `HTTP_PORT` で変更できます。配信操作や評価ファイルの読み出しに認証はありません。別端末から利用するために `.env` で `HTTP_HOST=0.0.0.0` を指定する場合は、信頼できる利用者だけが接続できるネットワークで運用してください。

## 検証

ROS不要のAPI・軌跡評価・カタログ・再生プロセス管理のテストにはPython 3.11以降を使います。

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements-dev.txt
.venv/bin/python -m pytest -q
docker compose config --quiet
```

実ROS配信・リマップ・JPEG・自然終了・途中停止の検証（Docker環境で実行）:

```bash
docker compose run --rm -e ROS_DOMAIN_ID=89 benchmark python3 -m pytest -q
docker compose run --rm -e ROS_DOMAIN_ID=89 benchmark python3 tests/ros_smoke.py
docker compose run --rm -e ROS_DOMAIN_ID=89 benchmark python3 tests/ros_transport_smoke.py
docker compose run --rm -e ROS_DOMAIN_ID=89 benchmark python3 tests/ros_timing_smoke.py
docker compose run --rm -e ROS_DOMAIN_ID=89 benchmark python3 tests/ros_bandwidth_smoke.py
```

`ros_timing_smoke.py` は姿勢が途切れる模擬推定器で3モードを確認します。`ros_bandwidth_smoke.py` は共通・独立の揺らぎ、4眼の共有帯域、外部受信、待ち時間・バッファ超過時の破棄を確認します。

`ros_smoke.py` は一時ディレクトリに小さい合成bagを生成し、実際のROS購読で画素・時刻・配信先を確認します。既存のbagも検証する場合は、`rosbag/example.db3` を `assets/` からの相対パスに置き換えてください。

```bash
docker compose run --rm -e ROS_DOMAIN_ID=89 benchmark python3 tests/ros_smoke.py \
  --bag /app/assets/rosbag/example.db3
```

ホストでUIだけを確認する場合:

```bash
PYTHONPATH=backend .venv/bin/python -m uvicorn benchmark.app:app --host 127.0.0.1 --port 8000
```

ROSがない場合もbag選択と設定は利用できます。配信開始は無効となり、その理由を表示します。

ブラウザのタブ・条件保持・入力検証・軌跡評価を確認します。配信はスタブ、評価は実際のFastAPIとevoを使います。

```bash
.venv/bin/pip install playwright
.venv/bin/playwright install chromium
.venv/bin/python tests/browser_experiments.py
.venv/bin/python -m pytest -q tests/browser_timing.py
```

動画・画像・検証記録は `.artifacts/browser-experiments/` に保存します。

ブラウザ側のTUM読み込みテストはNode.js 22.7以降で実行できます。アプリの利用にNode.jsは不要です。

```bash
node --test tests/trajectory.test.mjs
```

2026-12-11の検証では、Docker内のpytest 94件、通常配信の実ROS smoke、遅延・H.264の実ROS smoke、ブラウザ操作が成功しました。遅延200/1000 ms・揺らぎ、CRF/QP/bitrate、全I/I+P、常駐する外部decoderの再生し直し、破損packet後のstamp保持を確認しています。

隔離したdomainのHTTPサーバーへ `tests/http_transport_smoke.py --url http://127.0.0.1:18002` を実行し、検証用の4眼bagで各62枚の遅延送出・H.264送受信を確認しました。GOP20は各I4/P58、GOP1は各I62/P0でした。プレビューはbest effort / depth 1のため、一部の画像を取りこぼしています。SLAMの処理数・精度の検証結果ではありません。結果は `.artifacts/http-transport-smoke/` に保存しています。

APIは `/docs` で確認できます。主なエンドポイントは `GET /api/bags`、`GET /api/status`、`POST /api/play`、`POST /api/stop`、`GET /api/preview?topic=...`、`POST /api/receiver-config`、`POST /api/run-counters`、`GET /api/run-export`、`POST /api/evaluate` です。

ホストの評価ファイルを取得するには、[評価ファイルの表](#slam評価)にある `kind` を指定します。

- `GET /api/evaluation-files/{kind}` は対象の相対ディレクトリ名 `directory` とファイル一覧 `files` を返します。各ファイルには `name`、`size_bytes`、`modified_at`（ISO形式の更新日時）が含まれます。
- `GET /api/evaluation-files/{kind}/content?name=...` はファイルの内容をそのまま返します。`name` には一覧で取得したファイル名をURLエンコードして指定します。

`POST /api/evaluate` は推定軌跡を1件ずつJSONで受け取ります。`groundTruth` と `estimate` にTUM本文を指定します。返り値は `engine`、`summary` と `points` です。各点の `t` はナノ秒の整数を表す文字列、角度は各点がrad、集計が度です。

```json
{
  "groundTruth": "0 0 0 0 0 0 0 1\n0.1 1 0 0 0 0 0 1",
  "estimate": "0 0 0 0 0 0 0 1\n0.1 1.02 0 0 0 0 0 1",
  "settings": {"alignment": "none", "maxGapMs": 100, "rpeMode": "time", "rpeDeltaMs": 100}
}
```

`settings` を省略すると画面と同じ既定条件になります。`rpeMode` が `frames`、`meters`、`degrees` の場合は `rpeDelta` に間隔を指定します。

`POST /api/play` で遅延を設定する例です。`source` と `reference_source` には `GET /api/bags` で取得した画像トピック名を指定します。

```json
{
  "bag_id": "rosbag/example.db3",
  "mappings": [{"source": "/camera1/image", "target": "/triorb/camera1/image"}],
  "rate": 1,
  "mode": "delay",
  "delay": {"delay_ms": 100, "jitter_ms": 50, "jitter_mode": "common", "seed": 1},
  "timing": {"enabled": true, "topic": "/public_pose", "message_type": "pose",
             "reference_source": "/camera1/image", "period_ms": 50, "threshold_ms": 200, "tail_ms": 2000}
}
```

H.264では `mode` を `"h264"` にし、`delay` の代わりに `"h264": {"quality_mode": "bitrate", "bitrate_kbps": 200, "gop_size": 20, "preset": "veryfast", "decoder": "local", "bandwidth_kbps": 1000}` を指定します。`mode` 省略時は通常配信です。`timing.message_type` は `pose` または `odometry`、`reference_source` 省略時は選択中の先頭カメラを使います。

## 依存と配置

評価用の [evo 1.38.3](https://pypi.org/project/evo/1.38.3/) はbenchmark側の依存です（[GPLv3](https://github.com/MichaelGrupp/evo/blob/master/LICENSE)）。DockerではROSのOpenCV・cv_bridgeとの互換性を保つため、システムのNumPy 1.xを参照する仮想環境に導入します。SLAM側や地図変換アダプターへの導入は不要です。

FFmpeg・libx264とそのROSラッパーは本benchmarkのDockerイメージへ追加しています。codec部分をSLAMへ移植する場合は、移植先の依存ライブラリに関する規約を確認してください。FFmpeg/libx264のライセンスはラッパーのApache-2.0とは別です。[FFmpegのライセンス説明](https://ffmpeg.org/legal.html)

実装時のROSコマンド仕様の参照: [rosbag2 Jazzyのplay実装](https://github.com/ros2/rosbag2/blob/jazzy/ros2bag/ros2bag/verb/play.py)、[rosbag2 Jazzy README](https://github.com/ros2/rosbag2/blob/jazzy/README.md)。
