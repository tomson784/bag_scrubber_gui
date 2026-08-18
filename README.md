# bag_scrubber_gui

`ros2 bag play` を子プロセスとして起動し、そのコントロールサービス
(`pause` / `resume` / `seek` / `set_rate` / `burst`) を Tkinter GUI の
スライダーとボタンから操作するツールです。

bag の読み込み・デコード・多ファイル対応・圧縮解凍はすべて
`rosbag2_player`（`ros2 bag play` の本体）に任せるため、本ツール自身は
bag のメッセージを一切読み込みません。カメラ / LiDAR を含む数十GB規模の
bag でも RAM を消費せず、読み込み速度の制約も受けません。

## 特長

- スライダーで bag 内の任意時刻へシーク
- 再生 / 一時停止 / 再開
- 再生速度（rate）のリアルタイム変更
- 複数 bag（同一セッションの分割記録）のネイティブマージ再生
- トピックの除外 / 明示指定（`ros2 bag play` にそのまま渡される）

## シーク時の挙動（重要な制約）

`/rosbag2_player/seek` は内部の読み込みカーソルを移動するだけで、その
瞬間には何も配信しません（`rosbag2_player` 自体はシーク位置の
「現在値スナップショット」を持ちません）。そのため本ツールはシーク直後に
`/rosbag2_player/burst` を呼び出し、一定件数のメッセージを実時間を待たずに
一気に配信させることで「その時点までの各トピックの最新値」を疑似的に
再現します。

この方式は各トピックが継続的（周期的）に配信されている前提であり、起動
直後や一度きりしか配信されないメッセージ（例: 一度しか流れない非静的な
`/tf` 変換）はここでは復元されない場合があります。

burst の件数は、bag メタデータから求めた「最も配信頻度が低いトピックの
平均周期」を基準に自動算出します（`--burst-seconds` / `--burst-count` で
上書き可能）。burst はメッセージを実際に読み進める操作のため、シーク先
ちょうどの時刻ではなく、そこから burst 分だけ進んだ時刻が実際の再生位置
になる点に注意してください（スライダー表示位置もそれに合わせて更新され
ます）。

## 依存

- ROS 2（`rclpy`）
- `ros2bag`（`ros2 bag play` 本体）
- `rosbag2_interfaces`
- `python3-tk`

```bash
sudo apt install python3-tk
```

## ビルド

```bash
colcon build --packages-select bag_scrubber_gui
source install/setup.bash
```

## 使い方

### `ros2 run`

```bash
ros2 run bag_scrubber_gui bag_scrubber_gui ~/ros2_bags/20260625
```

複数 bag（同一セッションの分割記録）をマージして再生:

```bash
ros2 run bag_scrubber_gui bag_scrubber_gui \
    ~/ros2_bags/20260625_alpha ~/ros2_bags/20260625_alpha
```

シーク直後の catch-up burst の対象時間幅を広げる（低頻度トピックが
多い場合）:

```bash
ros2 run bag_scrubber_gui bag_scrubber_gui bag1 --burst-seconds 5.0
```

burst 件数を直接指定（`--burst-seconds` による自動算出より優先）:

```bash
ros2 run bag_scrubber_gui bag_scrubber_gui bag1 --burst-count 2000
```

特定トピックを除外 / 限定（`ros2 bag play` にそのまま渡される）:

```bash
ros2 run bag_scrubber_gui bag_scrubber_gui bag1 \
    --exclude-regex '/path/to/.*/camera/.*'
ros2 run bag_scrubber_gui bag_scrubber_gui bag1 \
    --topics /path/to/gnss/fix /joint_states
```

### `ros2 launch`

`bag_dir` / `rate` / `exclude_regex` を指定できるサンプル launch ファイル
（[launch/bag_scrubber_gui.launch.py](launch/bag_scrubber_gui.launch.py)）
も同梱しています。複数 bag のマージや `--topics` / `--burst-*` が必要な
場合は、この launch ファイルの `Node(arguments=[...])` に直接追記して
ください。

```bash
ros2 launch bag_scrubber_gui bag_scrubber_gui.launch.py bag_dir:=/path/to/bag
ros2 launch bag_scrubber_gui bag_scrubber_gui.launch.py \
    bag_dir:=/path/to/bag rate:=2.0
ros2 launch bag_scrubber_gui bag_scrubber_gui.launch.py \
    bag_dir:=/path/to/bag exclude_regex:='/path/to/.*/camera/.*'
```

## コマンドラインオプション

| オプション | 説明 | デフォルト |
| --- | --- | --- |
| `bags` (位置引数, 複数可) | 再生する bag ディレクトリ。複数指定で `ros2 bag play -i` として合成 | 必須 |
| `--rate` | 初期再生速度倍率 | `1.0` |
| `--burst-count` | シーク直後に catch-up 配信するメッセージ件数を直接指定（`--burst-seconds` より優先） | 自動算出 |
| `--burst-seconds` | シーク直後の catch-up 配信の対象時間幅 [秒] | bag メタデータから自動算出 |
| `--exclude-regex` | 除外するトピック名の正規表現（`ros2 bag play` にそのまま渡す） | なし |
| `--topics` | 配信するトピックを明示指定（`ros2 bag play` にそのまま渡す、複数可） | 全トピック |

## bag メタデータの取得方法

bag のメタデータ（開始時刻・長さ・トピック一覧）は `metadata.yaml` を
直接パースして取得します（zstd FILE 圧縮 bag でも `metadata.yaml` 自体
は非圧縮なので事前解凍は不要です。実データの解凍は `ros2 bag play` が
自動で行います）。

## ライセンス

MIT License（詳細は [LICENSE](LICENSE) を参照）
