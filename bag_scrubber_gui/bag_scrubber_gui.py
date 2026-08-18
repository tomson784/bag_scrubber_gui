#!/usr/bin/env python3
"""
bag_scrubber_gui.py

`ros2 bag play` を子プロセスとして起動し、そのコントロールサービス
(pause / resume / seek / set_rate / burst) を Tkinter GUI のスライダーと
ボタンから操作するツール。bag の読み込み・デコード・多ファイル対応・
圧縮解凍は全て rosbag2_player（ros2 bag play の本体）に任せるため、
本ツール自身は bag のメッセージを一切読み込まない。カメラ / LiDAR を含む
数十GB規模の bag でも RAM を消費せず、読み込み速度の制約も受けない。

複数 bag（同一セッションの分割記録）:
  `ros2 bag play` の `-i`/`--input` を複数指定してネイティブにマージ再生させる。
  絶対時刻（エポック秒）でマージされるため、bag 間の時刻オフセット補正は行わない。

シーク時の挙動（重要な制約）:
  /rosbag2_player/seek は内部の読み込みカーソルを移動するだけで、その瞬間には
  何も配信しない（rosbag2_player 自体はシーク位置の「現在値スナップショット」を
  持たない）。そのため本ツールはシーク直後に /rosbag2_player/burst を呼び出し、
  一定件数のメッセージを実時間を待たずに一気に配信させることで
  「その時点までの各トピックの最新値」を疑似的に再現する。
  この方式は各トピックが継続的（周期的）に配信されている前提であり、
  起動直後や一度きりしか配信されないメッセージ（例: 一度しか流れない
  非静的な /tf 変換）はここでは復元されない場合がある。
  burst の件数は、bag メタデータから求めた「最も配信頻度が低いトピックの
  平均周期」を基準に自動算出する（--burst-seconds / --burst-count で上書き可）。
  burst はメッセージを実際に読み進める操作のため、シーク先ちょうどの時刻ではなく
  そこから burst 分だけ進んだ時刻が実際の再生位置になる点に注意
  （スライダー表示位置もそれに合わせて更新される）。

起動例:
  ros2 run bag_scrubber_gui bag_scrubber_gui ~/ros2_bags/20260625_144114

  # 複数bag（同一セッションの分割記録）をマージして再生
  ros2 run bag_scrubber_gui bag_scrubber_gui ~/ros2_bags/20260625_alpha ~/ros2_bags/20260625_beta

  # シーク直後の catch-up burst の対象時間幅を広げる（低頻度トピックが多い場合）
  ros2 run bag_scrubber_gui bag_scrubber_gui bag1 --burst-seconds 5.0

  # burst 件数を直接指定（--burst-seconds による自動算出より優先）
  ros2 run bag_scrubber_gui bag_scrubber_gui bag1 --burst-count 2000

  # 特定トピックを除外/限定（ros2 bag play にそのまま渡される）
  ros2 run bag_scrubber_gui bag_scrubber_gui bag1 --exclude-regex '/path/to/.*/camera/.*'
  ros2 run bag_scrubber_gui bag_scrubber_gui bag1 --topics /path/to/gnss/fix /joint_states

bag のメタデータ（開始時刻・長さ・トピック一覧）は metadata.yaml を直接パースして
取得する（zstd FILE 圧縮 bag でも metadata.yaml 自体は非圧縮なので事前解凍は不要。
実データの解凍は ros2 bag play が自動で行う）。

依存:
  ros-<distro>-ros2bag  ros-<distro>-rosbag2-interfaces  rclpy  python3-tk (sudo apt install python3-tk)
"""

import argparse
import os
import queue
import signal
import subprocess
import sys
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import ttk

import rclpy
import yaml

_NODE_NAME = 'rosbag2_player'
_SERVICE_WAIT_TIMEOUT_SEC = 20.0


# ── bag メタデータ（メッセージ読み込み不要） ──────────────────────────────────

class _BagMeta:
    """metadata.yaml から取得した最小限の情報。"""

    __slots__ = ('t_min_ns', 'duration_ns', 'message_count', 'topics')

    def __init__(self, t_min_ns, duration_ns, message_count, topics):
        self.t_min_ns = t_min_ns
        self.duration_ns = duration_ns
        self.message_count = message_count
        self.topics = topics  # [(name, count), ...]


def _read_bag_metadata(bag_path) -> _BagMeta:
    """bag ディレクトリの metadata.yaml を直接パースして取得する（メッセージは読まない）。

    zstd FILE 圧縮された bag でも metadata.yaml 自体は常に非圧縮 YAML であり、
    ストレージプラグイン（rosbag2_py の SequentialReader）を経由しないため、
    事前解凍なしで動作する。実際の再生・解凍は ros2 bag play（別プロセス）が担う。
    """
    metadata_path = os.path.join(bag_path, 'metadata.yaml')
    try:
        with open(metadata_path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
        info = data['rosbag2_bagfile_information']
        t_min_ns = info['starting_time']['nanoseconds_since_epoch']
        duration_ns = info['duration']['nanoseconds']
        message_count = info['message_count']
        topics = [
            (t['topic_metadata']['name'], t['message_count'])
            for t in info.get('topics_with_message_count', [])
        ]
        return _BagMeta(t_min_ns, duration_ns, message_count, topics)
    except Exception as e:
        sys.exit(
            f'エラー: bag のメタデータを読めませんでした: {bag_path} ({e})\n'
            '  - パスが正しいか確認してください\n'
            '  - metadata.yaml が存在する bag ディレクトリか確認してください'
        )


def _estimate_burst_count(metas, burst_seconds=None):
    """bag 群のメタデータから、シーク後の catch-up burst に使う件数を見積もる。

    burst_seconds が指定されない場合、最も配信頻度が低いトピックの平均周期の
    2倍（1〜30秒にクランプ）を catch-up 対象時間幅として、全 bag 合算の
    平均メッセージレートからその時間幅に相当する件数を概算する。
    """
    total_count = sum(m.message_count for m in metas)
    total_duration_s = sum(m.duration_ns for m in metas) / 1e9
    if total_count <= 0 or total_duration_s <= 0:
        return 500, (burst_seconds or 2.0)

    avg_combined_rate = total_count / total_duration_s

    if burst_seconds is None:
        slowest_period = 0.0
        for m in metas:
            dur_s = m.duration_ns / 1e9
            if dur_s <= 0:
                continue
            for _name, count in m.topics:
                if count <= 0:
                    continue
                slowest_period = max(slowest_period, dur_s / count)
        burst_seconds = min(max(slowest_period * 2.0, 1.0), 30.0)

    return max(20, int(avg_combined_rate * burst_seconds)), burst_seconds


# ── rosbag2_player 制御 ────────────────────────────────────────────────────────

class PlayerController:
    """`ros2 bag play` を子プロセスとして起動し、rosbag2_interfaces サービス
    経由でシーク / 一時停止 / 再開 / レート変更を行う。
    """

    def __init__(self, node, bag_paths, rate, exclude_regex, topics, burst_count, burst_seconds):
        self.node = node
        self.rate = rate
        self.playing = False
        self._play_thread = None
        self._stop_flag = threading.Event()
        self.gui_queue: "queue.Queue" = queue.Queue()

        metas = [_read_bag_metadata(b) for b in bag_paths]
        self.t_min = min(m.t_min_ns for m in metas)
        self.t_max = max(m.t_min_ns + m.duration_ns for m in metas)
        self.current_ns = self.t_min
        self.topic_names = sorted({name for m in metas for name, _count in m.topics})

        if burst_count is None:
            burst_count, burst_seconds = _estimate_burst_count(metas, burst_seconds)
        print(
            f'[bag_scrubber_gui] catch-up burst: {burst_count:,} msgs '
            f'(想定 ~{burst_seconds:.1f}s 分。--burst-count / --burst-seconds で変更可)'
        )
        self.burst_count = burst_count

        cmd = ['ros2', 'bag', 'play']
        for b in bag_paths:
            cmd += ['-i', b]
        cmd += ['-p', '--rate', str(rate)]
        if exclude_regex:
            cmd += ['--exclude-regex', exclude_regex]
        if topics:
            cmd += ['--topics', *topics]
        print('[bag_scrubber_gui] 起動コマンド:', ' '.join(cmd))
        self.process = subprocess.Popen(cmd)

        from rosbag2_interfaces.srv import Burst, Pause, Resume, Seek, SetRate
        self._Pause = Pause
        self._Resume = Resume
        self._Seek = Seek
        self._SetRate = SetRate
        self._Burst = Burst

        self.pause_cli  = node.create_client(Pause,   f'/{_NODE_NAME}/pause')
        self.resume_cli = node.create_client(Resume,  f'/{_NODE_NAME}/resume')
        self.seek_cli   = node.create_client(Seek,    f'/{_NODE_NAME}/seek')
        self.rate_cli   = node.create_client(SetRate, f'/{_NODE_NAME}/set_rate')
        self.burst_cli  = node.create_client(Burst,   f'/{_NODE_NAME}/burst')

        print('[bag_scrubber_gui] rosbag2_player の起動を待機中...')
        for cli, name in (
            (self.pause_cli, 'pause'), (self.resume_cli, 'resume'), (self.seek_cli, 'seek'),
            (self.rate_cli, 'set_rate'), (self.burst_cli, 'burst'),
        ):
            if not cli.wait_for_service(timeout_sec=_SERVICE_WAIT_TIMEOUT_SEC):
                sys.exit(
                    f'エラー: /{_NODE_NAME}/{name} サービスが起動しませんでした'
                    '（ros2 bag play が正常に起動していない可能性があります）'
                )
        print('[bag_scrubber_gui] 準備完了。')

    def _call(self, client, request, timeout_sec=15.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_sec)
        return future.result()

    # ---- シーク（一時停止中に、その時点までの最新値を catch-up burst で配信） ----

    def seek(self, target_ns):
        target_ns = max(self.t_min, min(target_ns, self.t_max))
        from builtin_interfaces.msg import Time as TimeMsg
        req = self._Seek.Request()
        req.time = TimeMsg(sec=int(target_ns // 1_000_000_000), nanosec=int(target_ns % 1_000_000_000))
        result = self._call(self.seek_cli, req)
        if result is None or not result.success:
            print(f'[bag_scrubber_gui] 警告: シーク失敗 (target_ns={target_ns})')
            return
        self._call(self.burst_cli, self._Burst.Request(num_messages=self.burst_count))
        # burst はメッセージを実際に読み進めるため、厳密な着地時刻は取得できない。
        # 表示上はシーク先の時刻のまま据え置く（catch-up 分だけ実際にはやや先行する）。
        self.current_ns = target_ns

    # ---- 連続再生 ----

    def play(self, rate):
        if self.playing:
            return
        self.set_rate(rate)
        self._call(self.resume_cli, self._Resume.Request())
        self.playing = True
        self._stop_flag.clear()
        self._play_thread = threading.Thread(target=self._play_loop, daemon=True)
        self._play_thread.start()

    def pause(self):
        if not self.playing:
            return
        self.playing = False
        self._stop_flag.set()
        self._call(self.pause_cli, self._Pause.Request())

    def set_rate(self, rate):
        self.rate = rate
        self._call(self.rate_cli, self._SetRate.Request(rate=rate))

    def _play_loop(self):
        """rosbag2_player 自身は現在の再生時刻を配信しないため、壁時計の経過から
        スライダー表示用の位置を推定する（実際のトピック配信は rosbag2_player が行う）。
        """
        start_wall = time.monotonic()
        start_bag = self.current_ns
        while not self._stop_flag.is_set():
            elapsed = time.monotonic() - start_wall
            target_ns = start_bag + int(elapsed * self.rate * 1e9)
            if target_ns >= self.t_max:
                self.current_ns = self.t_max
                self.gui_queue.put(self.t_max)
                self.gui_queue.put(None)
                self.playing = False
                return
            self.current_ns = target_ns
            self.gui_queue.put(target_ns)
            time.sleep(0.05)

    def shutdown(self):
        self._stop_flag.set()
        try:
            self.process.terminate()
            self.process.wait(timeout=5.0)
        except Exception:
            try:
                self.process.kill()
            except Exception:
                pass


# ── GUI ───────────────────────────────────────────────────────────────────────

class App:

    def __init__(self, controller: PlayerController):
        self.controller = controller
        self.t_min = controller.t_min
        self.t_max = controller.t_max
        self.duration_sec = max((self.t_max - self.t_min) / 1e9, 0.0)

        self.root = tk.Tk()
        self.root.title('bag_scrubber_gui (ros2 bag play)')
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)

        info = f'{len(controller.topic_names)} topics, duration {self.duration_sec:.1f} s'
        ttk.Label(self.root, text=info).pack(anchor='w', padx=8, pady=(8, 0))

        self.time_var = tk.StringVar()
        ttk.Label(self.root, textvariable=self.time_var, font=('monospace', 12)).pack(padx=8, pady=4)

        self.slider = ttk.Scale(
            self.root, from_=0.0, to=self.duration_sec, orient='horizontal',
            length=600, command=self._on_slider_move,
        )
        self.slider.pack(padx=8, pady=4, fill='x')
        self.slider.bind('<ButtonRelease-1>', self._on_slider_release)

        btn_frame = ttk.Frame(self.root)
        btn_frame.pack(pady=6)
        self.play_btn = ttk.Button(btn_frame, text='Play', command=self._toggle_play)
        self.play_btn.pack(side='left', padx=4)

        ttk.Label(btn_frame, text='rate:').pack(side='left', padx=(12, 2))
        self.rate_var = tk.StringVar(value=str(controller.rate))
        ttk.Combobox(
            btn_frame, textvariable=self.rate_var, width=5,
            values=['0.25', '0.5', '1.0', '2.0', '4.0'],
        ).pack(side='left')

        self._programmatic_update = False  # 再生スレッドによる slider.set() を判別するフラグ
        self._update_time_label(0.0)
        self.root.after(50, self._poll_queue)

    def _on_slider_move(self, value):
        # 再生中のスライダー自動更新 (_poll_queue の slider.set()) はここにも command として
        # 届くため、ユーザーのドラッグと区別しないと再生直後に自己停止してしまう。
        if self._programmatic_update:
            self._update_time_label(float(value))
            return
        if self.controller.playing:
            self.controller.pause()
            self.play_btn.config(text='Play')
        self._update_time_label(float(value))

    def _on_slider_release(self, _event):
        offset_sec = float(self.slider.get())
        target_ns = self.t_min + int(offset_sec * 1e9)
        self.controller.seek(target_ns)
        self._update_time_label(offset_sec)

    def _update_time_label(self, offset_sec=None):
        if offset_sec is None:
            offset_sec = (self.controller.current_ns - self.t_min) / 1e9
        wall = datetime.fromtimestamp(self.t_min / 1e9 + offset_sec)
        self.time_var.set(f'{wall.strftime("%H:%M:%S.%f")[:-3]}  (+{offset_sec:6.2f}s)')

    def _toggle_play(self):
        if self.controller.playing:
            self.controller.pause()
            self.play_btn.config(text='Play')
        else:
            try:
                rate = float(self.rate_var.get())
            except ValueError:
                rate = 1.0
            self.controller.play(rate)
            self.play_btn.config(text='Pause')

    def _poll_queue(self):
        try:
            while True:
                item = self.controller.gui_queue.get_nowait()
                if item is None:
                    self.play_btn.config(text='Play')
                else:
                    offset_sec = (item - self.t_min) / 1e9
                    self._programmatic_update = True
                    try:
                        self.slider.set(offset_sec)
                    finally:
                        self._programmatic_update = False
                    self._update_time_label(offset_sec)
        except queue.Empty:
            pass
        self.root.after(50, self._poll_queue)

    def _on_close(self):
        self.controller.pause()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


# ── エントリポイント ────────────────────────────────────────────────────────────

# SIGTERM は Python のデフォルトでは例外を送出せず try/finally を経由せずに
# プロセスが終了するため、子プロセス (ros2 bag play) が孤児として残ってしまう
# （SIGINT は KeyboardInterrupt に変換されるため通常は finally を通るが、
# ros2 launch のシャットダウンや `kill` コマンドは SIGTERM を送るため対策が要る）。
# シグナルハンドラで直接後始末してから終了する。
_controller_holder = {'controller': None}


def _handle_termination_signal(signum, frame):
    controller = _controller_holder.get('controller')
    if controller is not None:
        controller.shutdown()
    sys.exit(0)


def main():
    parser = argparse.ArgumentParser(
        description='ros2 bag play を子プロセスとして起動し、GUI スライダーで'
                    'pause/resume/seek/set_rate を操作するツール',
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument('bags', nargs='+', help='再生する bag ディレクトリ（複数指定で ros2 bag play -i として合成）')
    parser.add_argument('--rate', type=float, default=1.0, help='初期再生速度倍率 (default: 1.0)')
    parser.add_argument(
        '--burst-count', type=int, default=None,
        help='シーク直後に catch-up 配信するメッセージ件数を直接指定する（--burst-seconds より優先）',
    )
    parser.add_argument(
        '--burst-seconds', type=float, default=None,
        help='シーク直後の catch-up 配信の対象時間幅 [秒]。既定は bag メタデータから自動算出。',
    )
    parser.add_argument('--exclude-regex', default=None, help='除外するトピック名の正規表現（ros2 bag play にそのまま渡す）')
    parser.add_argument('--topics', nargs='+', default=None, help='配信するトピックを明示指定（ros2 bag play にそのまま渡す）')
    # launch_ros.actions.Node 経由で起動すると --ros-args が自動付与されるため、
    # rclpy 側の引数を取り除いてから argparse に渡す（ROS 2 Python ノードの標準パターン）。
    args = parser.parse_args(args=rclpy.utilities.remove_ros_args(args=sys.argv)[1:])

    try:
        import rosbag2_interfaces.srv  # noqa: F401
    except ImportError as e:
        sys.exit(f'依存パッケージの import に失敗しました: {e}\nROS 2 環境を source してください。')

    signal.signal(signal.SIGTERM, _handle_termination_signal)
    signal.signal(signal.SIGINT, _handle_termination_signal)

    rclpy.init()
    node = rclpy.create_node('bag_scrubber_gui_client')
    controller = PlayerController(
        node, args.bags, args.rate, args.exclude_regex, args.topics,
        args.burst_count, args.burst_seconds,
    )
    _controller_holder['controller'] = controller

    app = App(controller)
    try:
        app.run()
    finally:
        controller.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
