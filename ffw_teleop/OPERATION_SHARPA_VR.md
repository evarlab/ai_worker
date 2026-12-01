# Sharpa + ContactGlove + Quest 操作手順

作業PC: `/home/koki/ai_worker`。
保存ブランチ: `devel/vr_contactgrove_sharpa_20261116`。
詳細な導入・依存関係は[VR_SHARPA.md](VR_SHARPA.md)。

2026-12-01の腕・指実演（約46.6秒、4654関節フレーム）は
`data/teleop/20261120-091543-1795166143401308016/`に保存している。
フォルダ名・bag内の日時は実機の時計で、収集時のPCの日時とは異なる。
頭部・左右手首のRGB-Dを含むMCAP生データは公開forkのGit LFS制限のため
[同じリポジトリのRelease](https://github.com/evarlab/ai_worker/releases/tag/recording-20261201-091543)に保存する。
`fetch_recording.sh`で取得して`SHA256SUMS`を照合できる。
`derived/recorded_joints.npz`は腕・指のシミュレーター再生に使える抽出データ。
`derived/recording_start_pose.json`はこの記録のlift高さでの基準姿勢で、
通常の保存済みプロファイルを上書きしない。

画像付き記録では、テレオペ本体とは別に
`ros2 launch ffw_teleop recording_cameras.launch.py`を起動する。
頭部ZEDの実数深度と、USB接続位置で割り当てた左右手首のRGB-Dを有効化する。
中央ペダルの記録開始時に必要トピックを確認し、不足があれば記録を開始しない。

## 分割ターミナルで操作する

```bash
cd /home/koki/ai_worker
./teleop_terminal.sh
```

Terminatorが10分割（3列、右列のみ4段）で開き、各ペインにコマンドが入力済みになる。
10番はliftの上下操作。本体（2番）の起動後、Enterで`./lift_keyboard.sh`を起動する。↑で上昇、↓で下降（1入力1cm）、Spaceで保持、qまたはCtrl+Cで保持して終了する。操作するときは10番のペインにフォーカスを合わせる。
9番はフットペダル。Enterで`./foot_pedal.sh`を起動し、左で7番の開始／停止、中央でrosbagの開始／保存終了、右で初期姿勢への低速移動を行う。Ctrl+Cで終了する。
3番はVRサーバー起動後、USB認証済みQuestへteleop URLを自動で開く。初回の証明書警告の承認とEnter VRはQuest内で行う。USB未接続・未承認の場合は最大90秒待って理由を表示する。VR入力の配信は自動で有効になるが、実機追従の開始は引き続き7番。
ページを開く際は8012番の遠隔操作タブを1枚に整理し、再読み込みで以前のXRセッションを終了する。
人間実演収集ページなど他のタブは閉じない。新しいページでEnter VRを押し、左右のコントローラーを起こす。
左右そろった現在の接続からの入力だけを受け付け、片側欠落・セッション切替・通信断では追従を停止する。
USB接続では`quest_input_guard`がQuest Browserの実際のXRSessionを読み取り、左右が実コントローラーで、
grip poseを新しいXRフレームで取得できることも確認する。コントローラーがQuestカメラの視野内にあるかは判定しない。
Proなどの自己追跡コントローラーも、その姿勢が有効なら使用する。頭部の向きは開始時の座標基準登録で確認する。
ハンドトラッキング（`oculus-hand`など）、
位置推定のみ（emulated）、XR非表示、監視途絶では開始できない。古いコントローラー姿勢の再送を有効入力と扱わない。
この確認はUSBデバッグ接続と、3番から自動起動する監視処理が必要。XRフレーム自体が中断した場合も停止する。
USB再接続後は監視用転送とQuestの8012番転送を復旧する。接続回復だけで追従は再開しない。
「Quest入力」の待機理由は3番のログに出る。ハンドトラッキングへ自動切替されたら左右コントローラーを起こし、
必要に応じてQuest側の自動切替をオフにしてから左ペダルで再開する。
7番はこの状態を確認してから標準姿勢へ移動する。再接続だけでは追従を再開しない。
2番は本体コントローラ起動後、頭だけを約5秒かけて正面・下向き30度（pitch +30°、yaw 0°）へ移動する。`init_position:=false`を維持し、全身の初期位置移動は行わない。`startup_head_down:=true`で有効化している。実機側の`ffw_bringup`にこの変更の反映が必要。
2番はログ中の`[ERROR]`だけを赤く強調し、本文の色は変えない。保存ログには強調用の色コードを追加しない。
開くだけでは何も起動しない。クリックしてEnterで実行する。
普段は1（DivingStation）→2（本体）→3（VR配信）→4（グローブ入力）→5（腕IK）の順に起動し、
QuestでEnter VRして姿勢を合わせてから7で開始する。止めるときは8でEnter。
SSHのパスワードは最初の接続時に入力する。以降は同じ接続を共有する。

6は任意の校正・URDF確認用。校正が成功すると次の入力は`./preview_vr.sh`になる。
入力済みコマンドはそのまま編集でき、Ctrl+Uで消せる。
前に校正済みなら6を使わず開始してよい。プレビューを使った場合は閉じてから実機を開始する。
各処理をCtrl+Cで終了すると、そのペインでEnterを押して再実行できる。
この画面は一つだけ開き、本体・VR配信・腕IKを二重起動しない。
Quest内のブラウザ操作は手動。ログが必要な処理は各ペインで見られる。

## 普段使うコマンド

PCのリポジトリ直下で実行する。

| 操作 | コマンド |
| --- | --- |
| 分割ターミナルを開く | `./teleop_terminal.sh` |
| 校正 | `./calibrate_vr.sh` |
| 同じVRセッションの記録から続行 | `./calibrate_vr.sh --resume-log <poses-....jsonl>` |
| URDFだけ動かす | `./preview_vr.sh` |
| 実機の腕・指を開始／再開 | `./resume_teleop.sh` |
| 実機の腕・指の追従を停止 | `./stop_teleop.sh` |
| 追従停止後にハンドを脱力 | `./stop_teleop.sh --disable-hands` |

`resume_teleop.sh`は下記の本体・VRサーバー・Cyclo・グローブ入力が起動済みの場合に使う。
ハードウェアやQuestは再起動しない。VR入力が古いと理由を表示して開始しない。
プレビューは閉じてから実機を再開する。
7番と左ペダルの開始は、実行のたびに追従を止め、両腕を `config/teleop_start_pose.json` の待機姿勢へ移動する。
700mm机用に、手を前方約35cm・左右±28cm・高さ約105cmへそろえ、手のひらを下向きにする。操作者も対応する姿勢で保持する。
liftは約−0.201mに手動調整する。基準高さから1cmを超えてずれる場合は移動・追従を開始しない。
移動は最低3秒・最大0.16rad/sで、関節差に応じて長くする。既に待機姿勢なら移動は省略する。
通常の基準姿勢への移動では`--head-down-deg 30`を指定し、頭も正面・下向き30度へそろえる。
腕・頭の実測到着を確認してから追従を開始する。頭の通常トピックと実機の旧入力トピックを自動検出する。
実測値で到着を確認してから、その時のVRの位置・向きを初期姿勢に対応付け、腕と指の追従を開始する。
Cycloには参照姿勢確認後に3秒の起動待機がある。開始完了表示まではコントローラーを開始姿勢で保持する。
左右のIK出力を実際に受信できるまで指は開始せず、腕が停止した場合も指・振動を停止する。
腕・指の通常テレオペだけで`require_arm_following`を有効にし、指だけの校正・プレビューでは従来どおり無効で使える。
移動中も8番で中止できる。中止・入力断・未到着の場合は追従開始へ進まない。
初期姿勢への指令は実機での受信時に開始するため、PCと実機の壁時計の違いで未来へ予約されない。
通常の追従は目標の移動速度0.40m/s・回転速度1.8rad/sまで、腕への指令時間40msとする。
Questの入力・配信目標は90Hz、目標更新100Hz、IK50Hz。入力の位相を保つ間引き処理と、
全衝突組の距離確認を維持したQP軽量化を使う。IK軽量化は`patches/README.md`参照。
隔離した合成フィードバック試験ではIK出力が約10Hzから50Hzへ改善した。Quest実受信Hzと実機の追従遅延は別途確認する。
旧設定の0.15m/s・0.8rad/s・100msから応答を上げ、VR入力・IK出力の待ち行列も最新1件にする。
これは平滑化の速度制限を減らす調整で、標準姿勢への移動とは別の設定。待機姿勢への最大速度は0.16rad/sで、入力断・追跡跳び・IK停止の監視条件は変えない。
今回だけ異なるlift高さで標準姿勢を使う場合は、検証済みJSONを`AI_WORKER_START_POSE_FILE`で指定できる。
保存済みの標準プロファイルは変更せず、指定した高さからずれれば従来どおり開始しない。
実機開始時の補助処理はPCのソースをSSH経由で実行し、サービス検出は最大8秒待つ。
人間収集用ペダルが起動中は実機用が排他ロックで起動できない。収集用ペダルをCtrl+Cで終了してから9番を起動する。
古い開始姿勢を使い回さず、そこから先の移動・回転を反映する。
開始時にはQuestの水平な向きも取得し、両手共通の前・左右の座標軸を取り直す。
Questは毎回、体に対して同じ向きで首に掛ける。首の上下の傾きは除いて水平な向きだけ使う。
電源再投入やVR空間の向きの変更だけなら6方向の再校正は不要で、7番で再登録する。
頭部追跡データがない場合は理由を表示して開始しない。
向きはVuerの`CAMERA_MOVE`から取得し、全身トラッキングに依存しない。
カメラ情報がない場合だけBODY_MOVEの頭部姿勢を使う。
現在は`position_y_sign: 1.0`。直前の`-1.0`設定から、左右移動と前後軸・上下軸まわりの回転を反転した。
前後・上下移動、左右軸まわりの回転は直前の設定と同じ。

## 一から起動する

1. PCでDivingStationを起動し、左右グローブを接続する。取り付けや指の校正はこのアプリで行う。
2. AI Workerへ接続する。パスワードは保存していない。

   ```bash
   ssh -M -S /tmp/contactglove-aiworker-ssh -o ControlPersist=600 robotis@ffw-snpr48a1130.local
   ```

3. 実機のターミナルで本体を起動する。

   ```bash
   docker exec -it ai_worker bash
   source /opt/ros/jazzy/setup.bash
   source /root/ros2_ws/install/setup.bash
   source /workspace/contactgrove_sharpa/install/setup.bash
   ros2 launch ffw_bringup ffw_sg2_sharpa_follower_ai.launch.py \
     hands:=both init_position:=false hand_speed_coeff:=0.5 \
     launch_cameras:=false launch_lidar:=false left_hand_tactile:=true right_hand_tactile:=true
   ```

4. 別の実機ターミナルでQuestのVRサーバーを起動する。

   ```bash
   docker exec -it robotis-applications bash
   source /opt/ros/jazzy/setup.bash
   source /root/ros2_ws/install/setup.bash
   source /workspace/sharpa_vr/install/setup.bash
   ros2 launch ffw_teleop vr_sharpa_publisher.launch.py
   ```

5. QuestをAI WorkerのWi-Fiへ接続し、ブラウザで次を開いてEnter VRする。

   ```text
   https://192.168.6.2:8012?ws=wss://192.168.6.2:8012
   ```

   サーバーを再起動した場合はページを再読み込みする。
   首掛けでは、装着検知やコントローラ追跡が途切れる問題が未解決。
   ボタン情報が届いていても手首姿勢が更新されないことがある。

6. PCの別ターミナルでグローブ入力を起動する。

   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 launch contact_glove contact_glove.launch.xml
   ```

## Sharpaの接触をグローブの振動で返す

通常の2番で左右の触覚を有効化し、7番で指の追従を始めると振動も有効になる。
8番・ペダルで追従を停止すると振動も止まる。プレビューでは振動させない。
PCの`run_contactglove_sharpa.sh`は`haptics_enabled:=true`を指定する。
**実機側にも触覚対応版の`ffw_sharpa_hardware`、`ffw_description`、`ffw_bringup`が必要。**
未反映の実機では触覚が届かず、振動は出力しない。PCだけの更新では完了しない。

ContactGlove3 ProのSDK v2はグローブ全体の振動のみ対応し、指別の振動・抵抗力の指令はない。
左右それぞれ`/sharpa/{left,right}_hand/tactile`の5指の力ベクトルの大きさから最大値を取り、
同じ側の`/contact_glove/{left,right}/haptics_body`へ公式ROSブリッジ経由で送る。
グローブIDは既存の校正プロファイルのものを使い、接続済み・振動対応であることも確認する。
別のSDK接続は作らない。既存の指関節の変換や校正値も変更しない。

初期設定は0.6N以下で振動なし、5Nで上限50%、間を線形補間。周波数200Hz、20Hz更新、
1回60msの短い振動とする。150msを超えた触覚、未取得の指、NaNなどの不正値は使わない。
ロボットとPCの壁時計が異なるため、センサー内の経過時間とPCでの受信後経過時間で判定する。
通信・追従停止やセンサー診断異常でゼロを送り、通信が切れて届かなくても最後の振動は60msで終わる。

調整は`~/.config/ai_worker/contactglove_sharpa.yaml`の`contactglove_sharpa.ros__parameters`へ
`haptics_deadband`、`haptics_full_force`（N）、`haptics_max_amplitude`（0〜1）、
`haptics_frequency`（100〜500Hz）を追加し、7番で再開する。
無接触時の振動があれば、まず`haptics_deadband`を確認する。
`ros2 service call /contactglove_sharpa/status std_srvs/srv/Trigger '{}'`の`haptics`に
左右の出力値と待機理由が出る。触覚が届かなくても腕・指の追従は妨げない。

## 校正してモデルで確認する

```bash
cd /home/koki/ai_worker
./calibrate_vr.sh
./preview_vr.sh
```

左右それぞれ、前・左・上へ動かし、ロール・ピッチ・ヨーで回す。
距離を揃える必要はない。倍率は1倍。Enter後5秒で記録する。
小さな手ぶれや移動中の手首回転では不成立にしない。
手首位置の補正が推定できない場合は0で保存し、方向の校正を続行する。
入力がない、移動が小さすぎる、3方向を区別できない場合は取り直す。

校正値は`~/.config/ai_worker/vr_motion_calibration.yaml`へ保存され、実機コンテナにもコピーされる。
ログは`~/.local/state/ai_worker/calibration/`。取り付け・VR原点が変わったら再校正する。

モデルの開始姿勢は両腕を下げ、手のひらを太もも側に向けた姿勢。
操作者もその姿勢で保持して開始する。手のひら正面なら
`VR_PREVIEW_PALMS=front ./preview_vr.sh`を使う。
プレビューはROS domain 98で、実機へは出力しない。終了はRVizを閉じるかターミナルでCtrl+C。

## 実機で開始・再開する

プレビューを終了し、操作者は両腕を下げて初期姿勢で保持する。
本体ターミナルとは別の`ai_worker`コンテナのターミナルで、腕の計算系を一度起動する。

```bash
source /opt/ros/jazzy/setup.bash
source /root/ros2_ws/install/setup.bash
source /workspace/contactgrove_sharpa/install/setup.bash
ros2 launch ffw_teleop sharpa_vr.launch.py dry_run:=false
```

PCで開始する。

```bash
cd /home/koki/ai_worker
./resume_teleop.sh
```

グリップを握る必要はない。7番では実機も初期姿勢へ移動してからVRの基準を取る。
指は保存済みのグローブ校正を使う。
物理非常停止と、古い／不正な入力・通信断での停止は残している。
実機側の入力断からの自動再開はしない。モデル確認だけは入力が安定すると自動再開する。

## 停止・全終了

```bash
./stop_teleop.sh
```

腕・指の追従を止め、取れる場合は実測姿勢を保持する。モータ電源は変更しない。
再開は`./resume_teleop.sh`。

全終了するときは、追従停止後に起動した各ターミナルのVRサーバー・腕計算系・
`contact_glove`をCtrl+Cで終了し、最後に本体bringupをCtrl+Cで終了する。
本体の終了ではハンド・腕のドライバも終了する。DivingStationも閉じる。

## 再開できないとき

| 表示・状態 | 対応 |
| --- | --- |
| `vr wrist pose ... old` / `missing` | QuestのEnter VR・コントローラ追跡を確認。古い姿勢では開始しない |
| `robot wrist pose ... missing` | 本体のjoint state配信とCycloを確認 |
| コントローラactiveなのに動かない | active表示だけでは駆動確認にならない。本体を停止し`init_position:=false`で起動し直す |
| 腕が未構成、通信エラー | モータ電源・非常停止・通信を確認してから本体を起動し直す |
| SSHで待ち続けていた | 再開8秒・停止6秒でタイムアウトするよう修正済み。有線LAN/Wi-Fi接続を確認 |

再開ではdomain 98のプレビューをdomain 0の実機ブリッジと区別して検出する。
停止で実機ブリッジを終了しても、7番が切り離したプロセスとして再起動する。
関節コントローラ自体がinactiveなら、7番はその理由を表示する。通信・電源を確認して2番を再起動する。

最新の確認では左右腕・指の実動作を確認したが、その後のVR手首姿勢の更新断は未解決。
現在の校正例では右方向のばらつきが最大約16度あり、右の手首位置補正は0。
実機の前にURDFで方向を確認する。

## 常時ログ

分割画面で実行した各コマンドの端末出力は、毎回別ファイルとして
`~/.local/state/ai_worker/terminal/`へ保存する。
単独実行した開始・停止・プレビューも保存する。校正ログは従来どおり
`~/.local/state/ai_worker/calibration/`に残る。過去のログは上書きしない。

VRブリッジは入力Pose・Questの向き・目標Pose・実測関節角・腕指令・
開始時の基準と座標軸・停止理由を`~/.local/state/ai_worker/teleop/`へ記録する。
Vuerも元のコントローラ行列と頭部姿勢を同じディレクトリへ記録する。
この2つは各実機コンテナ内のパス。ファイルは時刻・PID付きの`*.jsonl.gz`で、
連続データは20Hz、開始・停止などのイベントは都度記録する。


### 指だけ動かない場合

`/diagnostics` の `sharpa_wave: left hand/right hand` が `holding:` の場合、
グローブ入力が届いていてもハンドドライバは指令を送らない。
現在の機器エラーが解消していることを確認し、`ffw_sharpa_hardware/scripts/restart_hand.sh`
でそのハンドだけを実測姿勢から再有効化する。エラーが残っている状態では復帰させない。

管理サービスの `run_contactglove_sharpa.sh` は自動追従を無効にして起動し、
関節制限を有効化、目標関節角度の変化速度を0.75rad/sに制限する。
これは実測モーター速度の保証値ではなく、指令の速度制限。
ハンド本体の速度係数0.5、電流・負荷保護は変更しない。MCP横振りの上限は
実機URDFに合わせて±0.3491rad。機器診断の異常・保護停止・診断更新断でも追従を止める。
`/contactglove_sharpa/status` (Trigger) で、開始可能か・追従中か・待機理由を確認できる。
7番は入力・実測値・診断がそろうまで最大8秒開始を再試行する。
開始に失敗した場合は腕と指を停止し、指だけが後から自動で開始する状態を残さない。


### 7番・左ペダル再開時のハンド復旧

7番・左ペダルの待機姿勢への移動は最大関節速度0.16 rad/s、最低3秒。
始点・終点の速度と加速度をゼロにした軌道と、到着後の実測確認は維持する。
復旧後の診断更新はローカルの単調増加する受信時刻で確認し、
ハードウェアの経過時間とROSの日時を直接比較しない。

ペダルのUSB切断時は追従・記録を停止し、同じ画面で再接続を待つ。
開始・停止の判定は腕・指ブリッジの`active`／`enabled`を問い合わせる。
systemdサービスが起動しているだけでは追従中と判定しない。
状態確認に失敗した場合は開始せず停止処理を行う。
再接続だけでは追従を開始しない。押されたままのキーを無視し、
一度離してから通常どおり左ペダルで開始する。

再開時は、腕の追従を停止したまま左右ハンドの診断と実測値を確認する。
現在の機器ステータスが正常（0x0000または0x0030）、実測値が新しく、
過去のトルク／関節上限または実測更新断による `holding:` だけが残る場合に限り、
対象ハンドを一度だけ復旧する。手動でのモータ無効化、現在の機器異常、
古い診断・実測値は自動復旧せず、開始を中止する。

復旧は「ハンドコントローラ停止→ハンドinactive→実測姿勢でactive→
コントローラactive」の順。左右を変更する前に両側の状態を判定し、
復旧後の新しい診断で正常を確認してから初期姿勢への移動・VR基準登録へ進む。
復旧の失敗・再発時に再試行するループはない。8番またはペダルの停止操作で、
途中の復旧処理も中止する。通常の追従中には自動で再起動しない。

`hand_recovery.py` の単独実行は診断確認だけを行う。
実際の復旧には明示的な `--recover` が必要で、7番から呼ぶ場合だけ指定する。

## 掴む姿勢だけを合わせてハンドを確認する

指の角度変換・可動域クランプ・速度制限は、ビルド済みならC++拡張を使う。
腕IKとSharpa実機ドライバーもC++。校正UI、起動・停止監視、ROSの指ブリッジ本体はPython。
起動ログの`Finger calculation backend: C++`、または指の`~/status`の
`calculation_backend`で確認できる。拡張がない環境はPythonへフォールバックする。
通常のパッケージビルドで拡張も作成する。ソースから直接起動するPCでは、
`cd ffw_teleop && /usr/bin/python3 setup.py build_ext --inplace`でビルドできる。
`FFW_CONTACTGLOVE_PYTHON_ONLY=1`で比較用のPython実装を選べる。
`scripts/benchmark_contactglove_core.py`は計算だけを比較し、実機へ指令を送らない。

`./calibrate_hand_pinch.sh --side both` で画面を起動し、端末のURLを開きます。左右のロボット側の掴む姿勢が登録済みなら、グローブのピンチ取得画面から始まります。設定ファイルは既定で `~/.config/ai_worker/contactglove_sharpa.yaml`。

1. DivingStationで左右グローブを接続・校正します。公式ROS入力と `contactglove-sharpa.service` も起動しておきます。
2. 「校正準備・追従を停止」で校正ロックを取得します。指の自動追従を止め、腕ブリッジがある場合は腕も停止します。初期姿勢移動は行いません。
3. 「3秒後に両手のピンチを取得」を押し、3秒以内に両手の親指・人差し指を軽く触れ合わせて、そのまま2秒静止します。開いた姿勢の取得は不要です。
4. 取得後、そのままグローブに連動して3Dハンドが動きます。「ハンドのプレビューを停止」で保持できます。これはモデル表示だけで、実機指令を送りません。
5. 対応がよければ「位置合わせを設定ファイルに保存」。元のファイルは `*.before-pinch-*` に残ります。保存だけで実機追従を開始したり、実行中ノードの設定を変更したりしません。

変換は次の1点合わせです。

```text
robot = (radians(glove) - radians(glove_pinch)) * previous_gain + robot_pinch
```

**すべての倍率をそのまま保ち、親指・人差し指のオフセットだけを変更します。** 中指・薬指・小指の倍率・オフセットは変更しません。横振りも `include_abduction` 有効時の親指・人差し指だけが対象です。「開く」と「掴む」の角度差から倍率を求める処理は、このGUIでは使いません。

親指CMC横振りはグローブ入力に直接対応しないため、登録した掴み姿勢の固定基準として追加します。小指CMCが以前は操作対象外だった場合は、そのまま操作対象外にします。校正した2本について必要な設定範囲だけを掴み姿勢を含む範囲まで拡張し、公式URDFの機械的な可動域は超えません。自動追従OFF、クランプON、指令変化速度は最大0.5 rad/sとして保存します。

### 姿勢・取得データの保存

ロボット姿勢は `~/.config/ai_worker/pinch-robot-poses.json` に保存します。画面での調整、実測、左右対称推定などの由来も記録します。右手を左手から推定した場合は右手の実測として扱いません。画面の値はURDFの可動域内で保持し、現在のテレオペ設定を超えていても勝手に丸めません。

グローブ取得値は設定ファイルの隣の `*.pinch-session.json` へ取得直後に自動退避します。保存エラー後も残り、プロファイルとロボットの掴み姿勢が一致すれば次回起動時に復元します。再起動で実機操作やプレビューを自動開始しません。

### モデルと実機操作の区別

モデルはlive URDF、または `~/.cache/ai_worker/pinch-preview.json` の保存済みURDFから表示します。左右のメッシュをパッケージ名で区別し、同名の指先を反対側の形状で代用しません。`--mesh-dir` で実機のdescriptionパッケージ一式の検索先を指定できます。`--preview-state` はURDFとjointsを含む保存済みJSONの指定です。

ロボット姿勢修正画面にある「この手の実機を低速操作」は別機能です。live URDF、新鮮な実測・正常な機器診断・指令元の排他を確認し、明示的にONにしたときだけ実機へ送信します。最大0.15 rad/s、画面通信断0.6秒で停止します。保存モデルだけでは実機操作を許可しません。グローブ連動のプレビューボタンは実機操作を有効にしません。

実機へ保存値を適用する場合は、画面終了後に変換サービスを再起動します。7番／ペダルは腕の移動も伴うため、指だけの確認に使わないでください。実機ハンドへの他プログラムの同時指令や、Pilotとの同時操作は避けます。

旧式の2点・数値入力ツールは `./calibrate_hand_pinch.sh --terminal --side both` として残しています。通常のGUIとは校正方式が異なります。
