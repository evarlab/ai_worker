# 包丁切断ポリシー 実機投入の引き継ぎ

2026-12-09 時点。別の端末・別のエージェントがこの作業を続けるための資料。
手順と試験結果の詳細は [ffw_teleop/KNIFE_POLICY.md](ffw_teleop/KNIFE_POLICY.md)。
学習側の資料は別リポジトリ `basalte1199/ffw_sharpa_sim` の `docs/HANDOFF_knife_real_robot.md`。
機材・通信・テレオペ全般は [HARDWARE_HANDOFF.md](HARDWARE_HANDOFF.md)。

## 1. 現状

| 項目 | 状態 |
| --- | --- |
| 使っている方策 | `knife_tall_lag_handle3_depth_student`(頭・手首の深度画像入力)と `knife_tall_lag_handle3_student`(食材位置を手入力)。作業 PC の `~/knife_policies/` に固定コピー(把持ライブラリ込み)。`knife_policy_real.sh` の既定は後者、depth 版は `KNIFE_POLICY_EXPORT` で指定 |
| RViz での sim 再生 | 動作確認済み(`./knife_sim_rviz.sh --export <方策> --handle-scale 0`) |
| 実機 | 2026-12-09:handle3(模擬包丁)と depth 版(模擬包丁 → 本物の包丁)で、空振り(仮想まな板 5 cm 上)とまな板の高さでの実行。**本物の包丁・depth 版・15 秒で食材を一応切れた**。それまでは 1500 / 3000 版で空振りまで |
| 指先触覚 | ハンドドライバに追加済み、実機で動作(`right_hand_tactile:=true`)。座標系・接触点は未較正 |
| 学習側 | 実機との差(腕の遅れ、皮膚触覚なし、腕トルク)を反映した再学習をユーザーが進めている(2026-11-30 時点) |

まな板に当てると、当たったあとも下降指令が上限まで進み、推定で 1〜2 cm 押し込む(包丁が手の中で押し上げられる・
少し回る)。終了後も押し付けたまま保持するので、毎回人が lift を 3 cm 上げて離している。刃が当たった瞬間、
人差し指の指先の力が 0 → 6 N に立ち上がっていた(板の検出の手がかり)。

本物の包丁(2026-12-09)で分かったこと:柄の下端から刃の下端までが 2.6 cm(学習モデル 3.4 cm)→ `--edge-offset 0.008`。
柄の形が違い、握ると親指だけに 9 N(模擬包丁は中指 2 N)。まな板では刃の根元側しか当たらない(方策は刃のモデル上
根元と真ん中を同じ高さに保っているので、本物の刃の反りか、手の中での先端上がりの角度が原因)。押し込んだあと、
刃が鉛直から少し傾いた。

## 2. 次にやること(優先順)

1. **板の検出で下降を止める**(ポリシーの再学習は不要。下降の上限はポリシーの外のプリミティブが決めている)
   - 刃先の推定がまな板面の約 2 cm 上まで来たら、下降速度を最小(5 mm/s)にし、先行量(lead 2 cm)を小さくする。
   - 中指・人差し指の指先の力が、当たる前より 2 N 以上増え、かつ推定刃先がまな板面の ±2 cm 以内なら、
     下降指令をそこで止めて、エピソードを成功として終える。
   - まずループバックで確かめる(sim にはまな板の反力センサ `board_knife_force` があるので真値と比べられる)。
2. **終了・停止時に刃を持ち上げる**。今は実測位置で保持するだけなので、まな板に当たったまま終わると押し付けが続く。
   保持のあと、手を 2〜3 cm ゆっくり上へ逃がす。
3. **切れたかどうかの判断を方策に学習させる**(学習側への提案)。今は学習でシミュレータの切れ込み深さで打ち切って
   いるだけで、実機では時間いっぱい押し続ける。「切れた / 続ける」の出力を足し、teacher の真値(切れ込み・まな板の
   反力)から student(触覚・`arm_cmd`・深度)に蒸留、切れたら刃を上げて止まるまでを報酬に入れる。
4. **新しい方策が来たら**:`~/knife_policies/<名前>/` に固定 → `meta.json` の `obs_terms` / `actions` を
   今の版と比較(皮膚や腕トルクを外した版なら、ランナーの観測の組み立てを合わせる)→ 実機想定のループバック
   (下記)で 3000 版と比べる。
5. **比較実験**(準備済み。KNIFE_POLICY.md §4b):提案手法(depth 版)、深度なし版、遅れなしで学習した方策、
   固定軌跡(方策なしで真下に押し切る)を、同じ食材・同じ試行数で比べる。条件は `KNIFE_CONDITION` で切り替える。
   試行の順番・判定・集計は `python3 -m ffw_teleop.knife_trials`。遅れなしの版は今は `it3000` で代用している。
   これはライブラリ・観測も違うので、学習側に「handle3 と同じ設定で遅れだけなし」の student を頼むのが本来の形。
   条件あたり 15〜20 回あると差を言える。
6. 食材を置いて切る(柔らかいもの → 硬いもの)。食材の位置・サイズは当面手入力(`/knife_policy/food`)。
7. 頭の ZED Mini の depth からまな板の平面と食材の塊を推定して、手入力をやめる。

実機想定のループバック(handle3 は 96% / 3.9 mm、3000 版は 62〜83% / 1〜1.5 cm。詳細は KNIFE_POLICY.md §5):

```bash
PY=~/aiworker_mjlab/evarl_rl_mjlab/.venv/bin/python; export PYTHONPATH=$PWD/ffw_teleop
$PY -m ffw_teleop.knife_policy_runner --no-patch --viz-port 0 --calibration none --export <方策> --port 47701 &
$PY -m ffw_teleop.knife_runner_loopback --export <方策> --port 47701 --episodes 24 --rate 100 \
    --latency-ms 400 [--handle-scale 0]     # 学習と同じむだ時間 0.4 s。--arm-lag-tau 0.3 --latency-ms 100 も試す
```

## 3. depth 版の動かし方(2026-12-09 に実機で動作)

```bash
# 機体(ai_worker コンテナ):カメラ。RealSense は USB の差し込み口で左右を割り当てる(rs_serial.yaml のシリアル番号は
# 実物と違う)。ZED はインストール済み設定で depth_mode NONE なので、深度だけ有効にする上書きファイルを使う
ros2 launch ffw_bringup camera.launch.py head_camera_type:=zed auto_assign_cameras:=true colorize_depth:=false \
  ros_params_override_path:=/workspace/contactgrove_sharpa/zed_depth_override.yaml
# 機体:深度ブリッジ(生の深度は 1 枚 ~1 MB で LAN を best effort で渡すと欠けるので、機体の上で 80x60 に描き直す)
#   /workspace/contactgrove_sharpa/knife_depth/ に knife_depth_bridge.py・knife_kinematics.py・meta.json・URDF を置いてある
PYTHONPATH=/workspace/contactgrove_sharpa/knife_depth/ffw_teleop python3 -m ffw_teleop.knife_depth_bridge \
  --ros-args -p export:=/workspace/contactgrove_sharpa/knife_depth/export -p urdf:=/workspace/contactgrove_sharpa/knife_depth/robot.urdf
# 頭を学習時の角度へ:head_joint1 0.68、head_joint2 -0.15(少し右下を見る。depth 版はこの角度が必須)
# PC
KNIFE_POLICY_EXPORT=~/knife_policies/knife_tall_lag_handle3_depth_student ./knife_policy_real.sh --edge-offset 0.008 --episode-length 15
```

- ブリッジは、実機の深度を 3 次元点に戻し、TF の `head_link2` / `arm_r_link7` に学習モデルのカメラ(meta の `depth.compiled`)を
  置いて描き直す。実機の光学座標系はロボットの TF とつながっていないので、URDF の取り付け(`head_link2` →
  `zed_left_camera_optical_frame`、`arm_r_link7` → `camera_right_link`)と RealSense の TF で組み立てている。
  sim での検証:位置・画角の違うカメラからの描き直しで手首の誤差 中央値 1 mm、頭 5 mm(縁の見え隠れを除く)。
- 実機の画像と学習時の画像の違い:頭の上半分に部屋(学習は机とロボットだけ)、机の大きさ・位置が違う、手首の有効画素が
  57%(sim 97%)。それでも動作した。
- ループバック(sim の深度を流す、`--depth-timeout 30`):模擬包丁と同じ柄 83%、柄ランダム 71%。
- 方策が見た深度画像は、エピソードのログ(`episode_*.npz` の `img_depth_head` / `img_depth_wrist`)に記録される
  (2026-12-09 以降。それ以前の実機の実行には画像が残っていない)。学習側で sim との差を調べるのに使う。

## 4. 実機で分かったこと(必ず読む)

- **実機 URDF の base_link は床面**(車輪半径 0.087 m)。学習の MJCF は base_link が床から 0.15 m。
  学習のまな板(world 0.85 m)は base_link から 0.70 m。`board_top_floor` には**刃が当たる面**
  (机にまな板を置くならまな板の上面。2026-11-30 は 0.72 m)を入れる。エントリ 857 では lift −0.143。
- **lift は胴体ごと両腕を上下させる**。下げると体の横に垂れた左手が台車に当たる(非常停止 1 回)。
  `set_lift` と `move_to_start` は両腕・両手と台車の距離を確認してから動く。手で lift を動かすときも同じ確認をする。
- **bringup を止める・再起動すると腕のトルクが切れて垂れる**。再起動後は基準姿勢(`teleop_start_pose.json`)
  → 開始姿勢の順に戻す。トルクを切る前に包丁を外すか、人が支える。
- **腕は指令から約 0.4 s 遅れる**(JTC + Dynamixel のプロファイル)。IK は前回の指令を起点に進める(実測起点だと
  ループバック成功率 29%)。安全停止の閾値も遅れ込みの分布で決めてある。止まった直後の指令は実測より先にあるので、
  ROS ノードはすぐ実測位置で保持する。
- **腕の effort は静止摩擦で決まり、使えない**。腕トルクの観測はモデルの重力トルクで代用している。
- `/joint_states` は機体で 100 Hz。PC では **reliable 購読だと 30 秒に 1 回ほど 0.33 s 詰まる** → best effort で購読。
- ROS ノードは**シングルスレッド実行器**。マルチスレッド実行器 + 速いタイマーで CPU 1 コアを使い切り、計測が途切れた。
- このPCで重い処理(他のエージェントの sim2sim 並列評価など)が走ると方策ループが 25 Hz まで落ちる。実機の前に `uptime`。
- 指先触覚:何も触れていなくても 0.2〜1.8 N のずれ → 手を開いた状態で `tare_tactile`(直近 1 秒の平均)。
  小指のチャンネルは 0 のままのことがある。掌・指節の皮膚触覚はこのハンドにはない(0 を入れている)。
- 手が `0x0907`(ケーブル断の記録)を持っていると bringup ごと落ちる。機体の再起動後は bringup の前に
  `/workspace/contactgrove_sharpa/clear-network-latch` を実行する(両手に接続するので bringup 停止中に)。
  `0x0501`(関節限界)は接触から離して接続し直すと消えた。急ぐときは `hands:=right`。
- `lift_controller` はトピックを購読していない。アクション `/lift_controller/follow_joint_trajectory` を使う。
- `pkill -f <パターン>` はそのコマンド自身のシェルにも一致して自分を殺す。PID ファイルか
  `ps ... | grep -v grep` で対象を絞る。

- ネットワーク:PC と機体の往復 2.3 ms。腕自体の遅れ(約 0.4 s)に比べて無視できるので、方策は PC で動かしてよい。
  ただし PC から機体の名前 `ffw-snpr48a1130.local` が解決できないことがある → `AI_WORKER_SSH_HOST=robotis@192.168.6.2`。
- 握り(`hold_grip: lib` の版):ライブラリの指の角度をそのまま指令すると指先の力がほぼ 0 で、包丁が自重で回った。
  曲げ関節を +0.15 rad(`--grip-extra`)閉じる。開始 0.3 s 後からは方策が指を最大まで閉じる。
- 意図して仮想まな板を上げた空振りでは `prepare` が警告を出し `start` が拒否されるので、その 1 回だけ
  `ros2 param set /knife_policy allow_placement_warnings true`。
- 左手の指が範囲外に曲がったままだと `0x0501` が消えない(2026-12-09 は人差し指・薬指の DIP)。手で伸ばす。
- 右手側の USB-LAN アダプターが、機体の起動直後に認識されていないことがあった(しばらくして認識)。

## 5. この作業 PC にしかないもの

| 場所 | 中身 |
| --- | --- |
| `~/knife_policies/knife_tall_lag_handle3_student/` | 固定した方策(把持ライブラリ・`SHA256SUMS` 込み)。`knife_policy_real.sh` の既定 |
| `~/knife_policies/knife_tall_lag_student/`、`..._handle3_depth_student/`、`knife_slice_student_it3000/` | ほかの版 |
| `~/knife_policies/knife_slice_student_it1500/` | 2026-11-29 昼に使った版(比較用) |
| `~/ffw_sharpa_sim/` | 学習側リポジトリ(制御器 `src/ffw_sharpa_deploy/knife_controller.py`、把持ライブラリ、sim2sim) |
| `~/aiworker_mjlab/evarl_rl_mjlab/.venv/` | mujoco + torch の Python 3.13 venv(ランナー・ループバック用。rclpy は入らない) |
| `~/.cache/ai_worker/vr_preview/robot.urdf` | 実機から取った URDF(`./preview_vr.sh --refresh-model` で再取得) |
| `~/.local/state/ai_worker/knife_policy/` | エピソードのログ(`episode_*.npz`)、触覚のゼロ点 `tactile_tare.json`、腕 effort の記録 |
| 機体 `/workspace/contactgrove_sharpa/backup_knife_tactile_*` | 触覚対応ドライバを入れる前のファイル(`COLCON_IGNORE` 付き) |

機体側の `ffw_sharpa_hardware`・xacro・launch は、このリポジトリの内容でビルド済み。ただし機体の launch ファイルは
PC の版より古い(`startup_head_down` なし)ので、触覚の引数だけを当ててある。

## 6. 実機を動かす最短手順

詳細と各サービスの意味は KNIFE_POLICY.md §3。

```bash
# 機体:bringup(触覚あり)
ros2 launch ffw_bringup ffw_sg2_sharpa_follower_ai.launch.py hands:=both init_position:=false \
  hand_speed_coeff:=0.5 launch_cameras:=false launch_lidar:=false right_hand_tactile:=true
# PC:方策スタック(シャドーモードで起動)
./knife_policy_real.sh
# 両腕を基準姿勢(teleop_start_pose.json)へ。体の横に垂れた姿勢からは、経路で台車に近づかないことを
# knife_kinematics.path_clearance で確かめてから arm_{l,r}_controller の follow_joint_trajectory で送る
# (2026-11-30 は対話中の一時スクリプトで実施。サービス化はまだ → §2 に追加してよい)
S=/knife_policy
ros2 param set $S board_top_floor 0.72   # handle3 / tall_lag ではエントリ 660、刃はまな板の 10.4 cm 上、lift −0.144
ros2 service call $S/plan std_srvs/srv/Trigger
ros2 service call $S/enable_commands std_srvs/srv/SetBool "{data: true}"
ros2 service call $S/move_to_start std_srvs/srv/Trigger
ros2 service call $S/set_lift std_srvs/srv/Trigger
ros2 service call $S/open_hand std_srvs/srv/Trigger ; ros2 service call $S/tare_tactile std_srvs/srv/Trigger
# 包丁を渡して(手を入れる間は enable_commands false)
ros2 service call $S/grasp std_srvs/srv/Trigger
# 机・まな板を置き、食材の推定値を出してから
ros2 service call $S/prepare std_srvs/srv/Trigger   # 警告があると start は拒否される
ros2 service call $S/start std_srvs/srv/Trigger
# 終わったら刃をまな板から離す(§2 の 2 が入るまでは手動):lift を 3 cm 上げる
ros2 action send_goal /lift_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [lift_joint], points: [{positions: [-0.113], time_from_start: {sec: 2}}]}}"
```
