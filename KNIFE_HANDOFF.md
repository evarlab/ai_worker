# 包丁切断ポリシー 実機投入の引き継ぎ

2026-11-30 時点。別の端末・別のエージェントがこの作業を続けるための資料。
手順と試験結果の詳細は [ffw_teleop/KNIFE_POLICY.md](ffw_teleop/KNIFE_POLICY.md)。
学習側の資料は別リポジトリ `basalte1199/ffw_sharpa_sim` の `docs/HANDOFF_knife_real_robot.md`。
機材・通信・テレオペ全般は [HARDWARE_HANDOFF.md](HARDWARE_HANDOFF.md)。

## 1. 現状

| 項目 | 状態 |
| --- | --- |
| 使っている方策 | student 3000 イテレーション(ffw_sharpa_sim 4d6d934、sim2sim 99%)。作業 PC の `~/knife_policies/knife_slice_student_it3000/` に固定コピー |
| RViz での sim 再生 | 動作確認済み(`./knife_sim_rviz.sh`) |
| 実機 | シャドーモード → 空中 → 机ありの空振り(仮想まな板を 5 cm 上)→ まな板の高さに合わせた空振り(当てる)まで実施。食材を実際に切る試験はまだ |
| 指先触覚 | ハンドドライバに追加済み、実機で動作(`right_hand_tactile:=true`)。座標系・接触点は未較正 |
| 学習側 | 実機との差(腕の遅れ、皮膚触覚なし、腕トルク)を反映した再学習をユーザーが進めている(2026-11-30 時点) |

まな板に当てた試験では、刃が当たったあとも下降指令が上限まで進み、包丁が手の中で 2〜3 cm 押し上げられた
(中指の指先の力 +3〜7 N)。終了後も押し付けたまま保持していたので、毎回人が lift を上げて離していた。

## 2. 次にやること(優先順)

1. **板の検出で下降を止める**(ポリシーの再学習は不要。下降の上限はポリシーの外のプリミティブが決めている)
   - 刃先の推定がまな板面の約 2 cm 上まで来たら、下降速度を最小(5 mm/s)にし、先行量(lead 2 cm)を小さくする。
   - 中指・人差し指の指先の力が、当たる前より 2 N 以上増え、かつ推定刃先がまな板面の ±2 cm 以内なら、
     下降指令をそこで止めて、エピソードを成功として終える。
   - まずループバックで確かめる(sim にはまな板の反力センサ `board_knife_force` があるので真値と比べられる)。
2. **終了・停止時に刃を持ち上げる**。今は実測位置で保持するだけなので、まな板に当たったまま終わると押し付けが続く。
   保持のあと、手を 2〜3 cm ゆっくり上へ逃がす。
3. **新しい方策が来たら**:`~/knife_policies/<名前>/` に固定 → `meta.json` の `obs_terms` / `actions` を
   今の版と比較(皮膚や腕トルクを外した版なら、ランナーの観測の組み立てを合わせる)→ 実機想定のループバック
   (下記)で 3000 版と比べる。
4. 食材を置いて切る(柔らかいもの → 硬いもの)。食材の位置・サイズは当面手入力(`/knife_policy/food`)。
5. 頭の ZED Mini の depth からまな板の平面と食材の塊を推定して、手入力をやめる。

実機想定のループバック(これまでの基準。3000 版は 62〜83% 成功、厚さ誤差 1〜1.5 cm):

```bash
PY=~/aiworker_mjlab/evarl_rl_mjlab/.venv/bin/python; export PYTHONPATH=$PWD/ffw_teleop
$PY -m ffw_teleop.knife_policy_runner --no-patch --viz-port 0 --calibration none --export <方策> --port 47701 &
$PY -m ffw_teleop.knife_runner_loopback --export <方策> --port 47701 --episodes 24 --rate 100 \
    --no-skin --arm-lag-tau 0.3 --latency-ms 100
```

## 3. 実機で分かったこと(必ず読む)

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

## 4. この作業 PC にしかないもの

| 場所 | 中身 |
| --- | --- |
| `~/knife_policies/knife_slice_student_it3000/` | 固定した方策(`SHA256SUMS` あり)。`knife_policy_real.sh` の既定 |
| `~/knife_policies/knife_slice_student_it1500/` | 2026-11-29 昼に使った版(比較用) |
| `~/ffw_sharpa_sim/` | 学習側リポジトリ(制御器 `src/ffw_sharpa_deploy/knife_controller.py`、把持ライブラリ、sim2sim) |
| `~/aiworker_mjlab/evarl_rl_mjlab/.venv/` | mujoco + torch の Python 3.13 venv(ランナー・ループバック用。rclpy は入らない) |
| `~/.cache/ai_worker/vr_preview/robot.urdf` | 実機から取った URDF(`./preview_vr.sh --refresh-model` で再取得) |
| `~/.local/state/ai_worker/knife_policy/` | エピソードのログ(`episode_*.npz`)、触覚のゼロ点 `tactile_tare.json`、腕 effort の記録 |
| 機体 `/workspace/contactgrove_sharpa/backup_knife_tactile_*` | 触覚対応ドライバを入れる前のファイル(`COLCON_IGNORE` 付き) |

機体側の `ffw_sharpa_hardware`・xacro・launch は、このリポジトリの内容でビルド済み。ただし機体の launch ファイルは
PC の版より古い(`startup_head_down` なし)ので、触覚の引数だけを当ててある。

## 5. 実機を動かす最短手順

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
ros2 param set $S board_top_floor 0.72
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
