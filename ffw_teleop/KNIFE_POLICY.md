# 包丁切断ポリシー(student)の RViz 確認と実機投入

学習側の引き継ぎ書は `~/ffw_sharpa_sim/docs/HANDOFF_knife_real_robot.md`。
方策は学習側の `~/ffw_sharpa_sim/deploy/knife_slice_student/` を、版ごとに `~/knife_policies/` へ固定コピーして使う
(学習側は同じパスに上書きで export するため)。現行(2026-12-09〜)は `~/knife_policies/knife_tall_lag_handle3_student/`
(腕の遅れ 0.3〜0.5 s・開始高さ 8〜15 cm・柄の形ランダムで学習、ffw_sharpa_sim 19ac325 以降)。
ほかに `knife_tall_lag_student`(柄は模擬包丁の形のみ)、`knife_tall_lag_handle3_depth_student`(depth 画像入力、
`knife_depth_bridge.py` 経由で対応、手順は KNIFE_HANDOFF.md §3)、旧版 `knife_slice_student_it3000` / `_it1500`。固定コピーには把持ライブラリ(`lib_file`)も入れ、
ランナーはそちらを優先して読む。`knife_policy_real.sh` は起動時に
`SHA256SUMS` を照合する。別の版は `KNIFE_POLICY_EXPORT=<ディレクトリ> ./knife_policy_real.sh`。

新しい版の固定手順:

```bash
V=knife_slice_student_itNNNN; D=~/knife_policies/$V; mkdir -p $D
cp -p ~/ffw_sharpa_sim/deploy/knife_slice_student/{meta.json,policy.onnx,policy.pt,robot_default.npz,scene.mjb} $D/
(cd $D && sha256sum meta.json policy.onnx policy.pt robot_default.npz > SHA256SUMS)
# meta.json の obs_terms / actions が前の版と同じか確認してから、下のループバック試験を回す
```
観測・行動・プリミティブ・IK は学習側の参照実装
`~/ffw_sharpa_sim/src/ffw_sharpa_deploy/knife_controller.py` をそのまま使い、こちらには複製しない。

## 構成

mjlab の venv(Python 3.13、mujoco + torch)では rclpy が動かないので、2 プロセスに分ける。

| プロセス | Python | 役割 |
| --- | --- | --- |
| `knife_policy_runner.py` | venv | 観測生成、方策(50 Hz)、プリミティブ + IK(計測周期)、安全停止、ログ |
| `knife_policy_ros.py` | システム | `/joint_states`・食材推定・触覚 → runner、runner の目標 → 腕・手の軌道指令(有効時のみ) |
| `knife_rviz_bridge.py` | システム | runner / sim の可視化フレーム → TF `knife_world`、包丁・食材・まな板・IK 目標のマーカー |
| `knife_sim_stream.py` | venv | sim2sim の MuJoCo 世界で方策を実時間再生(RViz 確認用、実機なし) |
| `knife_runner_loopback.py` | venv | sim を実機役にして runner を UDP 経由で検証(depth 版は sim の深度も流す) |
| `knife_depth_bridge.py` | システム(機体上) | 実機の深度 → 学習モデルのカメラの 80×60 平面深度 → `/knife_policy/depth/{head,wrist}` |

プロセス間は localhost の UDP(JSON)。runner は自分ではロボットと通信しない。

## 1. RViz で sim の再生を見る(実機不要)

```bash
./knife_sim_rviz.sh                 # 食材・厚さはランダム、エピソードを繰り返す
./knife_sim_rviz.sh --rate 0.3 --food cucumber --thick 15
```

ROS_DOMAIN_ID=96、localhost のみ。ロボットモデルは `~/.cache/ai_worker/vr_preview/robot.urdf`
(実機から取得済みの URDF。無ければ `./preview_vr.sh --refresh-model`)。
包丁は手の座標系に描くので、RViz の手に sim と同じ握り方で表示される。

## 2. 学習 MJCF と実機 URDF の違い(重要)

| 箇所 | 学習 MJCF | 実機 URDF |
| --- | --- | --- |
| base_link の高さ | world z = 0.15 | ルート |
| `arm_base_link` の x | +0.0055 | −0.0199(25.4 mm 後ろ) |
| `arm_r_link7` → `right_hand_C_MC` | 0.145 m | 0.1181 m(A v2 アダプター 72 + 17.1 + 29 mm) |
| 指先ボディの座標軸 | — | MJCF と x 軸まわりに 180° 違う(位置は一致) |

runner は MJCF の上の 2 か所を URDF に合わせて書き換えてから FK・ヤコビアンを計算する。
起動時に、右手と指先 5 本の位置を URDF と比べて 2 mm 以上ずれていれば停止する(現状 0.00 mm)。
書き換え後は「MJCF の world = URDF の base_link + (0, 0, 0.15)」。食材推定は base_link で渡す。

指先の触覚は学習では MJCF の指先座標系で表されている。実機の触覚を入れるときは、
上の 180° の違いを含めて座標系を合わせること。

## 3. 実機(シャドーモード → 指令あり)

前提:VR テレオペの腕 IK・グローブ追従は止めておく(同じコントローラーに二重に指令しない)。
このPCで重い処理(他のエージェントの sim2sim 並列評価など)が走っていないこと。2026-11-29 には
CPU 飽和で方策ループが 100 Hz → 25 Hz に落ち、手首が暴れて停止した(`uptime` で確認)。

本体 bringup(触覚あり。普段の 2 番ペインの引数に `right_hand_tactile:=true` を足す):

```bash
ros2 launch ffw_bringup ffw_sg2_sharpa_follower_ai.launch.py hands:=both init_position:=false \
  hand_speed_coeff:=0.5 launch_cameras:=false launch_lidar:=false right_hand_tactile:=true
```

- bringup を止める・再起動すると腕のトルクが切れて**両腕が垂れる**。再起動後は基準姿勢
  (`config/teleop_start_pose.json`)に戻してから始める。
- 手が `ERROR_NETWORK_LINK_DOWN_LATCHED (0x0907)` や `ERROR_JOINT_LIMIT_EXCEEDED (0x0501)` を
  持っていると有効化を拒否して `ros2_control_node` ごと落ちる。0x0907 は
  `/workspace/contactgrove_sharpa/clear-network-latch` で解除できた(両手に接続するので bringup 停止中に)。
  0x0501 は手から離れたあと、接続し直すと消えた。急ぐときは `hands:=right` で起動できる。
- `lift_controller` はトピックを購読しておらず、アクション `/lift_controller/follow_joint_trajectory` のみ。

```bash
./knife_policy_real.sh            # runner + ROS ノード + RViz。ROS_DOMAIN_ID=0、シャドーモード
```

机があると開始姿勢への移動で腕が当たるので、**開始姿勢へ移動してから机を置く**。

```bash
S=/knife_policy
# 1. 机なしで計画:開始姿勢(把持ライブラリの典型エントリ)、lift 目標、食材を置く位置
ros2 param set $S board_top_floor 0.70        # まな板上面の床からの高さ [m]
ros2 service call $S/plan std_srvs/srv/Trigger
# 2. 指令あり(人が非常停止できる状態で)。右腕を開始姿勢へ → lift を合わせる
ros2 service call $S/enable_commands std_srvs/srv/SetBool "{data: true}"
ros2 service call $S/move_to_start std_srvs/srv/Trigger  # ≤0.1 rad/s、≥5 s、台車との距離を確認してから動く
ros2 service call $S/set_lift std_srvs/srv/Trigger       # plan の lift_target へ ≤0.015 m/s、両腕・両手と台車の距離を確認
# 3. 手を開いて、何も触れていない状態で触覚のゼロ点を取る → 指令を切って包丁を渡す → 握る
ros2 service call $S/open_hand std_srvs/srv/Trigger
ros2 service call $S/tare_tactile std_srvs/srv/Trigger   # 指を閉じた状態で取らない(指同士の接触が入る)
ros2 service call $S/enable_commands std_srvs/srv/SetBool "{data: false}"   # 手を入れる間
ros2 service call $S/enable_commands std_srvs/srv/SetBool "{data: true}"
ros2 service call $S/grasp std_srvs/srv/Trigger          # 2 秒で握る
# 4. 机・まな板・食材を置き、食材の推定値を出す
#    c = base_link の中心 [m]、h = 半サイズ [幅/2, 長さ/2, 高さ/2]、
#    yaw = 食材座標系の向き [rad](長軸は食材座標系の y 軸 = yaw + 90°。plan の food_yaw_deg)
ros2 topic pub -r 2 /knife_policy/food std_msgs/msg/String \
  "{data: '{\"c\": [0.575, -0.27, 0.72], \"h\": [0.02, 0.06, 0.02], \"yaw\": 0.86}'}"
# 5. 配置チェック → 実行
ros2 service call $S/prepare std_srvs/srv/Trigger
ros2 param set $S thick_mm 15.0
ros2 service call $S/start std_srvs/srv/Trigger
ros2 service call $S/stop std_srvs/srv/Trigger           # 腕はその場で保持、握りは維持
ros2 topic echo $S/status
```

`board_top_floor` は**刃が当たる面**の高さ(机の上にまな板を置くなら、まな板の上面)。2026-11-30 は
机の天板 0.70 m で計画し、まな板の厚みの分だけ刃が早く当たった。

最初の空振りは、食材推定の z を実際より高くして(仮想まな板面を当たる面の 5 cm 上に)刃が届かないようにする。
2026-11-29 は 3 cm 上にしたが、ロッキングで推定刃先が机の高さまで下がった。

`plan` の lift 目標は「開始姿勢の刃先がまな板の 7 cm 上」(学習と同じ)になる値。学習は lift −0.15・
まな板 0.85 m(学習の MJCF の world。base_link はその 0.15 m 上)。実機 URDF の base_link は床面にある
(車輪半径 0.087 m)ので、学習のまな板は base_link から 0.70 m = 70 cm の机に相当する。
エントリ 857 では lift −0.163(手の取り付け長さの差などで学習の −0.15 から少しずれる)。
`prepare` は、実測の手から求めた包丁の位置に対する食材のずれ(刃の座標系)、向き、まな板の高さ、
開始姿勢からのずれ、サイズを返し、学習の範囲を外れると警告する。食材位置の学習時のばらつきは
±2.5 cm、刃の向き ±6°。エントリ 857 の食材は、刃の根元から刃に沿って 6.3 cm、刃の真下。

停止時・エピソード終了時は、腕を実測姿勢で保持し、指は最後の握り目標のままにする(包丁を落とさない)。
腕は指令から約 0.4 s 遅れるので、最後の指令は実測より先(手首で 0.1 rad 程度)にある。保持を出さないと
腕はそこまで動き続け、刃が約 3 cm 下がる(2026-11-30 に起きた)。ROS ノードは、ランナーの停止を受けたときと、
実行中にランナーから 0.1 s 返事がないときに、すぐ実測位置で保持し、そのエピソードを打ち切る。

`/joint_states` は best effort で購読する。reliable では PC 側で 30 秒に 1 回ほど 0.33 s の配信の詰まりがあり
(機体側のタイムスタンプは 10 ms 間隔で正常)、計測途絶で停止していた。best effort では 60 秒で最大 30 ms。

触覚のゼロ点は `~/.local/state/ai_worker/knife_policy/tactile_tare.json` に保存され、ノード再起動後も使われる。

### 待機(トルクを切る)

右腕を基準姿勢(上・後ろ寄り)に戻し、包丁を外し(`open_hand`)、方策スタックを止めてから bringup を止める。
トルクが切れると腕は自重で下がるので、人が支えるか、机を離してから全関節 0 の休止姿勢に下ろす
(右手は前方 0.35 m・高さ 0.5〜0.6 m を通るので机の縁に注意)。lift はその高さで止まる。

### runner の安全停止

| 条件 | 既定 |
| --- | --- |
| IK 目標と実際の手の水平差 / 上向き差 | 6 cm |
| 目標が手より下にある量(下降の先行 2 cm を除く) | 7 cm(腕の遅れ込みの正常時最悪 −7.0 cm に余裕) |
| 包丁が開始姿勢の「切断ボックス」の外(プリミティブ + 手首残差 + 2 cm) | 刃方向 9 cm、横 7 cm、上 6.5 cm |
| 推定刃先が推定まな板面より下 | 4 cm(推定は手内の滑り・回転を含まないため粗い。下降指令そのものはまな板 −3 mm で頭打ち) |
| 腕目標と実測の差 | 0.40 rad(実機の腕は指令から約 0.4 s 遅れる。正常時最悪 0.31 rad) |
| 腕の指令速度 | 1.2 rad/s で頭打ち(停止ではなく制限) |
| 腕の実測関節速度 | 1.8 rad/s |
| 腕目標が関節限界から | 0.05 rad 以内 |
| 計測が途切れる | 0.2 s |
| エピソード時間 | 8 s |

目標と実際の差は設計上大きくなる(下降目標は切れ込み + 2 cm まで先行し、横 3.5 cm の移動に
約 0.3 s かかる)。そのため差は粗い閾値にとどめ、作業範囲の箱で抑える。
閾値はループバック試験の正常時分布から決めた(下記)。

ログ:`~/.local/state/ai_worker/knife_policy/episode_*.npz`(観測、行動、関節の目標と実測、
手の目標と実測、深さ推定、安全指標)。depth 版では、方策が各ステップで見た深度画像も入る:
`img_depth_head` / `img_depth_wrist`([ステップ, 60, 80] uint16 mm、0 = 欠損)、`img_t`(エピソード内の時刻)、
`img_depth_*_age`(画像が届いてからの秒数)。`meta` に `depth_groups`、`head_q_start`(開始時の頭の角度)、
`edge_offset`。生のカメラ画像(高解像度)が要るときは、機体で `record_rosbag.sh` を併用する。

```python
z = np.load("episode_....npz"); head = z["img_depth_head"] / 1000.0   # m、0 は欠損
```

## 4. 実機の入力の対応状況

| 観測 | 状況 |
| --- | --- |
| 指先触覚 `tip` | ハンドドライバに触覚の出力を追加した(下記)。既定は無効。座標系・スケールは要較正 |
| 皮膚 `skin`(指節・掌 11 か所) | SDK の ESKIN は mozi 系デバイスのみで、このハンドでは取れない見込み。0 を入れる |
| 腕トルク `arm` の tau | **モデルの重力トルクで代用**。実機の effort は静止摩擦でほぼ決まり使えない(下記) |
| 指トルク `jtau` | Sharpa の effort(SDK のトルク)をそのまま使う。`--finger-effort-scale` |
| 食材推定 `food_cam` | 当面は手入力(`/knife_policy/food`) |
| 包丁の手内姿勢 H | 把持ライブラリの値を仮定。実際の握りとの差は未評価 |

### 指先触覚(ffw_sharpa_hardware)

ハードウェアパラメータ `tactile`(既定 `false`)を追加した。`false` のときの動作は従来と同じ
(SDK に触覚無効で接続)。有効にするには本体 bringup に引数を付ける。

```bash
ros2 launch ffw_bringup ffw_sg2_sharpa_follower_ai.launch.py ... right_hand_tactile:=true
```

- SDK の触覚コールバックで、右手はチャンネル 0〜4(親指〜小指)の `F6`(fx fy fz tx ty tz)と
  `CONTACT_POINT`(先頭 3 値)を受け、`/sharpa/right_hand/tactile`(`std_msgs/Float32MultiArray`、
  5 × [F6, 接触点 3, 経過秒]、経過秒は未受信なら −1)に最大 200 Hz で出す。触覚自体は手の中の推論で 30 Hz。
- 有効時は、触覚系の機器コード(0x07xx、0x0815〜0x0819)で指を hold しない。`/diagnostics` に
  `tactile_ready`、`tactile_frames`、`tactile_fault` を出す。
- 触覚が準備できなければ代替ポートを 1 回試し、それでも駄目なら触覚なしで続ける(関節は影響なし)。
- PC の SDK 5.1.0 と実機の SDK 5.0.11 の両方でビルド確認、実機で動作確認済み(2026-11-29)。
  実機では `/joint_states` と同じ 100 Hz で出る。小指のチャンネルが 0 のままのことがある。
  何も触れていなくても指先に 0.2〜0.5 N のずれがあるので `tare_tactile` でゼロ点を取る。

方策側への変換は `knife_policy_ros.py` が行い、`~/.config/ai_worker/knife_policy.json` の `tactile` を使う。

```json
{"tactile": {"force_R": [[1,0,0],[0,1,0],[0,0,1]], "force_scale": 1.0,
             "contact_calibrated": false, "contact_R": [[1,0,0],[0,1,0],[0,0,1]],
             "contact_scale": 0.001, "contact_offset": [[0,0,0],[0,0,0],[0,0,0],[0,0,0],[0,0,0]]}}
```

`force_R` はセンサの力 → 学習時の指先ボディ座標系(MJCF。URDF の指先とは x 軸まわりに 180° 違う)。
指ごとに 5 個の 3×3 を並べてもよい。接触点は SDK の値が画像上の座標とみられるため、較正するまで 0 にする
(`contact_calibrated: false`)。較正は、指先を既知の向きで押して力の向きを見て決める。

### 腕トルクの較正

他の処理には影響しない(聞くだけ)。右腕を 10 姿勢以上に、各姿勢で 1 秒ほど止めながら動かす
(テレオペで可。包丁・接触なし)。既存の rosbag も使える。

```bash
/usr/bin/python3 -m ffw_teleop.knife_effort_calibration record --seconds 120 -o arm_effort.npz
# または: /usr/bin/python3 -m ffw_teleop.knife_effort_calibration bag <rosbag ディレクトリ> -o arm_effort.npz
~/aiworker_mjlab/evarl_rl_mjlab/.venv/bin/python -m ffw_teleop.knife_effort_calibration fit arm_effort.npz --write
```

関節ごとに `重力トルク ≈ scale × effort + offset` を当てはめ(静止サンプルのみ)、
`knife_policy.json` の `arm_effort` に書く。runner は起動時に読み込む。R² が低い関節は動かし方を増やす。
`knife_effort_poses.py` は右腕をライブラリ姿勢・基準姿勢との中間・関節 2/4 のずらしの 14 姿勢へ
自動で動かして記録する(台車チェックあり、机がない状態で)。

**2026-11-29 の結果:使えない。** 同じ開始姿勢(重力トルクは同じ)に 3 回戻ったときの関節 1 の effort が
−69 / −75 / −44 とばらつき、R² は関節 4 の 0.78 以外 0.0〜0.35。静止中の電流はギアの静止摩擦
(どちらから来て止まったか)で決まる。学習時の腕トルクは摩擦のない理想サーボの値なので、
較正値は書かずにモデルの重力トルクで代用している。学習側で腕トルクを入力から外すか、
摩擦込みのノイズで学習するのが根本対策。

## 4b. 比較実験(提案手法とベースライン)

提案手法だけの成功率では弱いので、同じ食材・同じ試行数でベースラインと比べる。

| 条件 `KNIFE_CONDITION` | 中身 | 方策 |
| --- | --- | --- |
| `proposed` | 提案手法:腕の遅れ入り + 柄ランダム + depth 画像 | `knife_tall_lag_handle3_depth_student` |
| `no_depth` | 深度なし版(他は同じ学習) | `knife_tall_lag_handle3_student` |
| `no_lag` | 遅れなしで学習した方策 | 既定 `knife_slice_student_it3000`(`KNIFE_NO_LAG_EXPORT` で差し替え) |
| `fixed` | 固定軌跡:方策なしで真下に押し切るだけ | `no_depth` と同じ版の制御器・握り・開始姿勢を使う |

`fixed` は制御器のプリミティブにパラメータを固定で入れる(`--fixed-action 0.5,0,0,0.5`、`KNIFE_FIXED_ACTION` で変更可)。
内訳は下降速度 0.5(約 2.8 cm/s)、ストロークなし、揺らしなし、横ずれなし。手首の補正は 0。
指は握りの 0.3 s 後から、方策の指の型を全閉にした握り(`--fixed-grip closed`)にする。ライブラリの握り(`lib`)では、
ループバックで 4 回中 3 回、握り直しの直後に包丁を落とした。下降の止め位置は方策と同じ(推定まな板面 −3 mm)、
安全停止も同じ。厚さの指令は使わない(厚さは置き位置で決まる)ので、厚さ誤差は比べられない。

**`no_lag` の注意**:遅れだけを変えた版は今はない。`it3000` は遅れのほかに次も違う。
- 開始高さ:把持ライブラリが tall でないので、開始時の刃が低い。開始姿勢と lift も変わる。
- 柄:ランダムにしていない。
- 観測:腕トルクと皮膚が入っている。実機では腕トルクは重力トルクで代用し、皮膚は 0。

そのため、結果は「遅れ」だけの効果とは言えない。きれいな比較には、学習側に handle3(depth なし)と
同じ設定で `cmd_delay_s` なしの student を出してもらい、`KNIFE_NO_LAG_EXPORT=<ディレクトリ名>` で使う。

### そろえるもの

- 食材:同じ種類、同じ長さに切りそろえたもの。毎回新しい一切れを `plan` の位置・向きに置く。
- 条件ごとに変えない設定:`thick_mm`、`board_top_floor`、`--edge-offset`、`--episode-length`。
  握り直しをするかどうかも全条件でそろえる。
- 順番:条件をラウンドごとにランダムに回す。包丁の切れ味・食材のロット・機体の状態の変化が、
  特定の条件に偏らないようにする。
- 試行数:条件あたり 10 回だと、90% 対 50% でも Fisher の正確検定で p = 0.14 にしかならない。
  15 回で p = 0.05、20 回で p = 0.014。差を主張するなら条件あたり 15〜20 回。

### 手順

ROS ノードと RViz は起動したままにして、ランナーだけを条件ごとに入れ替える。ROS ノードが `plan` のエントリを覚えていて、
`prepare` のときに新しいランナーへ渡す。把持ライブラリが違う版(`no_lag`)では、ランナーが拒否して
`plan` のやり直しを求める。その場合は開始姿勢と lift が変わる。

```bash
# 端末 1:ROS ノード + RViz(ランナーなし)
KNIFE_NO_RUNNER=1 ./knife_policy_real.sh
# 試行の順番を作る(--block-size 5 で同じ条件を 5 回続ける = 入れ替えが減る。1 なら毎回入れ替え)
python3 -m ffw_teleop.knife_trials plan --name cmp1 --trials 15 --block-size 5 --food cucumber --thick-mm 15
python3 -m ffw_teleop.knife_trials next --name cmp1          # 次の条件を表示し、試行の開始時刻を記録
# 端末 2:その条件のランナー(条件が変わるたびに Ctrl-C して起動し直す。オプションは全条件で同じに)
KNIFE_CONDITION=proposed KNIFE_RUNNER_ONLY=1 ./knife_policy_real.sh --edge-offset 0.008 --episode-length 15
# いつもどおり prepare → start(depth 版は機体で knife_depth_bridge も動かす)
# 判定を記録(最新のエピソードログを条件名で探して、状態・深さ推定などを一緒に書く)
python3 -m ffw_teleop.knife_trials record --name cmp1 --result success   # success / partial / fail [--note ...]
python3 -m ffw_teleop.knife_trials summary --name cmp1                   # 条件ごとの成功率、95% CI、提案手法との p 値
```

判定の基準:
- `success`:切片が完全に分かれた。
- `partial`:刃は入ったが、つながっている。
- `fail`:切れない、包丁が滑った・落ちた、途中で止まった。安全停止したかどうかはログの状態から別の列に残る。

記録は `~/.local/state/ai_worker/knife_policy/trials/<name>.csv`。エピソードログの `meta` には `condition`、`fixed_action`、
`thick`、`food`、`episode_length` が入る。

## 5. ループバック試験

```bash
PY=~/aiworker_mjlab/evarl_rl_mjlab/.venv/bin/python; export PYTHONPATH=$PWD/ffw_teleop
$PY -m ffw_teleop.knife_policy_runner --no-patch --viz-port 0 &
$PY -m ffw_teleop.knife_runner_loopback --episodes 24 [--no-tactile | --no-skin] [--true-entry] \
    [--arm-lag-tau 0.3 --latency-ms 100]   # 実機の腕の遅れ(約 0.4 s)を再現
```

### 2026-12-09:腕の遅れ入りで学習した版(tall_lag / handle3)

新しい版は meta が変わった:`real_obs`(腕トルクと皮膚を観測から外し、`arm_cmd` = 指令 − 実測を追加)、
`lib_file`(開始高さ 8〜15 cm の把持ライブラリ)、`table_height`、`wrist.cmd_delay_s`(学習時の腕の指令遅れ)、
handle3 は `hold_time` 0.3 s と `hold_grip: lib`(開始 0.3 s は包丁を固定したまま指をライブラリの握りに閉じ直し、
方策の指の出力は使わない)。ランナーの対応:

- 制御器が `cmd_mode`(`cmd_delay_s` あり)のときは、IK の起点の差し替えをランナーでしない(制御器が自分の
  `q_cmd` から進める)。速度制限後の指令を制御器の `q_cmd` に書き戻す(方策の `arm_cmd` 観測が送った値と一致する)。
- `hold_time` の間は指を握りの目標に保つ。握りの目標(`grasp` サービス)は `hold_grip: lib` ならライブラリの指の角度。
- まな板の高さは `table_height`、ライブラリは `lib_file`。`plan` は開始時の刃とまな板の距離(`edge_clearance_m`)も返す
  (エントリ 660 で 10.4 cm、まな板 0.72 m なら lift −0.144)。
- 遅れを前提に動く方策なので、安全停止の閾値を決め直した:水平差 9 cm、指令と実測の差 0.50 rad、IK の起点を実測に戻す
  0.55 rad、指令の速度上限 2.5 rad/s(1.2 だと 20〜27% のステップで指令を削っていた)。実測速度の停止 1.8 rad/s、
  作業範囲の箱、刃先とまな板は据え置き。

ループバック(100 Hz、握り方はライブラリから推定、食材推定の誤差あり、安全停止あり、24 エピソード、指の遅れ 10 ms):

| 方策 | 腕の遅れ | 切断成功 | 落とす | 厚さ誤差 平均 / p90 |
| --- | --- | --- | --- | --- |
| tall_lag | むだ時間 0.4 s | 96% | 0% | 5.8 / 8.7 mm |
| tall_lag | 一次遅れ 0.3 s + 0.1 s | 83% | 0% | 5.7 / 12.5 mm |
| handle3、柄は模擬包丁と同じ | むだ時間 0.4 s | 96% | 0% | 3.9 / 7.5 mm |
| handle3、柄ランダム | むだ時間 0.4 s | 92% | 4% | 6.4 / 15.7 mm |
| 3000 版(比較) | 一次遅れ 0.3 s + 0.1 s | 62% | 0% | 11.4 / 22.0 mm |

学習側の sim2sim(tall_lag)はこの PC で 98% / 3.7 mm。ループバックで落ちていたのは、(1) 遅れなしの分布で決めた
安全停止、(2) ループバックが指の指令にも腕と同じ遅れをかけていた(handle3 は 0.3 s で握り直す前提なので包丁を
落とした。実機の指に腕のような遅れはない)。どちらも直した。

### 2026-11-29 夜:3000 イテレーション版、実機想定

条件は実機に合わせた:計測・指令 100 Hz(実機の `/joint_states`)、把持はライブラリから選択、
腕トルクはモデルの重力トルク、皮膚なし、食材推定の誤差あり、24 エピソード。

| 条件 | 切断成功 | 厚さ誤差 平均 / p90 |
| --- | --- | --- |
| 遅れなし、旧閾値 | 79% | 15.8 / 27.8 mm |
| 腕の遅れ 0.4 s、旧閾値 | 12%(安全停止 15 回) | — |
| 腕の遅れ 0.4 s、1500 版、旧閾値 | 4% | — |
| 腕の遅れ 0.4 s、安全停止なし | 75% | 8.7 / 17.5 mm |
| 同、IK の起点を実測にする(修正前) | 29% | 6.5 / 14.0 mm |
| 同、皮膚あり | 88% | 10.7 / 17.7 mm |
| 腕の遅れ 0.13 s、安全停止なし | 62% | 15.6 / 27.5 mm |
| **腕の遅れ 0.4 s、新閾値**(乱数 2 通り) | **62% / 83%** | 15.1 / 29.0、9.1 / 17.6 mm |
| 腕の遅れ 0.4 s、新閾値、皮膚あり | 71% | 10.2 / 19.3 mm |
| 遅れなし、新閾値 | 92% | 13.0 / 19.4 mm |

- 腕の遅れが入ると、遅れなしの分布で決めた閾値では正常な動作で止まっていた。遅れ込みの正常時分布
  (下向き差 最悪 −7.0 cm、指令と実測の差 最大 0.31 rad、横変位 4.1 cm、推定刃先のまな板下 2.5 cm、
  実測関節速度 0.6 rad/s)から閾値を決め直し、新閾値で 96 エピソード回して安全停止による誤停止は 0。
- IK の起点を前回の指令にする修正は必須(実測起点だと 29%)。指令速度の上限 1.2 rad/s は成功率に影響しなかった。
- 実機想定の見込み:切断成功 70% 前後、厚さ誤差 1〜1.5 cm。sim2sim(99%、3.4 mm)との差は、腕の遅れ、
  皮膚なし、腕トルクの代用による。学習側で腕の指令遅れ 0.3〜0.5 s、皮膚なし、腕トルクなし(または
  摩擦込みのノイズ)で学習すれば縮まるはず。

### 2026-11-29 昼:1500 イテレーション版(参考)


sim を実機役にし、runner と同じ UDP 経路で回した結果(24 エピソードずつ、安全停止なし、
食材推定に学習と同じ誤差あり)。腕の遅れなし。

| 条件 | 切断成功 | 厚さ誤差 平均 / p90 |
| --- | --- | --- |
| A 計測・指令 500 Hz、遅延 6 ms、正しい把持、実トルク(sim2sim 相当) | 96% | 5.1 / 8.4 mm |
| B 100 Hz、遅延 10 ms | 83% | 6.0 / 12.1 mm |
| E 200 Hz、遅延 10 ms | 96% | 5.0 / 10.5 mm |
| F 100 Hz、遅延 5 ms | 88% | 3.8 / 7.0 mm |
| C B + 把持 H を食材位置からライブラリで選ぶ(実機と同じ) | 75% | 5.5 / 10.9 mm |
| D B + 腕トルクをモデルの重力トルクで代用 | 75%(落下 4%) | 13.0 / 22.3 mm |
| G C + 皮膚なし(指先触覚のみ) | 67% | 8.0 / 15.7 mm |
| H C + 触覚なし | 75% | 8.0 / 16.1 mm |

- runner の実装は学習側と一致(A ≈ sim2sim 98%)。
- 指令周期が効く(200 Hz で回復)。ただし実機の `/joint_states` とコントローラーは 100 Hz。
- 腕トルク観測が効く。重力で代用すると厚さ誤差が 2 倍。実機の effort は摩擦で使えなかった(§4)。
- 触覚、特に皮膚が効く。このハンドで皮膚が取れない場合は、学習側で皮膚なし(または皮膚の
  ドロップアウト)の student を蒸留してもらうのがよい。

正常時(E・F・G の 72 エピソード)の安全指標の最大値:目標との水平差 3.3 cm、下向き差 3.6 cm、
上向き差 1.3 cm、刃方向変位 3.9 cm、横変位 5.0 cm、上昇 0 cm、推定刃先のまな板下 3.6 cm。
既定の閾値はいずれもこれより大きい。既定の安全停止を有効にし、実機想定(200 Hz、遅延 10 ms、
把持はライブラリから選択)で 24 エピソード回して誤停止 0、切断成功 83%、厚さ誤差 6.0 / 12.3 mm。
