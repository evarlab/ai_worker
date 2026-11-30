# AI Worker・Quest・ContactGlove ハードウェア引き継ぎ

別のagentがこの環境を調査・開発するための資料。2026-11-29作成。
対象リポジトリは作業PCの `/home/koki/ai_worker`、ブランチは
`devel/vr_contactgrove_sharpa_20261116`。
リポジトリの設定とこれまでの作業記録を整理したもので、作成時点で実機へ接続・動作確認はしていない。
以下のIP・パスはこの設置環境の値。通電状態、設置位置、接続機種、実行中プロセスは作業前に確認する。

## 機材と担当する情報

| 機材 | 用途・構成 |
| --- | --- |
| ROBOTIS AI Worker FFW-SG2 follower | 移動台車、lift、頭部、左右7軸アーム。元のグリッパーをSharpaハンドへ置換 |
| Sharpa Wave 左右ハンド | 各22関節。A v2アダプター、モデル上の左右取り付け回転は各0度。専用Ethernet接続 |
| ContactGlove 3 Pro 左右 | 人の指の角度を取得。DivingStationの接続・校正を経由してROSブリッジまたはSDKから受信 |
| Meta Quest 3 | 頭部・コントローラー姿勢と、人間実演収集用の外向きカメラ画像を取得する構成 |
| Meta Quest Pro | 過去の追跡・収集でも使用。Quest 3用の外向きカメラ収集経路をそのまま利用できる前提にしない |
| Quest左右コントローラー | グローブを付けた手の甲に取り付け、腕の位置・向きの入力として使用。現在接続中のコントローラー機種は実機で確認 |
| USB 3連フットペダル | 作業PCに接続。実測のキー割当は左A・中央B・右C。実機操作用と人間収集用で動作が異なる |
| 頭部カメラ | ZED Miniを利用したArUco観測経路あり。通常のテレオペ起動ではカメラ起動を省略 |
| 机・紙のArUcoボード | 天面700mmの机。A4用紙に50mm角のマーカー9枚。詳細は下記 |

Questの画像は人間側の画像、ZEDの画像はロボット側の画像。両者のカメラ座標・外部校正は別物。
ハードウェア情報の参照元は [Sharpaドライバ](ffw_sharpa_hardware/README.md)、
[グローブ導入](ffw_teleop/CONTACTGLOVE_SHARPA.md)、
[人間実演収集](HUMAN_DEMONSTRATIONS.md)。

## PC・実機・通信

| 項目 | この環境の構成 |
| --- | --- |
| 作業PC | `/home/koki/ai_worker`。ROS 2 Jazzy。DivingStation、グローブ入力、操作スクリプトを実行 |
| 実機SSH | `robotis@ffw-snpr48a1130.local`。有線側の実機IPは `192.168.6.2` |
| SSH共有ソケット | `/tmp/contactglove-aiworker-ssh`。スクリプトでは `AI_WORKER_SSH_HOST` / `AI_WORKER_SSH_SOCKET` で変更可能 |
| 本体・腕IK | 実機の `ai_worker` コンテナ。ベース `/root/ros2_ws/install`、追加overlay `/workspace/contactgrove_sharpa/install` |
| Quest用VRサーバー | 実機の `robotis-applications` コンテナ。overlay `/workspace/sharpa_vr/install` |
| 実機ROS domain | `0`。モデルプレビューは `98`。混在させない |
| 左右ハンド | 工場既定IPは左 `192.168.10.10`、右 `192.168.10.20`。シリアル指定時はIPより優先 |
| ハンド側ホスト | 実機ホストのUSB Ethernetアダプター経由で `192.168.10.240/24`。2アダプターのブリッジ設定あり |
| DivingStation SDK | 既定ホスト受信UDP `25791`、グローブ受信クライアントの設定例はUDP `25792` |
| 実機テレオペのQuestページ | `https://192.168.6.2:8012?ws=wss://192.168.6.2:8012` |
| 人間実演収集のQuestページ | PCのHTTPSポート `8444` をADB reverse。URLは起動時表示のtoken付き `https://localhost:8444/` |

パスワード、機器シリアル、グローブID、ブラウザtokenはこの資料には記載しない。
手元の設定や起動時表示から確認し、別agentへの共有でも認証情報をコピーしない。
USBデバッグの初回許可、ブラウザの証明書・カメラ許可、Enter VR / Enter XRはQuest内での操作が必要。
ADB実体はこのPCでは `/home/koki/.local/share/ai_worker/android/platform-tools/adb`。

ハンド用ネットワーク設定は実機ホスト上で行う。
`ffw_sharpa_hardware/scripts/hand_network.sh` は引数なしで計画表示、`--apply` は設定変更。
既存ルート・接続を確認せず再設定しない。ネットワークインターフェース名は固定とみなさない。

## データと指令の経路

- 腕：Quest Browser / WebXR → Vuer → VR座標補正 → 腕IK → `arm_l_controller` / `arm_r_controller`。
- 指：ContactGlove → DivingStation → ROSブリッジまたはSDK → `contactglove_sharpa` → `hand_l_controller` / `hand_r_controller`。
- 実測：本体と左右ハンドを同じcontroller managerで管理し、`/joint_states` に集約。機器状態は `/diagnostics`。
- 人間実演のみ：QuestとContactGlove → PCの収集サーバー → 画像・追跡・指・ArUco・時刻を保存。ロボットへの出力とは独立。

| インターフェース | 内容 |
| --- | --- |
| `/arm_l_controller/joint_trajectory`、`/arm_r_controller/joint_trajectory` | 腕の実機指令。関節名 `arm_l_joint1..7` / `arm_r_joint1..7` |
| `/hand_l_controller/joint_trajectory`、`/hand_r_controller/joint_trajectory` | ハンドの実機指令。関節名は `left_...` / `right_...` |
| `/head_controller/joint_trajectory`、`/lift_controller/joint_trajectory` | 頭部・liftの実機指令 |
| `/<controller>/follow_joint_trajectory` | 対応する軌道Action。部分関節指令を許容 |
| `/joint_states` | 位置rad（回転関節）、速度rad/s、ハンドeffortはSDKトルク。liftは並進m |
| `/diagnostics` | `sharpa_wave: left hand` / `sharpa_wave: right hand` の機器コード、enabled/holding、実測更新など |
| `/contactglove_sharpa/status` | Trigger。開始可能か、追従中か、待機理由・指目標・実測値を確認 |
| `/contactglove_sharpa/enable` | SetBool。指の追従を明示的に有効／無効化。`true`は動作を開始し得る |

Sharpaの22関節すべてをグローブが直接操作するわけではない。
現行変換は屈曲15関節、`include_abduction` 有効時はMCP横方向5関節を追加。
親指CMC横方向と小指CMCはこの変換では保持する。
グローブ入力は度、変換後の指関節角はrad。
詳細な対応は [contactglove_mapping.py](ffw_teleop/ffw_teleop/contactglove_mapping.py)。

## 起動・停止と物理動作

詳しい手順は [OPERATION_SHARPA_VR.md](ffw_teleop/OPERATION_SHARPA_VR.md)。
包丁切断ポリシー(学習済み student)の実機投入は [KNIFE_HANDOFF.md](KNIFE_HANDOFF.md) と
[KNIFE_POLICY.md](ffw_teleop/KNIFE_POLICY.md)。
通常はPCから `./teleop_terminal.sh` で10分割Terminatorを開く。
画面を開くだけでは起動せず、各ペインのEnterで実行する。

| 番号 | 用途・注意 |
| --- | --- |
| 1 | DivingStation。左右グローブを接続・校正 |
| 2 | 本体bringup。`init_position:=false` だが `startup_head_down:=true` のため頭だけ正面・下30度へ動く |
| 3 | VuerとQuestページ接続補助 |
| 4 | グローブROS入力 |
| 5 | 腕IK |
| 6 | VR校正／モデルプレビュー。実機開始前にプレビューを終了 |
| 7 | 実機の開始・再開。両腕を登録済み待機姿勢へ動かしてから基準登録・追従を開始 |
| 8 | `./stop_teleop.sh`。腕・指の追従停止。可能なら実測姿勢を保持。電源断ではない |
| 9 | 実機ペダル。左＝開始／停止、中央＝rosbag記録切替、右＝初期姿勢への移動 |
| 10 | lift手動上下。上下キーで1cm刻み、Spaceで保持 |

裸の本体launchは `init_position:=true` が既定で、腕・頭・liftなどの移動と手の開放を伴う。
調査のために引数なしで起動しない。本体・IK・ハンド操作プログラムの二重起動も避ける。
liftは自動協調制御をせず、人が調整して固定する運用。

現在の待機姿勢設定は [teleop_start_pose.json](ffw_teleop/config/teleop_start_pose.json)。
lift基準は約 `-0.20076 m`、許容差 `0.01 m`。
両手は概ね前方350mm・左右±280mm・高さ1050mm、手のひら下向き・指先前向き。
7番／左ペダルは単なる通信開始ではなく、この待機姿勢への物理移動も含む。
移動は最低5秒・最大0.1rad/sで、関節差に応じて延長する。
これは特定の机・設置条件で作った姿勢であり、任意の周囲環境で衝突しない保証ではない。

人間実演だけなら `./human_demo_terminal.sh` を使用する。
このモードのペダルは左＝頭基準設定・追跡切替、中央＝記録開始／成功保存、右＝失敗保存。
実機用と収集用のペダルプロセスは排他使用。実機移動の意味を取り違えない。

## ArUcoと座標校正

- 辞書 `DICT_4X4_50`、ID `0..8` を3×3配置。黒い正方形の一辺50mm。
- 原点はID4中心、+Xは紙の右、+Yは紙の上、+Zは紙の表から外向き。
- 中心間隔は横60mm・縦70mm。印刷は拡大縮小なしで、黒枠の実寸を確認する。
- 印刷用 [PDF](artifacts/aruco/aruco_A4_3x3_50mm_DICT_4X4_50.pdf)、[SVG](artifacts/aruco/aruco_A4_3x3_50mm_DICT_4X4_50.svg)。
- 机天面700mm、紙上面のモデル値700.5mm。simの机・紙の位置は実測した実機の机位置ではない。
- 配置定義は [human_demo_workspace.json](ffw_teleop/config/human_demo_workspace.json)。リポジトリ内の実機ボード変換は未校正の雛形。

実機の頭部カメラ観測は `./observe_robot_board.sh`。
既定画像は `/zed/zed_node/rgb/image_rect_color`、内部情報は `/zed/zed_node/rgb/camera_info`。
カメラは別途起動が必要で、この観測スクリプト自体はモータ指令を出さない。
実測関節とlive URDFからカメラ姿勢を求め、3枚以上の既知マーカー・20フレームの安定性などを確認する。
カメラ外部姿勢は名目URDFに基づき、独立に測定済みとみなさない。

コントローラーは手の甲にあるため、追跡原点と実際の手首・指先は一致しない。
取り付け補正、VR移動軸の校正、頭基準、カメラ外部校正、ボード原点、指関節の校正は分けて扱う。
Questセッションやreference spaceが変わったら古いボード変換をそのまま適用しない。
人間側の画像・ArUcoは通常のWebページで確認できる。パススルー空間への正確な重畳表示が完成している前提にしない。

## 手元にしかない設定・ログ

| パス（PC） | 内容 |
| --- | --- |
| `~/.config/ai_worker/contactglove_sharpa.yaml` | グローブID、指の倍率・オフセット、制限など。この設置の実設定 |
| `~/.config/ai_worker/vr_motion_calibration.yaml` | VRの移動軸などの校正 |
| `~/.config/ai_worker/vr_mount_calibration.yaml` | テレオペ側の取り付け補正。実際に指定されたファイルは起動引数も確認 |
| `~/.config/ai_worker/human-demo/calibration.json` | 人間収集の取り付け補正・カメラ／ボード校正 |
| `~/.config/systemd/user/contactglove-sharpa.service` | PCのグローブ変換サービス。起動元スクリプト・プロファイルを確認 |
| `~/.local/state/ai_worker/terminal/` | 分割端末のログ |
| `~/.local/state/ai_worker/calibration/` | 校正ログ |
| `~/human_demos/` | 実演データ。画像・追跡・時刻など。Gitには含めない |

実機コンテナ内の `~/.local/state/ai_worker/teleop/` にもVR・腕指令のログがある。
ホームやPython環境はPC・実機ホスト・各コンテナで別物。
実機の `/usr/bin/python3` と `/opt/venv` は依存関係が異なるため、スクリプトの実行環境を確認する。
作業時にはPCと実機の壁時計に約3日のずれがあった。現在のずれは未確認。
端末ログの時刻だけで照合せず、記録された送信元時刻・受信時刻・単調時計を区別する。

## 既知の問題と調査の順序

1. **腕が動かない**：Questの入力がコントローラーか確認する。ハンドトラッキングへ自動で切り替わり、ボタン入力があっても有効なコントローラー姿勢が来ない事例があった。コントローラーを起こし、必要なら手のトラッキングを一時的にオフにする。入力の新しさ・位置変化を確認してから再開する。
2. **指が動かない**：`/diagnostics` の `holding:`、機器コード、実測更新、コントローラー購読、グローブID・追跡状態を確認。controllerがactiveという表示だけでは動作正常を示さない。
3. **ハンドのエラー**：現在の機器異常を解消してから復旧する。7番は条件を満たす過去のトルク／関節上限・実測断のholdに限り一度だけ復旧する。保護を外したり、再有効化を無限に繰り返したりしない。
4. **`Failed to set value for joint ...`**：非同期ハードウェアの競合で出ることもあるが、その文字列だけで無害と判断しない。機器診断・指令・実測が揃っているか確認する。
5. **手が交差する／机に沈む**：左右・軸・取り付け・lift・ロボットモデルを確認。外部MuJoCoモデルとlive URDFにはルート高さ150mm・胴体X25.4mmなどの差があり、単に手の高さを足し引きして隠さない。
6. **ArUcoの高さが合わない**：印刷実寸、カメラ内部情報と画像解像度、外部姿勢、近接時刻の関節値、ボードの向き・鮮度を確認。机700mmを根拠に未知の座標変換を確定しない。

Sharpa PilotとROSによる同時操作は禁止。Pilotを使う場合は先に追従・本体bringupを停止する。
実機workspaceのSDKは5.0.11、PCのPilot 2.1.0に付属するSDKは5.1.0として記録されている。
Pilotの接続・制御モード選択はモータを有効にする場合がある。単なる閲覧だと決めつけない。
詳細は [SharpaドライバのPilot・復旧手順](ffw_sharpa_hardware/README.md#faults-and-recovery)。

新しいagentはまず、この資料と参照先・実際のプロセス・診断を照合する。
調査だけならtopic/service一覧や診断・実測値の読み取りから始め、起動・復旧・軌道送信を接続確認の代用にしない。
