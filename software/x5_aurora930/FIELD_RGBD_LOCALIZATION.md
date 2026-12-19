# Aurora 930 RGBD 场地定位

场地采用规则图的左下角为原点，x 向右、y 向上、z 离地向上。yaw 为 RGB 相机光轴在地面的投影相对场地 +x 的逆时针角度。新入口直接使用原始 Depth 点拟合墙面，原来的 RGB 人工选边工具保留作对照。

## 规则与地图基准

[命题与运行第 15–17 页及图 6–8](<../../资料/比赛规则/命题与运行(1).pdf>)规定场地名义尺寸为 3000 × 3000 mm，以现场提供为准。四周外圈围栏厚度小于 20 mm、高度小于 100 mm。规则没有规定 60 mm 外墙，`--wall-height-mm` 填台架或实场实测值。60 mm 是旧回放样例。地图以四面可见的内侧墙面为界，若实际两向净距和名义值不同，填 `--inner-size-mm X Y`。

| 图 6 出发区 | 相邻外墙 |
| --- | --- |
| 1 左上 | `x_min`、`y_max` |
| 2 右上 | `x_max`、`y_max` |
| 3 左下 | `x_min`、`y_min` |
| 4 右下 | `x_max`、`y_min` |

紫色安全区围栏的截面为直角三角形。它和安全区中间隔板、300 × 60 × 10 mm 减速带属于内场结构，台架选墙时不要为它们分配外墙编号。规则另规定参赛车出发时整车高度不超过 200 mm。台架相机可按试验架实测高度设置。

## 独立功能验证

本轮验证相机能否稳定测出低墙的垂距和方向，以及能否据此恢复已知墙角下的相机位姿。相机固定在台架上，用电脑录制和回放。所有结果只作功能评估。

把配对的深度 Z 用标定参数反投影为点云。估计地面后，从剩余点里拟合可见竖直墙面，在地平面上计算相机到墙的垂距和墙方向。深度图里的 Z 是沿相机光轴的坐标，斜拍时应使用拟合后的墙面垂距。当前实测目标为 15 mm；同高内侧隔板也可能通过高度筛选，须结合视野和实物确定墙编号。以墙的可见内侧面作为量尺基准。

| 观测 | 能从当前画面确定什么 |
| --- | --- |
| 两面已知编号的相邻外墙 | 两个平面坐标及航向角。 |
| 一面已知编号的外墙 | 垂直该墙的坐标，墙线足够清楚时也能确定航向。沿墙位置不可观测。 |
| 两面平行外墙 | 仍只有一个方向的位置约束。 |
| 墙编号不确定，或深度不足 | 记录有效墙距或拒绝原因，完整场地位姿标为无效。 |

正方形场地的四个角可以有相同的局部几何。台架验证时记录并人工指定测试墙角。若对着坐标为 `x=0` 的已知墙测到 0.80 m 垂距，则可确定相机的 `x=0.80 m`，沿墙的 `y` 仍无约束。

### 深度定位回放

在项目根目录运行以下示例。先输出墙距和编号，再按叠图中的 `#0`、`#1` 与已知外墙一一对应。编号只在该帧内有效。添加 `--wall x_max=0` 可解一个轴，添加第二个相邻墙的编号可解完整平面位姿。每次使用新的输出目录。

```powershell
$sample = 'runs/rescue_eval/aurora_wall_height_dec03'
.venv-vision\Scripts\python.exe software/x5/run_field_depth_localization.py `
  --depth "$sample/synthetic_depth.png" --rgb "$sample/synthetic_rgb.png" `
  --calibration "$sample/synthetic_calibration.json" `
  --wall x_max=0 --output runs/rescue_eval/field_depth_single_trial
```

实拍 Scope 录像改用 `--scope-session "C:/path/to/session" --frame 123` 代替 `--depth` 和 `--rgb`，提供该场次的标定文件、`--camera-height-mm` 和 `--wall-height-mm`。直接读取深度文件时，`--rgb` 可省略，提供同帧 RGB 才会输出编号叠图。

`depth_localization.json` 中 `walls` 保存每条候选的垂距、相机坐标系内朝向、实测支撑长度和点云残差。没有可靠墙面或关联不合几何时，`field_pose.status` 为 `unavailable`。未指定墙编号但有有效墙距时为 `unassigned`。只确定一个轴时为 `partial`，另一轴为 `null`。完整解为 `full`。可疑的内场结构仍可能形成候选，请在编号前看叠图确认是外墙。

### 用已知的大致位姿辅助关联

台架有独立测得的大致相机位置和朝向时，可以用 `--prior X_M Y_M YAW_DEG` 代替人工 `--wall`。示例中的先验故意比合成真值偏约 30–40 mm 和 5°。

```powershell
$sample = 'runs/rescue_eval/field_depth_20261210/corner_fixture'
.venv-vision\Scripts\python.exe software/x5/run_field_depth_localization.py `
  --depth "$sample/depth.png" --calibration "$sample/calibration.json" `
  --camera-height-mm 170 --wall-height-mm 75 --prior 2.39 0.53 -40 `
  --output runs/rescue_eval/field_depth_prior_trial
```

默认先验筛选范围为距墙差 120 mm、方向差 12°，仅作为离线试验初值。候选还要在地图墙段范围内。若多个片段都落在同一个实测墙面上，选最长的实测片段作该轴观测。若候选属于不同墙面，该侧不更新坐标。JSON 的 `association` 记录各侧候选、同平面片段和未消除的歧义。正方形场地会有旋转对称，先验必须来自独立可确认的站位。只有一条与先验一致的同高内隔板时，也可能与外墙难以区分。

### 可重复的合成回放

```powershell
.venv-vision\Scripts\python.exe software/x5/benchmark_field_depth_localization.py `
  --repeats 15 --output runs/rescue_eval/field_depth_bench.json
```

覆盖四个墙角、不同墙高、斜视单墙、远处低墙、局部遮挡、自定义内距、近似并行隔板、错误先验、空深度和俯仰越界。报告逐帧保存用于评分的已知墙编号和用带偏差先验得到的结果。可改 `--seed` 换一批深度噪声和点丢失。此回放用于检查算法和拒绝行为，误差统计不能作为实机精度。

### 验证顺序

1. **合成回放核对尺度。** 已用仓库的 `synthetic_rgb.png`、`synthetic_depth.png` 和对应合成标定检查自动墙面检测。合成墙距为 1.350 m，用合成深度点拟合得到的地面线段复算垂距约为 1.350 m。这个结果用于核对数据链和距离计算。
2. **台架测单墙。** 在有设备时，先确认 RGB 与深度配对、标定、单位及近端盲区。相机固定在支架上，在 0.5、1、1.5、2 m 等实测垂距下分别拍正视和斜视，记录垂距偏差、绝对误差 P95 和有效帧比例。以实测 15 mm 外墙为正例，另留旧 60 mm 样例作历史算法对照，再补拍坡道、物块遮挡和看不见墙的反例。
3. **台架测已知墙角。** 人工指定两面相邻墙，在三个以上量好的位置和不同朝向取样。对比相机的 `x、y、yaw` 与量尺和台架角度，分别记录偏差、无解和明显错误。手工选边入口可先用作对照，它通过 RGB 边线与已知高度平面相交来推算距离，和点云拟合墙面的测距是两条可对比的链路。
4. **单列拒绝工况。** 只见一面墙、墙编号不明确、反光或远处深度缺失时，检查程序是否只报告当前实际可观测的量。旧实拍虽然能按序号和时间戳配对，目前本地只找到标定模板和合成标定。量化实机误差需录制模式对应的实际标定。

旧实拍可优先回放 Scope 场次 `20261124_214921` 的帧 3418、`20261124_205925` 的帧 8226，以及 `20261128_215023` 的帧 366。三帧已核对为 640 × 400 的原始 `uint16` 深度，配对 RGB 与 [围墙样本清单](../../dataset/field_wall/review_v1/manifest.json)中的原图一致。先用实际标定判断可用墙距。旧录制缺少对应量尺记录时，误差仍需另拍已知站位来评估。

### 固定机位多帧验收

每个已知站位单独录一段 Scope 连续帧，保留原始 `Rgb`、`Depth` 目录、实测相机光心高度、可见外墙高度及两向墙内侧净距。先验填大致站位和朝向。可选的 `--truth` 只用于误差计算，位置由卷尺等独立测量得出，航向用带角度刻度的台架或两点定线记录。

```powershell
$sample = 'runs/rescue_eval/field_depth_20261210/fixed_session_bench'
.venv-vision\Scripts\python.exe software/x5/evaluate_field_depth_session.py `
  --scope-session "$sample/Scope" --frames 101 108 `
  --calibration "$sample/calibration.json" --camera-height-mm 170 --wall-height-mm 75 `
  --prior 2.38 0.53 -40 --truth 2.36 0.57 -45 `
  --output runs/rescue_eval/field_depth_session_trial.json
```

示例输入是合成录制。替换成实际场次时填实测参数，必要时追加 `--inner-size-mm X Y`。报告分开记录未配对、无有效观测、错误深度格式、单轴和完整位姿。有效率按请求的全部帧计，跳变统计只比较相邻且均有该项的帧，不跨缺帧接线。报告记录每轴和每侧墙的中位数、P95、最大跳值与帧号。没有真值时仍可看稳定性和有效率。

8 帧合成录制验证了这一流程。程序区分了 4 帧完整位姿、1 帧单轴、1 帧错时间戳、1 帧全零和 1 帧错误位深。人为加入的约 80 mm 偏移落在报告标出的第 106 帧。

## 现场输入

1. 用卷尺测 RGB 光心到地面的高度，默认 0.300 m。场地边长默认 3.0 m，沿可见围栏内侧面量两侧之间的净距。如果 3 m 指外缘尺寸，填实测净距。选择外侧围栏的底边时可忽略高度误差，选择靠场内面的顶边时，用实测围栏高度，默认 0.060 m。内场安全区围栏、隔板和装饰线不参与解算。
2. 查清帧的光学坐标系和标定。以 [标定模板](config/aurora930_field_calibration_template.json) 为结构，另存实际标定文件。对当前采集模式填写 RGB 和 Depth 各自的分辨率、内参、OpenCV 针孔畸变参数，以及从 Depth 到 RGB 的刚体变换 p_rgb = R × p_depth + t。t 使用米。厂商 SDK 的 GetCameraParameters 可读取相机内外参，其平移字段为 mm，必须核实外参方向和采集模式再填写。只有确认深度已重投影到 RGB 光学坐标系、深度 Z 也在该坐标系表达时，两套内参才相同，外参才能用单位矩阵和零平移。同尺寸和同时间戳只证明可配对。
3. 用固定好高度的相机对一个已知的场地角，拍到两条相邻的外边界和一片平整地面。用 DeptrumScope 存一小段，从 Save_Data 中取该场次目录。工具用同一个序号及导出时间戳配对 Rgb 和 Depth，忽略伪彩色 ColorDepth 图。
4. 在工具窗里分别点两条外边界的可见线段，每条两个端点，尽量拉开间距。两条边可以选择同高或不同高。若选顶边，须选围栏内侧面的顶边，确保其平面位置与设定边界一致。不会从内场隔板自动推断外边界。四边编号由已知出发区或其他视觉地标提供。只见一边、分不清是哪一角、有明显遮挡或出画时，应等待下一组视野。

## 在电脑上回放

在项目根目录的 PowerShell 中运行。替换示例目录、帧号和边编号。下列示例是场地图的右下角，相邻边分别为 x_max、y_min。

```powershell
.venv-vision\Scripts\python.exe software/x5/run_field_rgbd_pose.py --scope-session "C:/path/to/Scope/session" --frame 123 --calibration "C:/path/to/aurora-calibration.json" --select x_max y_min --levels bottom bottom --output runs/rescue_eval/field_pose_01
```

选择完成按 Enter，右键撤销或 Esc 退出。选点后的 edges.json 可以用 --edges 重放结果。使用板上另行保存、确认同步的无框 RGB 和 Depth 时，可用 --rgb 和 --depth 替代 --scope-session、--frame。默认拟合使用深度图下部区域。近处有挡板、赛道坡道或大片无效深度时，用 --floor-roi X0 Y0 X1 Y1 指定实际深度图中一块足够大的裸露平地。

pose.json 中 valid 为 true 时，camera_xyz_m 是相机位置，rotation_field_from_rgb 可变换其他相机坐标点。measured_rgb_height_m、残差和两边航向差用于排查误差。相机高度在安装后视为固定，深度估计值用于筛掉与安装高度不符的平面。只见平地可获得相机俯仰与横滚参考，缺少已识别的两条相邻边时无法仅靠该方法得到 x、y、yaw。程序对这些情况返回 valid=false。

## 验收和接入

已有 DeptrumScope 场次确认 RGB 与 640×400 uint16 深度 PNG 能按序号和时间戳配对。合成测试覆盖两条边高度不同、RGB 与深度相机有非零外参、地面有杂点，以及无有效深度或可观测性不足时不给坐标。实地精度需用经过标定的相机，在至少三个测过的已知点和不同朝向上比较 x、y、yaw，记录失败率和误差。另测一组只见单边的画面，确认给出无效。

当前为单帧人工选边的定位入口。自动使用时，在进入起始区设定对应角，再用可识别地标或可靠边线跟踪更新边编号，与编码器或 IMU 融合。车辆中心坐标需要测量 RGB 光心与底盘 base_link 的固定变换。现有 X5 视觉入口只启用 RGB，后续须接入 SDK 的同步深度并进行相机与底盘实测。
