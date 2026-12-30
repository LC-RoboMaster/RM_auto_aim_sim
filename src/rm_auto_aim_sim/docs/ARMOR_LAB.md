# RMUC 场地与旋转装甲靶标（v0.2）

默认启动的是带真实装甲板外观的轻量调试场景。RMUC 场地使用上游
`ling37luo/rmuc2026-mujoco` 本地生成的场地包；导入后通过生成的配置启动，
原来调试场景的地板、墙和障碍物不会混入 RMUC 场地。

![实验面板](images/lab_ui.png)

## 1. 使用已有 RMUC 场地包

在 MuJoCo 3.3.7 的 Conda 环境中安装上游的运行包。此版本按上游提交
`3db8efe6ebd478c1a6da42aaa4e2323c26129b8a` 的接口实现并测试：

```bash
conda activate mujoco
python -m pip install -e /path/to/rmuc2026-mujoco
cd /path/to/RM_auto_aim_sim
python src/rm_auto_aim_sim/scripts/import_rmuc_field.py \
  /path/to/local-rmuc2026-field assets/rmuc --profile full

source /opt/ros/humble/setup.bash
bash build.sh
source install/setup.bash
ros2 launch rm_auto_aim_sim sim.launch.py \
  config:="$(pwd)/assets/rmuc/sim_rmuc.yaml"
```

`assets/rmuc` 必须是新目录；脚本不会覆盖已有导出。输出 XML 引用原场地包
中的绝对资产路径，因而**不要删除或移动原场地包**。移动后重新导入至新目录。
只加载场地不需要安装 CAD 转换工具；已有包也无需重新下载官方 STEP。

没有场地包时，先按上游 README 执行 `rmuc2026-field setup`（约 1.25 GB 官方
STEP 下载，转换需额外磁盘空间），再执行上述导入。官方源文件和派生场地资产
按上游要求保持本地使用，不进入本仓库。`full` 保留 CAD 视觉和碰撞；
`collision_only` 仅用于调试物理，不适合视觉算法识别。

导入脚本调用上游 `FieldAsset.open(..., verify=True)` 和 `load_model`，记录原
manifest 的哈希，再导出 `.xml.heights` 浮点边车文件。C++ 在编译场景后注入原
高度样本，避免仅加载 XML 时使用 PNG 量化碰撞高度。不要单独复制 `field.xml`
而遗漏 `.heights`。`source.json` 保存来源与导出哈希，便于追溯。

场地坐标完全沿用上游，Z 向上；云台仍是可平移的测试夹具，不是底盘动力学。
目标默认中心为 `(5,0,0)`，云台默认为 `(-5,0,0.65)`。应按照实际地形在目标 UI
调整 XYZ/h1/h2，用 WASD/QE 调整云台，避免放进建筑或地下。上游碰撞主要是单值
heightfield：遮挡用 CAD 外观，跨层、桥下、悬挑结构的子弹碰撞不能据此认定准确；
可在上游增加其支持的墙面碰撞后再导入。当前不提供官方全场碰撞精度的保证。

## 2. 四块装甲板

此版使用上传模型中的小装甲板、灯条和数字 2 贴图；网格保持原尺寸。
四块板以 0/90/180/270 度排列，朝向环外。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `armor_x/y/z` | 5 / 0 / 0 m | 旋转轴在世界中的位置 |
| `armor_r1` | 0.6 m | 0、2 号板中心到旋转轴的水平距离 |
| `armor_r2` | 0.6 m | 1、3 号板中心到旋转轴的水平距离 |
| `armor_h1` | 0.8 m | 0、2 号板中心相对轴原点的高度 |
| `armor_h2` | 0.8 m | 1、3 号板中心相对轴原点的高度 |
| `armor_tilt_deg` | 15° | 板面外法线向天空抬高的角度 |
| `armor_angular_speed` | 0 rad/s | 有符号速度：+ 为从 +Z 往下看的逆时针 |
| `armor_initial_angle` | 0 rad | 启动方位 |
| `armor_color` | red | red / blue |

板中心世界高度为 `armor_z + h1/h2`。r1≠r2 时四点形成椭圆的四个轴端点；
h1≠h2 时相邻板不等高，相对板保持等高。倾斜使用局部 -Y 旋转：
`normal = (cos(15°), 0, sin(15°))`，并随每块板的径向方位旋转。

右侧 ARMOR (4 PLATES) 面板支持直接编辑 Center XYZ、滑条调半径/高度、切换颜色、
速度和方向；Reset heading 将方位重置为零。修改立即生效，可在暂停时设置。
本版位置编辑采用坐标输入，没有额外的三轴拖动 gizmo。

旋转是理想速度伺服，子弹不会将靶标撞停。修改几何后更新子树惯性，保持场景
裁剪范围固定；命中薄盒和外观网格分别管理。命中框覆盖装甲板主体，半尺寸
`(0.012, 0.0675, 0.0625)` m，允许正背面撞击，不能把支架或场地算作装甲命中。

## 3. 统计与图表

HIT STATISTICS 中展示本统计周期的 Fired、Armor hits、Hit rate 和四板计数。
每发子弹以**首次接触**为终止判定：首先碰到板则命中，首先碰到地面/障碍物则
未命中；碰撞后停留/弹跳均不重复计数。命中率 = 命中发数 / 成功发射发数，
对象池耗尽而未射出的尝试不进入分母（单独显示 Dropped）。

Reset statistics 开始新周期，不移除在飞子弹；旧周期子弹之后撞板也不进入新
周期。场景 Reset 则清理子弹和统计、恢复目标启动参数。角度和命中率图保留
最近 300 个样本（20 Hz，约 15 秒仿真时间），Show charts 可以隐藏。命中率图
是本周期累计比例，含尚未撞到物体的已发射子弹；不是延迟结算后的最终命中率。

| ROS 话题（默认，可改 YAML） | 类型 | 含义 |
| --- | --- | --- |
| `/sim/shot_count` | std_msgs/UInt64 | 当前场景自 Reset 以来成功发射总量，保持旧接口 |
| `/sim/armor_hit_count` | std_msgs/UInt64 | 当前统计周期命中数 |
| `/sim/armor_hit_rate` | std_msgs/Float64 | 0～1 的比例 |
| `/sim/statistics` | std_msgs/String | JSON：epoch、shots、hits、hit_rate、plate_hits |
| `/sim/projectile_hit` | std_msgs/String | 兼容旧首次碰撞事件，追加 armor_hit 和 armor_index |

独立版也保留完整统计和图表；ROS2 只负责发布快照。统计重置在 UI 中完成。

## 4. 相机内参与灯光

输入与**当前分辨率**匹配的、已去畸变图像的 K：

```yaml
camera_width: 1280
camera_height: 1024
camera_use_intrinsics: true
camera_fx: 1500.0
camera_fy: 1510.0
camera_cx: 639.5
camera_cy: 511.5
```

从 OpenCV/ROS 的相机矩阵 `[fx,0,cx; 0,fy,cy; 0,0,1]` 取四个值。该例只是格式
示例，必须替换为你实际标定的数据。fx/fy 可以不同，主点可以偏心；参数改变
MuJoCo 实际视锥，RGB 与 CameraInfo 的 K/P 同步。UI CAMERA / LIGHT 中编辑
fx/fy、cx/cy 后点击 Apply intrinsics；分辨率/FPS 在 YAML 中设置后重启。

`camera_use_intrinsics: false` 用 `camera_fovy_deg` 生成居中 K。像素采用 OpenCV
零起点像素中心约定；相机光学轴 X 右、Y 下、Z 前。渲染为无畸变针孔图像，
CameraInfo D 为零；**不要将实际镜头畸变系数直接写入 CameraInfo**。本版没有
镜头畸变/曝光/光晕后处理，适合匹配真实相机去畸变后的画面。

Brightness / `lighting_brightness` 范围 0～3，缩放环境灯和相机 headlight 的
ambient/diffuse/specular，发光灯条与子弹仍保持 emission；0 可测试暗环境。
Emission 是材质自亮，不是对附近物体的光照或 bloom。远处真实尺寸的灯条在
低分辨率下可能不足一个像素，可以提高分辨率/焦距或拉近目标。

## 5. 模块与扩展

- `ArmorTarget`：四板装配、几何/颜色编辑、理想旋转伺服。
- `ProjectilePool`：对象池、首次碰撞、每发唯一命中和统计周期。
- `camera_model`：K ↔ MuJoCo 传感器视锥坐标，避免只改 CameraInfo。
- `Engine`：物理步进和状态快照、环境亮度、字段合成。
- `SensorWorker`：独立模型/数据和 GL 上下文；在物理锁内复制可变渲染数组，
  GL 渲染与数据转发在锁外。每帧复制的是位置/材质/灯光等小数组，不重载网格。
- `viewer_hooks`：原生 MuJoCo UI 控件、主题、键鼠和有界曲线；vendor 仅留钩子。
- `import_rmuc_field.py`：上游场地资产验证与本机运行配置导出。

原生左侧高级面板默认隐藏，Tab 切换左侧、Shift-Tab 切换右侧；自由相机继续使用官方交互。
下拉控件按住鼠标后移到所需选项再松开；窄窗口可在侧栏滚动查看下方统计。
场景还添加云台 pitch/yaw 的 jointpos/jointvel 传感器，曲线绘制用统一状态快照。
新增可调项统一写入 `config_fields.def`，参数命名用 snake_case，单位在此说明。
UI 修改是当前会话值，不会自动覆写 YAML。

## 6. 黑天空、黑场地与二值化灯条

仅降低 Brightness 不会改变 skybox 的颜色。新增的暗环境控制同时作用于 viewer
和 ROS RGB：

```yaml
lighting_brightness: 0.03     # 环境灯/headlight 的强度
dark_sky: true
environment_albedo: 0.0     # 0 = 场地完全黑；1 = 原始颜色
armor_light_whiteness: 0.65 # 0 = 原来的纯色灯条；1 = 白色、失去颜色区分
```

右侧 CAMERA / LIGHT 中的
Brightness、Black sky、Scene albedo、Lamp whiteness 可实时调整。
Scene albedo 缩放地板、墙、障碍和 RMUC 场地的视觉颜色及高光，不改变碰撞，
也不改变装甲/子弹材质。Black sky 关闭天空盒及地平线亮雾，不需重传天空纹理。

灯条 emission 已为 1，盲目设为大于 1 的值不等价于曝光提升。纯红和纯蓝即使
单通道值为 255，转换灰度后仍可能偏暗。Lamp whiteness 将灯条向白色混合，模拟
LED 饱和时的高亮颜色；0.65 的测试中红蓝灯条均通过灰度阈值 150，并保留大于
60 的红蓝通道差。这不是曝光/光晕的物理模型，也不能保证你的整个检测器通过。

若二值化阈值较高，可以逐步调到 0.75～0.8；偏白过多会减小颜色通道差，需要
同时观察颜色筛选阈值。若灯条只有 1～2 像素宽，应先把目标拉到云台前方 2～3 m，
再检查灯条面积、长宽比与配对间距条件，避免把几何筛选失败当成亮度问题。

![暗环境红灯条 RGB](images/dark_red.png)
![暗环境蓝灯条 RGB](images/dark_blue.png)

回归测试改用 `tests/test_config.yaml` 固定场景和参数，避免实际相机分辨率、K、
发射频率等运行设置改变物理测试假设。你的 `config/sim.yaml` 仍会在正常启动时
完整检查；相机 K 必须与该配置的分辨率相匹配。

## 7. 能量机关（POWER RUNE，5 臂，RMUC 2027 §5.6.3）

实验场 `scenes/lab.xml` 在四板/前哨站之外新增第三个靶标模块：能量机关（`scenes/rune.xml` 与
`scenes/rune_mesh/*.obj`，网格取自 Rust 模拟器 `POWER.glb` 的 FACE_1 五臂风车）。它是**独立的模块开关**
（`rune_enabled`，默认 `sim.yaml` 为 `true`、代码缺省 `false`），与 ARMOR / OUTPOST 可任意组合，运行时用
POWER RUNE 面板底部 **Enabled** 切换（取消后整机停放到场外，不可见也不可命中）。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `rune_x/y/z` | -1 / 0 / 2.6 m | 符心世界坐标；默认在云台 (-5,0,0.65) 前 4 m、高于地面 2.6 m；支架随符心移动、底座默认落地 |
| `rune_heading` | 0 rad | 符面朝向（绕世界 Z，±π）；0 = 正对初始相机（法线 −X）|
| `rune_mode` | `big` | `small` 小符（匀速 π/3、五组单靶）/ `big` 大符（激活中 `a·sin(ωt)+b`、五组双靶）|
| `rune_direction` | `random` | `cw`/`ccw`/`random`（每局随机后固定）|
| `rune_initial_angle` | 0 rad | 0 号臂初始径向角 |
| `rune_color` / `rune_light_whiteness` | `blue` / 0.06 | 队伍色与混白（与四板/前哨站同算法）|
| `rune_auto_start` / `rune_inactive_delay` | true / 1.0 s | 练习模式自动开始与未激活等待 |
| `rune_activated_hold` / `rune_failed_hold` | 6.0 s / 1.5 s | 已激活展示（0 = 规则增益 30–60 s / 小符 45 s）与失败停留 |
| `rune_wrong_hit_fails` | false | **默认 false** = Rust FUNNY 宽容：错靶/重复命中（`wrong_blade`）忽略、不失败（手动连发安全）；true = 2027 严格规则：错靶/重复命中立即失败 |
| `rune_seed` | 1 | 随机种子（0 随机）；可复现方向/靶位/a/ω |
| `rune_activation_count` | 0 | 大符累计激活次数初值 0..2（1→检测半径 105 mm，2→60 mm）；运行中由成功激活累加 |

规则要点：2.5 s 主窗口、大符 1.0 s 第二靶窗口、20 s 全局窗口（安全网）；命中反馈按 Rust 对齐：无 200 ms 黑屏、无 0.15 s 闪光，命中瞬间下一组立即点亮（小符命中臂外圈+三灯、大符命中臂仅 V 框）；错靶/重复命中默认宽容忽略，Strict rules 可切回 2027 严格失败；
`ring = clamp(11−ceil(round(radial_mm)/15),1,10)`（环 1 最外 135–150 mm、环 10 中心 0–15 mm）；
大符按平均环与命中臂数查表 5-22/5-23（攻击 150/200/300%、防御 25/50%、冷却无/2/3/5 倍、30–60 s、750 经验），
小符 45 s / 防御 25% / 额外经验上限 1200。**面板与 Gimbal 可见性（2026-12 跟进版）**：POWER RUNE 面板已上移到右侧栏第 1 个 section（AUTO AIM LAB 正下方；
ARMOR→2、OUTPOST→3、CAMERA/LIGHT→4、STATS→5、PERFORMANCE→6），启动即可见；共 17 项，新增
`Distance/Lateral/Height [m]` 三个相对云台底座的位置滑条（Height 可降到 1.5–1.8 让符进入平视画面）与
`Aim at rune` 按钮（`Engine::AimGimbalAt`，约 0.1 s 把云台抬到实测 pitch **0.381327 rad = 21.85°**、yaw 0.0；MANUAL/AUTO 均可用，
AUTO 下会清空旧的 ROS 角度锁存命令）。初版暗天空下机构材质 0.035/0.05 近乎纯黑，Gimbal 视角未激活/失败时不可见；
现常显材质抬亮为 `rune_dark` 0.24/0.24/0.27 + emission 0.40（底座/骨架）、`rune_dark_plate` 0.32/0.32/0.36 +
emission 0.40（未点亮靶盘/R 底板）、R 未通电 0.34 + emission 0.35。emission 0.40 低于 HDR 灯条阈值 0.5，
暗场相机 `/image_raw` 未激活/失败仍 `bright=0, glow=0`；亮场景/提高 Scene light 时机身会偏浅灰。
Gimbal 视角使用提示：切 Camera view 到 Gimbal 后点 **Aim at rune**（或手动抬头 22°、或降 Height）。

完整规则、灯效映射、ROS 接口、与规则图的差异和验证步骤见
`/home/twy/RM_Simulation/RUNE_GUIDE.md`，实现细节见 `RUNE_实现记录.md`。

几何/模型：五臂 72°、靶心半径 0.70 m、中心高度 2.6 m、靶盘实测 Φ300 mm（名义 Φ308 / 有效检测 Φ300）、
R 标识 Φ106、三圈环带 15–35/55–75/115–135 mm；67 个可切换材质、250,445 顶点 / 87,988 三角（8.4 MB OBJ）；
模型编译 ≈0.06 s（热）/0.5 s（冷），渲染/物理无回归（见 `PERFORMANCE.md` 与 RUNE_GUIDE §9.2）。
材质抬亮后：暗场相机下未激活/失败仍无发光（`bright=0, glow=0`），但机构/靶盘/R 暗灰可见（非黑像素 71.7k→363.3k）；viewer Gimbal 视角（抬头或 Aim at rune）机构清晰可读。

## 8. 新点阵屏装甲模块（NEW ARMOR (4 PLATES)，RMUC 2027 V1.1.0）

实验场 `scenes/lab.xml` 在旧四板（ARMOR）、前哨站（OUTPOST）、能量机关（POWER RUNE）之外新增**独立的第四个靶标模块**：
2027 版点阵屏新装甲四板（`scenes/new_armor.xml`，网格在 `scenes/new_armor/*.obj`）。**旧四板、前哨站、能量机关的模型、
代码、默认开关和参数一律未改动**；新模块默认 `new_armor_enabled: false`，因此默认启动画面与之前完全相同。

![新四板红蓝数字灯效](images/new_armor_digits.png)
![新四板亮环境装配](images/new_armor_four_plate.png)

### 8.1 官方依据与外观

依据组委会 **2026-12-30 当天发布的**《RoboMaster 2027 机甲大师高校系列赛机器人制作规范手册 V1.1.0（20261230）》：

- **§2.1.4 视觉特征 S33**：2027 赛季裁判系统装甲模块受击面为**点阵屏幕**，显示对应机器人编号或图案；旧版两根侧边灯条特征取消。
- **图 3-16 装甲模块示意图（印刷页 64）精确尺寸**（基地、前哨站、机器人装甲模块外形一致）：
  - 主板体 **135 mm 宽 × 125 mm 高**，四角 45° 倒角 **7.5 mm**；
  - 左右侧耳外缘总宽 **141 mm**（侧耳外伸至 `y = ±70.5 mm`）；
  - 含顶部两个 M4 卡扣的总高 **136 mm**（主体底 `-62.5 mm` 到卡扣顶 `+73.5 mm`，卡扣位于横向 `±43.3 mm`）；
  - 内框开口 **111 mm × 96 mm**，45° 倒角 **5 mm** → 顶/底直边 `111−2×5 = 101 mm`、左/右直边 `96−2×5 = 86 mm`
    （正好对应图 3-16 上 `111 / 101 / 96 / 86` 四个标注值）；
  - A-A 剖面：点阵屏表面相对前框面（局部 `x = +5.0 mm`）内凹 **2.5 mm**（屏面 `x = +2.5 mm`），板体主体厚度约 10 mm。
- **S124 安装角度**：法向量与 Z 轴负方向锐角夹角 75° → 正面法线**向上仰 15°**，与模拟器默认 `tilt_deg = 15°` 一致。
- **附录 3 装甲模块灯效示意图（印刷页 94–99）**：
  - 2027 阵容为 **1 号重装**（英雄+工程合并）、**3 / 4 号步兵**、**7 号哨兵**；同一台机器人的 **4 块装甲板全部显示同一个机器人编号**
    （所以四块板上的数字 `1 / 3 / 4 / 7` 是不同机器人编号的四种示例，不是一台车上贴四种数字）。面板里的 **Number** 选择 1/3/4/7，四块板同步切换。
  - 点阵灯珠位置由 PDF 内嵌高清原图逐颗提取（红方图 3–6 与蓝方图 9–12 完全交叉一致），统一灯珠间距 **`p = 6.4 mm`**：
    - **外圈灯环 64 颗**：上、下直排各 16 颗（`x = (i−7.5)·p, z = ±7.5p`，即 `x` 在 `−48…+48 mm`），左、右直列各 14 颗（`x = ±8.5p = ±54.4 mm`，`z` 在 `±0.5p…±6.5p` 半整数步进），四个 45° 倒角斜边各 1 颗过渡灯（`(±8.0p, ±7.0p)` = `(±51.2, ±44.8) mm`）；`15p = 96 mm` 正好等于 CAD 的 `96 mm` 内框高度；
    - **内圈数字 12 行高、笔画宽 3 颗灯**（`z = (5.5−r)·p`）：数字 `1` 为 6 列 44 颗（竖笔略偏右 `+0.5p`，与官方原图一致）、`3` 为 8 列 54 颗、`4` 为 10 列 60 颗、`7` 为 8 列 51 颗；每块板总灯珠数分别为 **108 / 118 / 124 / 115 颗**。
  - 附录图 7/8/13/14 为红/蓝**基地**与**前哨站**的点阵图标，属于后续前哨站/基地新外观扩展范围，本次**未添加**（按要求先只做四板）。

### 8.2 几何复用、材质与运行方式

- 运动学完全复用旧四板公式（在独立类 `NewArmorTarget` 中实现，不改 `ArmorTarget`）：
  0/2 号板在 `r1, h1`，1/3 号板在 `r2, h2`，径向相位 0/90/180/270° 朝向环外，法线向上仰 `Normal up`（默认 15°），理想速度伺服。
- 外观使用 3D 网格：外壳（倒角外壳 + 台阶前框 + 侧耳 + 顶部 M4 卡扣及螺钉凸台）、内凹黑底屏、以及每块板上 4 个数字各一个灯珠网格 geom。
  **每个数字使用独立材质** `new_armor_led_1/3/4/7`：显示某个数字时仅该材质有 `alpha=1, emission=1` 和队伍色（按 `light_whiteness` 混白，算法与旧四板相同），其余 3 个材质 `alpha=0, emission=0`。MuJoCo 会把 `alpha=0` 的材质 geom 直接从渲染场景 `mjvScene` 剔除，因此隐藏数字**不占渲染开销、不占 HDR 的 16 光源名额、不产生深度遮挡**。原生 viewer 与 `/image_raw`（含 HDR/Bloom Shader）下灯珠均正常发光。
- 所有外观 geom `contype=0 conaffinity=0 group=2`；命中只用薄盒 `new_armor_hitbox_0..3`（与旧四板完全一致的 `pos=".004 0 0" size=".012 .0675 .0625"`，即 135×125 mm 碰撞面，`contype=1 conaffinity=2 group=3 rgba="0 0 0 0"`）。

### 8.3 使用方法与 UI

启动方式不变（例如 `~/RM_Simulation/mujoco_bringup.sh sim`，或 `cd ~/RM_auto_aim_sim && source install/setup.bash && ros2 launch rm_auto_aim_sim sim.launch.py`）。
右侧栏面板顺序更新为：
`AUTO AIM LAB` (0) → `POWER RUNE (5 ARMS)` (1) → `ARMOR (4 PLATES)` (2) → **`NEW ARMOR (4 PLATES)` (3)** → `OUTPOST (3 PLATES)` (4) → `CAMERA / LIGHT` (5) → `HIT STATISTICS` (6) → `PERFORMANCE` (7)。
所有面板项访问均通过命名常量，旧面板项索引未变。

1. 在 **`NEW ARMOR (4 PLATES)`** 面板底部勾选 **`Enabled`** 即可开启（取消勾选立即停放到场外 `(1000, …, −1000)`，画面与相机中不可见、弹丸无法命中，再次勾选恢复原位置/角度/颜色/编号）。
2. `sim.yaml` 中新四板默认位置 `new_armor_x/y/z = (-2, 0, 0)` **与旧四板相同**（方便同位置切换新旧外观）。若要单独看新四板，请把旧 `ARMOR (4 PLATES)` 的 `Enabled` 取消勾选（以及按需关闭 `OUTPOST` / `POWER RUNE`）。
3. `Number` 下拉选 `1 / 3 / 4 / 7`，`Color` 选 `Red / Blue`；`Center XYZ`、`r1/r2/h1/h2`、`Speed`、`Direction`、`Normal up`、`LED white mix`、`Heading`、`Reset heading` 与旧四板面板含义完全相同，全部实时生效。
4. 若希望启动时直接开启新四板，可在 YAML 中设 `new_armor_enabled: true` 并将 `armor_enabled` 设为 `false` 后重启。

### 8.4 参数表（YAML `new_armor_*`）

| UI 名称 | YAML 参数 | sim.yaml 值（代码缺省） | 说明 / 校验范围 |
|---|---|---|---|
| Enabled | `new_armor_enabled` | `false`（`false`） | 启动开关；运行中由面板 `Enabled` 实时切换 |
| Center XYZ [m] | `new_armor_x/y/z` | `-2.0 / 0.0 / 0.0` | 旋转轴基准世界坐标；各板中心世界高度 `z + h1/h2` |
| r1 / r2 [m] | `new_armor_r1/r2` | `0.2 / 0.2` | 0、2 号 / 1、3 号板半径 `[0.08, 5]` m |
| h1 / h2 [m] | `new_armor_h1/h2` | `0.8 / 0.8` | 0、2 号 / 1、3 号板相对高度 `[0.08, 5]` m |
| Normal up [deg] | `new_armor_tilt_deg` | `15.0` | 正面法线上仰角 `[-60, 60]`° |
| Speed + Direction | `new_armor_angular_speed` | `1.65` | 有符号角速度 `[-30, 30]` rad/s（`+` 为绕 +Z 逆时针） |
| Heading [rad] | `new_armor_initial_angle` | `0.0` | 初始方位 rad |
| Color | `new_armor_color` | `"blue"`（`"blue"`） | `red` 或 `blue` |
| LED white mix | `new_armor_light_whiteness` | `0.06` | `[0,1]`，与旧四板同混白算法；`Restore YAML look` 也会恢复 |
| Number | `new_armor_number` | `3`（`3`） | 仅允许 `1 / 3 / 4 / 7`（非法值启动报错或 UI 忽略） |

### 8.5 命中统计与 ROS 话题

- 首次接触判定、统计周期 `epoch`、对象池与命中去重完全沿用 `ProjectilePool`（与旧四板/前哨站一致，子弹首次碰到什么算什么）。
- 打中新四板时：`armor_hit = true`、`armor_index = 0..3`、`target_type = "new_armor"`、`geom = "new_armor_hitbox_N"`；`/sim/projectile_hit` 旧字段格式不变。
- **总计数**：打中新四板**计入**总 `armor_hits` 与 `hit_rate`（即 `/sim/armor_hit_count`、`/sim/armor_hit_rate`、HIT STATISTICS 的 `Armor hits / Hit rate` 和命中率曲线会反映新四板命中，和前哨站命中计入 `armor_hits` 的既有规则一致）。
- **独立分板计数**：新四板的 0/1/2/3 号板命中单独记入 **`new_armor_plate_hits`**（UI `HIT STATISTICS` 新增 `New armor 0/1/2/3` 行；`/sim/statistics` JSON 新增 `"new_armor_plate_hits": [n0,n1,n2,n3]`），**不污染**旧四板 `plate_hits` 和前哨站 `outpost_plate_hits`。`Reset statistics` 与场景 `Reset` 会一并清零并受 epoch 保护。
- **模块开关话题**（均为 transient-local 锁存发布，后启动节点也能收到当前值）：
  - 新增 `/sim/new_armor_enabled`（`std_msgs/Bool`）：仅反映新四板自身的 `Enabled` 状态。
  - `/sim/armor_enabled` 现在发布 **`(旧四板 Enabled || 新四板 Enabled)`**：新四板关闭时它与旧版行为逐位一致；只开新四板时它为 `true`（表示“当前有四板旋转靶标开启”）。
  - `/sim/outpost_enabled`、`/sim/rune_enabled` 及能量机关 `/sim/rune_*` 均未改动。

### 8.6 文件与重新生成网格

- `tools/build_new_armor_assets.py`：纯标准库 Python 生成脚本（无需 numpy），内置官方尺寸与点阵数据并自带 141 mm / 136 mm 外包络断言。重新生成：
  `python3 tools/build_new_armor_assets.py`
- `src/rm_auto_aim_sim/scenes/new_armor.xml`：自包含 `<asset>` + `<worldbody>`，由 `scenes/lab.xml` `<include>` 引入（编译和安装随 `scenes` 目录自动完成）。
- `include/rm_auto_aim_sim/new_armor.hpp` / `src/new_armor.cpp`：`NewArmorTarget` 模块类。
- 自定义场景：若场景 XML 不含 `new_armor_center`，`Engine` 不会创建 `NewArmorTarget`（与 outpost/rune 相同的按存在性绑定逻辑），旧配置和自定义场景照常工作。
- 测试：`tests/new_armor_tests.cpp`（`new_armor_module_mechanics`）与 `tests/new_armor_render_probe.cpp`（`RunNewArmorRenderProbe`，接入 `run_render_test.py`）。

