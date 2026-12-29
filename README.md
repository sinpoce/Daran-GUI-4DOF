# Daran-GUI-4DOF v1.3


`关节 Python 函数库-251109` 参考目录或 SSH 远程控制代码。运行时只使用
`source/arm_gui/vendor/drempower/` 中的内置协议模块。

## 1. 项目结构

```text
Daran-GUI-4DOF/
├─ source/                              # Python 源码与构建文件
│  ├─ main.py                           # 程序入口
│  ├─ config.json                       # 首次运行生成的本机配置（不提交）
│  ├─ requirements.txt                  # GUI 运行依赖
│  ├─ run_gui.bat                       # 源码模式启动脚本
│  ├─ build_exe.bat                     # PyInstaller 单文件打包脚本
│  ├─ ArmGUI.spec                       # PyInstaller onefile 配置
│  ├─ README.md                         # 本文档
│  │
│  ├─ arm_gui/                          # GUI Python 包
│  │  ├─ __init__.py                    # 包初始化
│  │  ├─ i18n.py                        # 中英文界面文本注册与切换
│  │  │
│  │  ├─ core/                          # 与界面解耦的控制、模型和标定核心
│  │  │  ├─ apppaths.py                 # 源码/EXE 的资源路径与用户数据路径
│  │  │  ├─ backend_base.py             # 机械臂后端抽象接口和安全校验
│  │  │  ├─ can_backend.py              # USB-CAN 串口后端、轮询、运动命令和急停
│  │  │  ├─ config.py                   # JSON 配置读取、默认值和持久化
│  │  │  ├─ state.py                    # J1–J4 遥测状态数据结构
│  │  │  ├─ kinematics.py               # 四轴 FK/IK（三种末端模式）、朝天零位映射和 TCP 位姿
│  │  │  ├─ kinematics_chain.py         # CNC 0/224/224 运动学链、各末端模式限位与干涉检测
│  │  │  ├─ urdf_model.py               # URDF 读取与各连杆位姿计算
│  │  │  ├─ stl_mesh.py                 # STL 读取、平滑法线
│  │  │  ├─ calibration.py              # RGB-D/IMU 标定采集与数值质量检查
│  │  │  ├─ target3d.py                 # 三维标定板模型和角点定义
│  │  │  ├─ anchor_fusion.py             # 多平面锚点融合和位姿优化
│  │  │  ├─ tcp_calibration.py           # 刚性探针/TCP 独立标定辅助
│  │  │  └─ paper_archive.py             # 标定证据归档；不包含论文正文或实验结果
│  │  │
│  │  ├─ ui/                            # PySide6 界面层
│  │  │  ├─ main_window.py              # 主窗口、菜单、连接生命周期和全局急停
│  │  │  ├─ connection_panel.py         # CAN 端口、波特率和连接控制
│  │  │  ├─ joint_panel.py              # J1–J4 控制、末端夹爪模式切换与三维 URDF 入口
│  │  │  ├─ urdf_viewer_dialog.py       # 三维 URDF 窗口：跟随实机反馈或手动预览
│  │  │  ├─ urdf_canvas_gl.py           # 三维画面：显卡（OpenGL）绘制完整高精度网格
│  │  │  ├─ urdf_canvas.py              # 三维画面公共部分，以及没有显卡加速时的简化显示
│  │  │  ├─ gripper_modes.py            # 末端夹爪模式的显示名称
│  │  │  ├─ telemetry_panel.py          # 电压、电流、在线关节和 TCP 位姿显示
│  │  │  ├─ camera_panel.py             # D435i RGB/深度/IR 画面
│  │  │  ├─ calibration_dialog.py       # 三维手眼标定和标定点测试页面
│  │  │  ├─ point_recorder_dialog.py    # Manual Point Recorder 手动点位记录
│  │  │  ├─ widgets.py                  # 通用控件、确认框和界面辅助函数
│  │  │  ├─ style.py                    # 工业风 QSS、颜色和字体
│  │  │  └─ assets/                     # 界面 SVG 图标资源
│  │  │
│  │  └─ vendor/drempower/              # DrEmpower 厂商 CAN/串口协议库
│  │     ├─ DrEmpower.py                # 电机读写、角度命令、状态和急停协议
│  │     └─ parameter_interface.py      # 厂商参数接口
│  │
│  ├─ urdf/                             # 各末端模式的 URDF 模型与 STL 网格
│  │  ├─ daran_4dof_ps_cafr.urdf        # 同轴行星涡旋自锁_三指手性超材料夹爪模式 URDF
│  │  ├─ daran_4dof_two_finger.urdf     # 两指齿轮夹爪模式 URDF（由 robot/ 下的 CAD 生成）
│  │  ├─ daran_4dof_no_gripper.urdf     # 无夹爪模式（仅腕部法兰）URDF
│  │  └─ meshes/                        # 臂体与两种夹爪的二进制 STL 网格（臂体、两指夹爪为完整 CAD 精度）
│  │
│  └─ calibration/target/                # 随 GUI 发布的只读标定资源
│     ├─ target_model.json              # 三维标定板 CAD/实测角点模型
│     ├─ flat_target_model.json         # 平面模型备用定义
│     ├─ strips_A4.pdf                  # 可打印标定板
│     ├─ multi_plane_target.stl         # 三维标定板模型
│     └─ *_preview.png / README.md      # 预览图和资源说明
│
└─ GitHub Release                       # ArmGUI-v1.3-windows-x64.exe
```

## 2. 软件架构

```text
main.py
   │
   ▼
MainWindow ─────── UI panels/dialogs
   │                         │
   │                         ├─ CameraPanel ── Intel RealSense D435i
   │                         ├─ CalibrationDialog ── calibration.py/target3d.py
   │                         └─ PointRecorderDialog ── state.py/kinematics.py
   │
   ▼
CanBackend ── DrEmpower vendor protocol ── USB-CAN ── J1/J2/J3/J4
```

控制命令只从 `CanBackend` 发出，界面层不直接操作串口。所有运动目标在后端统一经过连接状态、软限位、速度、加速度和单步幅度检查；急停会清空命令队列并关闭运动使能。

## 3. 环境要求

- Windows 10/11
- Python 3.11/3.12 64-bit（仅源码运行或自行构建时需要）
- USB-CAN 串口适配器
- Intel RealSense D435i（使用相机和手眼标定时）

安装依赖：

```powershell
python -m pip install -r requirements.txt
```

必须安装 `opencv-contrib-python`，不要同时安装普通版 `opencv-python`，否则 `cv2.aruco` 标定模块会缺失。

## 4. 源码运行

```powershell
python main.py
```

或双击：

```text
run_gui.bat
```

首次运行会使用英文界面和安全默认值，并在本机生成 `config.json`。在界面中确认
CAN 串口和波特率后再连接；连接后不会自动发送运动命令。

## 5. 单文件 EXE 打包

在 `source` 目录执行：

```powershell
build_exe.bat
```

产物为：

```text
dist/ArmGUI.exe
```

`ArmGUI.spec` 使用 PyInstaller `onefile` 模式，Qt、OpenCV、SciPy、RealSense DLL 和只读标定资源都会封装进 EXE。首次启动时会临时解压依赖，因此启动速度比源码模式慢一些。

目标电脑不需要安装 Python、Anaconda、PySide6 或 requirements 中的包；USB-CAN
与 RealSense 仍需要对应的 Windows 硬件驱动。正式 EXE 作为 GitHub Release
`v1.3` 的附件发布，不放入 Git 源码历史。

发布新版本：修改 `source/arm_gui/version.py` 的版本号并推送，再推送同名标签（如 `v1.3`，
用带说明的标签，说明就是发布说明）。GitHub Actions 会在 Windows 上打包、检查并发布 EXE。

运行过程中，用户配置和新生成的标定结果可能写入 EXE 所在目录；这些是运行数据，不属于源码。

## 6. 三维手眼标定资源

`calibration/target/target_model.json` 是 GUI 读取的三维靶标模型，`strips_A4.pdf` 用于打印标定板。标定结果和采集记录不随 GitHub 源码发布，运行后由 GUI 在用户目录生成。

流程：

1. 固定标定板和相机。
2. 连接 CAN 并确认 J1–J4 在线。
3. 在 Calibration 页面设置标定点。
4. 按提示采集多姿态 RGB-D/IMU 数据。
5. 检查重投影、深度、重力和雅可比条件数。
6. 保存结果后使用 Test Points 做独立验证。

## 7. 末端夹爪模式、软限位与内置三维 URDF 模型

GUI 原生采用**朝天电机零位**（`m = [0°, 0°, 0°, 0°]` 竖直向上，`Z0_WORLD = 267.9 mm`，CNC 孔距 `0 / 224.0 / 224.0 mm`），并在主界面底部 **夹爪模式 / Gripper Mode** 栏支持一键切换三种末端构型，自动联动更新正/逆运动学 TCP、关节防撞软限位以及 `source/urdf/` 下的对应 URDF 模型：

| 模式标识 | 模式名称 | URDF 文件 | `J4` 坐标系 TCP `[lx, ly, lz]` (mm) | 软限位 `J1 / J2 / J3 / J4` |
| :---: | :--- | :--- | :---: | :---: |
| **`ps_cafr`** | 同轴行星涡旋自锁_三指手性超材料夹爪 | `source/urdf/daran_4dof_ps_cafr.urdf` | `[140.5, 0.0, 59.4]` | `±160° / ±112° / ±145° / ±128°` |
| **`two_finger`** | 两指齿轮夹爪 | `source/urdf/daran_4dof_two_finger.urdf` | `[180.0, 1.99, 59.4]` | `±160° / ±112° / ±145° / ±128°` |
| **`none`** | 无夹爪模式（仅腕部法兰） | `source/urdf/daran_4dof_no_gripper.urdf` | `[29.0, 0.0, 59.4]` | `±165° / ±122° / ±155° / ±360°` |

点击主界面底部的 **三维 URDF / 3D URDF** 按钮（或菜单栏 `菜单 -> 三维 URDF 预览…`）即可打开三维窗口。

三维窗口用显卡（OpenGL）绘制网格文件里的全部三角形（两指夹爪模式约 113 万个），不做简化。没有显卡加速的环境（如部分远程桌面、虚拟机）会自动改用简化显示，并在画面左下角注明。

### 三维模型跟随实机

连接 CAN 后，三维窗口默认按 J1–J4 和夹爪的**反馈角度**显示，手动拖动或其他程序带动机械臂时模型也会跟着动。左上角显示同步状态：

| 状态 | 含义 |
| :--- | :--- |
| 实时同步 | 所有角度都来自实机反馈 |
| 未完全同步 | 有电机没有反馈、反馈中断或已断开；模型保持最后一次读到的角度，右侧写明原因 |
| 离线预览 | 显示的是目标输入框或手动滑块的角度，不是实机 |

### 首次使用两指夹爪

夹爪电机与手指 1:1 转动，`0°` 为闭合，`50°` 为全开（指尖间距约 109 mm）。电机 CAN ID 默认为 `6`（`config.json` 的 `gripper.motor_id`）。

1. 夹爪模式选 **两指齿轮夹爪**，连接 CAN。
2. 释放关节前先托住机械臂；用手把夹爪合拢，锁定关节后点 **设为闭合零点**。
3. 用手张开夹爪，看读数。读数变成负数时，勾选 `菜单 -> 两指夹爪：电机反转时张开`。
4. 先用低速和小角度测试，再正常使用。

夹爪读数或目标超出行程（留 2° 余量）时，GUI 会拒绝夹爪运动命令，防止电机顶到机械限位。

## 8. 安全注意事项

- 机械臂首次连接后先确认关节角度和软限位。
- 执行运动前清空工作空间，并保持手能够触发 E-STOP。
- 锁定关节用于闭环保持；释放关节会关闭保持力矩，机械臂可能下垂，必须先托住机械臂。
- 不要在未确认标定板、TCP 和夹爪姿态时执行抓取动作。
- 键盘 `Esc` 和 GUI 的 E-STOP 始终优先于普通运动命令。
