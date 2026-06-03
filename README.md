# 24GHz millimeter-wave radar mobile robot for door-walking and human fall detection
（本项目只用于记录工作，不开源代码）

#搭载24GHz毫米波雷达的移动机器人隔门人体跌倒检测（4D点云生成）

本项目用于接收下位机输出的 ASCII 点云数据，将距离、速度、方位角、俯仰角和幅度转换为三维点云坐标，并在指定 ROI 区域内提取人体点云质心。程序进一步基于连续窗口内的人体高度分位数、速度分位数、点数变化和目标消失情况，判断人体状态，包括“无人”“人体正常”“疑似跌倒”和“确认跌倒”。

当前版本的一个重要设计思想是：**算法状态** 和 **显示状态** 分离。算法状态负责跌倒判据，显示状态负责解决点云短暂消失、人体在 ROI 内原地消失、人体从 ROI 边缘离开等工程显示问题。

## 1. 项目定位

该程序适合用于 24G 雷达室内人体存在检测、ROI 内人员质心显示和跌倒检测验证。它不是一个完整的雷达底层信号处理程序，而是一个上位机点云处理程序。底层雷达已经在下位机完成目标检测、测距、测速、测角和点云输出，上位机只负责解析点云、坐标转换、ROI 筛选、状态判断和可视化显示。

程序主要完成以下任务：

1. 通过串口接收雷达点云文本数据；
2. 解析每帧中的点云目标；
3. 将极坐标点云转换为三维笛卡尔坐标；
4. 在设定的 ROI 区域内计算点云质心；
5. 通过检测门控决定是否启用跌倒检测；
6. 基于 30 帧滑动窗口提取跌倒特征；
7. 用状态机输出人体正常、疑似跌倒、确认跌倒；
8. 用显示状态机处理 ROI 保持、边缘释放和无人显示；
9. 用 Matplotlib 三维图实时显示 ROI 区域和人体质心。

## 2. 代码文件

```text
main.py
```

该文件包含完整程序逻辑，主要模块包括：

| 模块 | 作用 |
|---|---|
| `SerialConfig` | 串口参数配置 |
| `KeepROI` | 显示保持 ROI 区域配置 |
| `PlotManager` | 3D 点云质心显示管理 |
| `FallDownEngine` | 跌倒检测核心引擎 |
| `falldown_dispatcher` | 跌倒检测门控调度器 |
| `extract_live_target` | ROI 内实时目标提取 |
| `update_display_state` | 显示状态机 |
| `extract_frame_feature` | 单帧跌倒特征提取 |
| `calc_window_feature` | 滑动窗口特征计算 |
| `update_state_machine` | 跌倒检测状态机 |

## 3. 运行环境

建议环境：

```text
Python 3.9+
Windows 10 / Windows 11
24G 雷达串口点云输出
```

依赖库：

```bash
pip install pyserial matplotlib numpy
```

程序中使用了 Matplotlib 的 3D 绘图功能，因此需要本机 Python 环境支持图形界面显示。

## 4. 快速运行

修改串口号：

```python
@dataclass
class SerialConfig:
    port: str = "COM7"
    baudrate: int = 921600
    timeout: float = 0.05
    terminator: str = "LF"
    no_frame_timeout: float = 0.80
```

如果雷达连接在 `COM14`，则改为：

```python
port: str = "COM14"
```

运行程序：

```bash
python main.py
```

程序启动后会打开串口，并弹出一个 3D 图窗。图窗中：

- 绿色矩形表示 ROI 区域；
- 蓝色圆点表示 ROI 内点云质心；
- 标题栏显示当前帧号、算法状态、显示状态、ROI 点数、边缘外点数和跌倒特征。

## 5. 输入点云协议

程序假设下位机通过串口输出 ASCII 文本，每一帧由若干行组成。

### 5.1 帧头

帧头格式：

```text
frame123
```

或者：

```text
frame 123
```

程序判断逻辑是：

```python
if line.lower().startswith("frame"):
```

帧号从 `frame` 后面的字符串解析。如果解析失败，程序会自动 `frame_id += 1`。

### 5.2 点云行

点云行格式：

```text
p,range_mm,velocity_mm_s,azimuth_mdeg,elevation_mdeg,amplitude_m
```

示例：

```text
p,1850,-120,15000,8000,32000
```

字段含义：

| 字段 | 单位 | 说明 |
|---|---:|---|
| `range_mm` | mm | 目标距离 |
| `velocity_mm_s` | mm/s | 目标径向速度 |
| `azimuth_mdeg` | mdeg | 水平角，毫度 |
| `elevation_mdeg` | mdeg | 俯仰角，毫度 |
| `amplitude_m` | 按代码除以 1000 | 点云幅度 |

程序内部会做单位换算：

```python
rng_m = rng_mm * 1e-3
vel_mps = vel_mm * 1e-3
azi_deg = azi_mdeg * 1e-3
ele_deg = ele_mdeg * 1e-3
amp = amp_m * 1e-3
```

### 5.3 帧尾

帧尾格式：

```text
TIME:xxx
```

程序遇到 `TIME:` 后认为当前帧结束，并进行一次完整处理。

### 5.4 由下一帧帧头结算

如果上一帧还没有遇到 `TIME:`，但已经收到了下一帧 `frame`，程序会先结算上一帧，再开始新帧。

这部分逻辑可以提高程序对不完整帧尾的容忍度。

### 5.5 超时空帧

如果串口在 `no_frame_timeout = 0.80s` 内没有新数据，并且当前不在一帧内部，程序会主动生成一个空帧。

空帧的作用是：

1. 让算法知道当前没有目标；
2. 触发显示保持或释放逻辑；
3. 避免目标离开后画面长时间停留在最后一个点。

## 6. 坐标系定义

下位机输出的是距离、水平角、俯仰角。程序将其转换为三维坐标：

```python
px = rng_m * cos(ele) * sin(azi)
py = rng_m * cos(ele) * cos(azi)
pz = rng_m * sin(ele)
```

坐标含义：

| 坐标 | 含义 |
|---|---|
| `x` | 左右方向，水平横向 |
| `y` | 雷达正前方距离方向 |
| `z` | 垂直高度方向 |

需要注意：这里的 `z` 是雷达坐标系下的俯仰高度，不是绝对人体高度。后续跌倒特征中会使用：

```python
h = z + radarHeight
```

其中 `radarHeight = 0.30m`，表示雷达安装高度补偿。

## 7. ROI 区域

程序中有两个 ROI 概念，需要区分。

### 7.1 显示保持 ROI：`KeepROI`

```python
@dataclass
class KeepROI:
    x_min: float = -1.5
    x_max: float = 1.5
    y_min: float = 0.0
    y_max: float = 3.0
```

这个 ROI 主要用于显示层和人员保持逻辑。默认区域为：

```text
x: -1.5m ~ 1.5m
y:  0.0m ~ 3.0m
```

图中绿色矩形就是这个区域。

程序只计算该 ROI 内点云的质心用于显示。当 ROI 内存在足够点云时，蓝色点显示为 ROI 内点云平均位置。

### 7.2 跌倒检测 ROI

跌倒检测核心使用另一套 ROI：

```python
"roiXAbsMax": 2.5,
"roiYMin": 0.3,
"roiYMax": 5.0,
"heightMin": -0.30,
"heightMax": 1.5,
```

这个 ROI 更大，目的是让跌倒检测窗口获得更多点云信息。默认检测区域为：

```text
|x| <= 2.5m
y: 0.3m ~ 5.0m
h: -0.30m ~ 1.5m
```

其中：

```python
h = z + radarHeight
```

所以高度判断实际考虑了雷达安装高度。

## 8. ROI 实时目标提取

实时显示目标由 `extract_live_target()` 完成。

它首先做一个全局有效点筛选：

```text
|x| <= 3.5m
y  ∈ [0.0, 6.0]m
z  ∈ [-1.8, 2.0]m
点数 >= 3
```

然后判断哪些点在 `KeepROI` 内：

```text
x ∈ [x_min, x_max]
y ∈ [y_min, y_max]
```

如果 ROI 内点数少于 3 个，则认为当前 ROI 内没有有效目标。

如果 ROI 内点数大于等于 3 个，则计算质心：

```python
target["x"] = mean(xi)
target["y"] = mean(yi)
target["z"] = mean(zi)
```

当前版本使用简单平均值，不做幅度加权。这样做的优点是简单、稳定、容易理解；缺点是如果 ROI 内存在杂散点，质心可能被拉偏。后续可以升级为幅度加权质心、中值质心或鲁棒质心。

## 9. 边缘检测与离开判断

为了区分“人在 ROI 内原地消失”和“人从 ROI 边缘离开”，程序设计了两个边缘判断机制。

### 9.1 ROI 外壳点 `shellPointNum`

程序在 ROI 外扩 0.35m 形成一个“外壳区域”：

```python
shell_margin = 0.35
```

如果 ROI 内没有目标，但 ROI 外壳区域出现不少点，说明人可能正在离开 ROI。

判断条件：

```python
target["edgeExitHint"] = target["shellPointNum"] >= 3
```

### 9.2 近边缘计数 `nearEdgeCount`

如果 ROI 内目标质心已经靠近边界：

```python
edge_margin = 0.20
```

且连续靠近边界达到：

```python
edgeArmThreshold = 2
```

那么一旦后续 ROI 内点云消失，程序也会认为目标是从边缘离开，而不是原地消失。

### 9.3 边缘释放

显示保持释放条件由 `should_release_hold()` 决定：

```text
规则1：ROI 外壳区域出现至少 3 个点，认为目标正在越界离开；
规则2：最近几帧 ROI 质心靠近边界，随后消失，也认为目标从边缘离开；
其他情况：认为 ROI 内原地消失，继续保持显示状态。
```

这个设计的核心意义是：

- 人在 ROI 内躺下后点云减少，不要马上显示无人；
- 人确实从 ROI 边缘走出去，要及时释放为无人；
- 跌倒后短暂无点，显示端继续保持“跌倒(ROI保持)”。

## 10. 检测门控

跌倒检测不是一直运行，而是由 `detect_gate` 控制。

初始化参数：

```python
"enabled": False,
"insideConfirmNum": 1,
"outsideConfirmNum": 3,
"insideCount": 0,
"outsideCount": 0,
```

逻辑如下：

1. ROI 内出现有效目标，`insideCount += 1`；
2. `insideCount >= 1` 后启用跌倒检测；
3. ROI 外连续出现目标，`outsideCount += 1`；
4. `outsideCount >= 3` 后关闭跌倒检测；
5. 检测从启用变为关闭时，重置跌倒检测引擎。

如果检测没有启用，程序输出：

```text
ROI外/暂停检测
```

这样做可以避免人在 ROI 外活动时误触发室内跌倒检测。

## 11. 跌倒检测核心思路

跌倒检测由 `FallDownEngine` 实现。

它不是基于单帧点云直接判断跌倒，而是基于 30 帧滑动窗口。这样做是合理的，因为跌倒是一个过程：先有人站立或坐立，然后高度突然下降，中间伴随较大速度，最后进入低姿态或目标消失。

程序将 30 帧窗口分成三段：

```python
idxPre  = 0  ~ 9
idxMid  = 10 ~ 19
idxPost = 20 ~ 29
```

含义：

| 窗口段 | 含义 |
|---|---|
| Pre | 跌倒前状态 |
| Mid | 跌倒过程状态 |
| Post | 跌倒后状态 |

如果雷达帧率约为 20Hz，那么 30 帧约等于 1.5 秒。这个窗口长度比较适合捕捉一次快速跌倒过程。

## 12. 单帧特征

单帧特征由 `extract_frame_feature()` 提取。

首先筛选有效点：

```text
点数 >= minPointNum
|x| <= roiXAbsMax
y ∈ [roiYMin, roiYMax]
h ∈ [heightMin, heightMax]
```

其中：

```python
h = z + radarHeight
```

然后按照幅度分位数过滤弱点：

```python
amp_threshold = percentile1d(a_keep, ampKeepPercentile)
strong_mask = a_keep >= amp_threshold
```

默认：

```python
ampKeepPercentile = 30
```

也就是去掉幅度最低的约 30% 点，保留相对更可靠的点云。

单帧最终提取这些特征：

| 特征 | 含义 |
|---|---|
| `H50` | 高度中位数，表示人体主体高度 |
| `H90` | 高度 90 分位数，表示人体较高点 |
| `absV50` | 速度绝对值中位数 |
| `absV90` | 速度绝对值 90 分位数 |
| `N` | 保留下来的有效点数 |
| `width` | x 方向 90 分位 - 10 分位，表示横向宽度 |
| `valid` | 当前帧是否有效 |

这里用分位数而不是最大值/最小值，是为了减小离群点影响。例如最高点可能是噪声，最低点可能是地面反射，直接用极值会不稳定。

## 13. 窗口特征

窗口特征由 `calc_window_feature()` 计算。

主要特征如下：

| 特征 | 计算方式 | 物理含义 |
|---|---|---|
| `H50_pre` | 前 10 帧 H50 中位数 | 跌倒前主体高度 |
| `H50_post` | 后 10 帧 H50 中位数 | 跌倒后主体高度 |
| `H90_post` | 后 10 帧 H90 中位数 | 跌倒后较高点高度 |
| `dropH` | `H50_pre - H50_post` | 高度下降幅度 |
| `Vmax_mid` | 中间 10 帧 absV90 最大值 | 跌倒过程中的最大运动速度 |
| `Vpost` | 后 10 帧 absV50 中位数 | 跌倒后的残余运动 |
| `Npre` | 前 10 帧点数中位数 | 跌倒前点数 |
| `Npost` | 后 10 帧点数中位数 | 跌倒后点数 |
| `Nratio` | `Npost / Npre` | 点数保持比例 |
| `validPostNum` | 后 10 帧有效帧数量 | 跌倒后是否仍有目标 |
| `noTargetPostNum` | 后 10 帧无目标帧数量 | 跌倒后是否消失 |

`dropH` 是核心特征之一。站立或坐立状态下人体高度较高，跌倒后主体高度明显下降。`Vmax_mid` 用于确认中间过程确实发生了较强运动，而不是人慢慢坐下或点云漂移。

## 14. 状态机定义

算法状态由整数表示：

| 状态值 | 状态名 | 含义 |
|---:|---|---|
| 0 | 未知状态/无人 | 没有可靠人体目标 |
| 1 | 人体正常 | 目标存在且高度正常 |
| 2 | 疑似人体跌倒 | 出现高度下降和运动过程，但证据不足 |
| 3 | 确认人体跌倒 | 满足低姿态跌倒或消失型跌倒条件 |

状态输出由 `update_state_machine()` 决定。

## 15. 疑似跌倒判据

疑似跌倒条件：

```python
is_suspect = (
    dropH > suspectDropH
    and Vmax_mid > suspectVMid
    and H50_post < suspectH50Post
)
```

默认阈值：

```text
suspectDropH     = 0.18m
suspectVMid      = 0.35m/s
suspectH50Post   = 0.45m
```

含义是：

1. 人体主体高度至少下降 18cm；
2. 跌倒过程中速度较明显；
3. 跌倒后主体高度低于 45cm。

这是一种较宽松的判断，用于提前进入“疑似跌倒”。

## 16. 确认跌倒判据

代码里有两类确认跌倒。

### 16.1 低姿态确认跌倒

低姿态跌倒条件：

```python
is_fall_low_pose = (
    dropH > fallDropH
    and Vmax_mid > fallVMid
    and H50_post < fallH50Post
    and H90_post < fallH90Post
    and Vpost < fallVPost
)
```

默认阈值：

```text
fallDropH     = 0.22m
fallVMid      = 0.50m/s
fallH50Post   = 0.35m
fallH90Post   = 0.55m
fallVPost     = 0.12m/s
```

含义是：

1. 高度下降超过 22cm；
2. 中间过程速度超过 0.50m/s；
3. 后期主体高度低于 35cm；
4. 后期较高点也低于 55cm；
5. 后期速度很小，说明人体已经倒地并趋于静止。

这类跌倒适合点云仍然能够看到倒地人体的场景。

### 16.2 消失型确认跌倒

消失型跌倒条件：

```python
is_fall_disappear = (
    dropH > fallDropH
    and Vmax_mid > fallVMid
    and H50_pre > 0.45
    and noTargetPostNum >= noTargetPostNum
)
```

默认：

```text
noTargetPostNum = 6
```

含义是：

1. 跌倒前高度较高；
2. 中间发生明显运动；
3. 高度发生下降；
4. 后期连续多帧没有目标。

这类逻辑用于处理一种常见现象：人体倒下后雷达点云可能贴近地面、被静态滤波抑制、或者点数太少而暂时消失。如果没有消失型跌倒逻辑，系统可能误判为“人走了”。

## 17. 恢复判据

恢复条件：

```python
is_recover = (
    H50_post > recoverH50
    and H90_post > recoverH90
    and validPostNum >= recoverPostValidNum
)
```

默认阈值：

```text
recoverH50 = 0.55m
recoverH90 = 0.95m
recoverPostValidNum = 6
```

含义是：

1. 后期主体高度恢复到 55cm 以上；
2. 后期高点恢复到 95cm 以上；
3. 后期至少 6 帧有效。

如果当前状态是确认跌倒，只有满足恢复条件才会回到人体正常状态。这样可以防止跌倒状态被短暂噪声轻易解除。

## 18. 算法状态与显示状态的区别

这是本程序最重要的工程设计。

### 18.1 算法状态

算法状态来自跌倒检测状态机：

```text
0: 无人/未知
1: 人体正常
2: 疑似跌倒
3: 确认跌倒
```

它反映的是检测算法根据窗口特征做出的判断。

### 18.2 显示状态

显示状态来自 `update_display_state()`：

```text
无人
有人
疑似跌倒
跌倒
有人(ROI保持)
疑似跌倒(ROI保持)
跌倒(ROI保持)
```

显示状态解决的是 UI 层的问题。例如：

- 人体躺下后点云少了，算法可能还能保持跌倒状态，但当前帧 ROI 内没有足够点；
- 如果显示端直接用当前帧点云，就会从“跌倒”突然跳成“无人”；
- 程序通过 `holdValid`、`lastDisplayClass`、`edgeReleased` 等变量，让显示状态更符合实际观察。

## 19. 显示状态机逻辑

### 19.1 ROI 内有目标

当 ROI 内有有效点云时：

1. 更新质心；
2. 对质心做指数平滑；
3. 根据算法状态显示“有人 / 疑似跌倒 / 跌倒”。

平滑公式：

```python
holdX = alpha * holdX + (1 - alpha) * liveX
holdY = alpha * holdY + (1 - alpha) * liveY
holdZ = alpha * holdZ + (1 - alpha) * liveZ
```

默认：

```text
alpha = 0.75
```

`alpha` 越大，显示越平稳，但响应越慢；`alpha` 越小，响应越快，但质心跳动更明显。

### 19.2 ROI 内无目标，但不是边缘离开

如果 ROI 内目标突然消失，但没有边缘离开证据，程序保持上一状态：

```text
有人(ROI保持)
疑似跌倒(ROI保持)
跌倒(ROI保持)
```

这种情况通常对应：

- 人倒地后点云变少；
- 人体静止后被动目标减少；
- 短时遮挡；
- 点云帧丢失；
- 下位机 CFAR 门限偏高导致点云短暂消失。

### 19.3 ROI 内无目标，并且判断为边缘离开

如果满足边缘释放条件，程序直接显示：

```text
无人
```

同时会重置跌倒检测器和检测门控：

```python
detector_engine.reset()
detect_gate = init_detect_gate(keep_roi)
```

这样可以避免上一个人的跌倒状态污染下一个人的检测。

## 20. 图形显示

程序使用 Matplotlib 3D 图显示：

```python
self.fig = plt.figure("24G点云质心 + 跌倒检测", facecolor="w")
self.ax = self.fig.add_subplot(111, projection="3d")
```

默认显示范围：

```text
X: -6m ~ 6m
Y:  0m ~ 6m
Z: -3m ~ 3m
```

绿色矩形：ROI 区域。

蓝色圆点：ROI 质心。

图标题实时显示：

```text
帧号
原始点数
算法状态
显示状态
ROI点数
边缘外点数
dropH
Vmid
Vpost
Nratio
noTargetPostNum
```

标题颜色：

| 显示类别 | 颜色 |
|---|---|
| 跌倒 | 红色 |
| 疑似跌倒 | 橙色 |
| 其他 | 黑色 |

## 21. 参数说明

### 21.1 串口参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `port` | COM7 | 串口号 |
| `baudrate` | 921600 | 波特率 |
| `timeout` | 0.05s | 串口读取超时 |
| `terminator` | LF | 行结束符 |
| `no_frame_timeout` | 0.80s | 无帧超时生成空帧 |

### 21.2 显示 ROI 参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `x_min` | -1.5m | ROI 左边界 |
| `x_max` | 1.5m | ROI 右边界 |
| `y_min` | 0.0m | ROI 近端边界 |
| `y_max` | 3.0m | ROI 远端边界 |

### 21.3 跌倒检测参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `radarHeight` | 0.30m | 雷达安装高度 |
| `minPointNum` | 5 | 单帧最少点数 |
| `windowLength` | 30 | 滑动窗口帧数 |
| `roiXAbsMax` | 2.5m | 检测区域横向范围 |
| `roiYMin` | 0.3m | 检测区域最近距离 |
| `roiYMax` | 5.0m | 检测区域最远距离 |
| `heightMin` | -0.30m | 有效高度下限 |
| `heightMax` | 1.5m | 有效高度上限 |
| `ampKeepPercentile` | 30 | 幅度弱点过滤比例 |

### 21.4 疑似跌倒参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `suspectDropH` | 0.18m | 疑似跌倒高度下降阈值 |
| `suspectVMid` | 0.35m/s | 疑似跌倒过程速度阈值 |
| `suspectH50Post` | 0.45m | 疑似跌倒后期高度阈值 |

### 21.5 确认跌倒参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `fallDropH` | 0.22m | 确认跌倒高度下降阈值 |
| `fallVMid` | 0.50m/s | 确认跌倒过程速度阈值 |
| `fallH50Post` | 0.35m | 跌倒后主体高度阈值 |
| `fallH90Post` | 0.55m | 跌倒后高点阈值 |
| `fallVPost` | 0.12m/s | 跌倒后静止速度阈值 |
| `noTargetPostNum` | 6 | 后期无目标帧数阈值 |

### 21.6 恢复参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `recoverH50` | 0.55m | 恢复时主体高度阈值 |
| `recoverH90` | 0.95m | 恢复时高点阈值 |
| `recoverPostValidNum` | 6 | 恢复所需有效帧数 |

## 22. 输出日志说明

程序控制台输出格式：

```text
frameID = 123 —— 算法状态:人体正常 —— 显示状态:有人 —— x = 0.12 | y = 1.85 | z = 0.63
```

字段含义：

| 字段 | 说明 |
|---|---|
| `frameID` | 当前帧号 |
| `算法状态` | 跌倒检测状态机输出 |
| `显示状态` | UI 显示状态机输出 |
| `x/y/z` | 当前显示质心坐标 |

当检测到跌倒事件时，会输出：

```text
****** 检测到跌倒事件 ******
```

同时程序会通过：

```python
sys.stdout.write("\a")
```

触发系统蜂鸣提示。

## 23. 调试建议

### 23.1 如果一直显示无人

优先检查：

1. 串口号是否正确；
2. 波特率是否为 921600；
3. 下位机是否输出 `frame`、`p`、`TIME:`；
4. 点云行字段数量是否大于等于 6；
5. 点云单位是否与代码一致；
6. ROI 是否过小；
7. `inside_mask` 内点数是否小于 3。

可以先把 `KeepROI` 放大：

```python
x_min = -3.0
x_max = 3.0
y_min = 0.0
y_max = 6.0
```

确认点云进入 ROI 后，再逐步缩小。

### 23.2 如果人离开后还保持有人

检查边缘释放逻辑：

```python
shell_margin = 0.35
edge_margin = 0.20
edgeArmThreshold = 2
```

可以适当增大 `shell_margin`，让 ROI 外壳更容易捕捉到离开轨迹；也可以降低 `edgeArmThreshold`，让边缘离开释放更快。

### 23.3 如果跌倒后立刻变无人

这通常说明边缘释放太敏感，可能把倒地后的点云散布误判为边缘离开。

可以尝试：

1. 减小 `shell_margin`；
2. 增大 `edgeArmThreshold`；
3. 要求 `edgeExitHint` 结合目标运动方向；
4. 增加“跌倒状态下不允许立即边缘释放”的保护时间。

### 23.4 如果坐下被误判为跌倒

可以提高以下阈值：

```python
fallDropH
fallVMid
suspectVMid
```

坐下通常高度下降明显，但中间速度不一定很大；提高速度阈值可以减少坐下误报。

也可以增加后期姿态宽度、持续时间、速度衰减等约束。

### 23.5 如果真实跌倒漏检

可以降低以下阈值：

```python
fallDropH
fallVMid
fallH50Post
fallH90Post
```

但降低阈值会增加误报，需要结合实测数据平衡。

建议先打印窗口特征：

```text
dropH
Vmax_mid
H50_post
H90_post
Vpost
noTargetPostNum
```

观察真实跌倒与非跌倒动作的差异，再调整阈值。

## 24. 当前代码的优点

1. 工程结构比较清楚，串口接收、绘图、ROI 提取、检测门控、显示状态机和跌倒状态机分开实现。
2. 显示状态与算法状态分离，解决了点云短暂消失导致 UI 状态乱跳的问题。
3. 使用滑动窗口特征，而不是单帧判断，符合跌倒检测的时间过程特征。
4. 使用高度分位数和速度分位数，比直接使用极值更抗离群点。
5. 支持空帧处理，目标消失后不会永远停留在上一帧。
6. 支持 ROI 边缘释放，能区分“原地消失”和“离开 ROI”。

## 25. 当前代码的局限

### 25.1 质心使用简单平均

ROI 内只要有杂散点，质心就可能偏移。后续可以使用：

```text
幅度加权质心
中值质心
DBSCAN 聚类后最大簇质心
按历史轨迹最近簇选择
```

### 25.2 单人假设较强

当前程序默认 ROI 内主要只有一个人体目标。如果多人同时进入 ROI，质心会变成多人点云的平均位置，跌倒特征也会被混合。

### 25.3 跌倒阈值依赖安装环境

雷达安装高度、俯仰角、点云高度定义、人体距离、地面反射都会影响 `H50`、`H90` 和速度特征。换一个安装位置后，阈值需要重新标定。

### 25.4 没有显式地面/墙面杂波管理

程序依赖下位机输出的点云质量。如果下位机在地面、墙面、风扇、窗帘等位置输出大量杂点，上位机的 ROI 质心和跌倒判断会受到影响。

### 25.5 没有轨迹层

当前只有 ROI 质心保持，没有完整目标跟踪轨迹。如果人体运动较快，或者点云断续，状态稳定性仍可能受影响。

## 26. 建议优化方向

### 26.1 增加离线回放模式

建议增加日志文件回放功能：

```bash
python main.py --offline log.txt
```

这样可以反复调试同一段跌倒数据，不必每次依赖实时串口。

### 26.2 增加参数配置文件

建议将参数从代码中拆到配置文件：

```text
config.yaml
```

例如：

```yaml
serial:
  port: COM7
  baudrate: 921600

roi:
  x_min: -1.5
  x_max: 1.5
  y_min: 0.0
  y_max: 3.0

fall:
  window_length: 30
  fall_drop_h: 0.22
  fall_v_mid: 0.50
```

这样不用每次修改源码。

### 26.3 增加点云绘制

当前只画 ROI 质心，不画原始点云。如果调试阶段想观察效果，建议增加：

```text
灰色：原始点云
蓝色：ROI 内点云
红色：跌倒后低姿态点云
黄色：边缘外壳点云
```

这样更容易判断 ROI、外壳区域和点云质量是否合理。

### 26.4 增加幅度加权质心

当前：

```python
x = mean(xi)
y = mean(yi)
z = mean(zi)
```

可以改为：

```python
w = clip(amplitude, lower, upper)
x = sum(w * xi) / sum(w)
y = sum(w * yi) / sum(w)
z = sum(w * zi) / sum(w)
```

但需要注意，幅度强点不一定就是人体主体，有时可能是金属物体或地面强反射。

### 26.5 增加跌倒后保持时间

在状态 3 确认跌倒后，可以加入最短保持时间，例如 3 秒或 5 秒。在这段时间内，除非出现明确恢复动作，否则不允许释放为无人。

这样可以减少“跌倒—无人—跌倒”之间的闪烁。

### 26.6 增加误报动作区分

容易与跌倒混淆的动作包括：

```text
快速坐下
弯腰捡东西
蹲下
躺到床上
儿童快速趴下
多人遮挡
```

建议新增特征：

```text
横向宽度变化
目标点云面积变化
高度下降持续时间
后期低姿态持续时间
速度方向一致性
轨迹连续性
```

## 27. 推荐仓库结构

如果准备上传 GitHub，建议结构如下：

```text
24G-Radar-Fall-Detection/
├── README.md
├── main.py
├── requirements.txt
├── config.example.yaml
├── docs/
│   ├── input_protocol.md
│   ├── fall_detection_algorithm.md
│   └── parameter_tuning.md
├── examples/
│   └── sample_log.txt
└── images/
    ├── roi_display.png
    └── state_machine.png
```

`requirements.txt` 内容：

```text
numpy
matplotlib
pyserial
```

## 28. 注意事项

1. 本项目不是医疗或养老安全认证系统，不能直接用于真实生命安全场景。
2. 跌倒检测阈值需要结合实际雷达安装高度、角度、房间环境和点云协议重新标定。
3. 当前版本适合单人 ROI 场景，不适合多人复杂交互场景。
4. 如果下位机点云质量不稳定，上位机状态机只能缓解，不能根本解决误检漏检。
5. 如果用于产品验证，必须构建标准跌倒数据集和非跌倒动作数据集进行统计评估。
6. 真实产品需要加入看门狗、异常重连、日志保存、离线回放、参数版本管理和误报分析工具。

## 29. 免责声明

本项目仅用于 24G 雷达点云显示、人体状态检测和跌倒检测算法学习验证。程序输出结果不具备医疗诊断、安全认证或强制报警依据。使用者应自行承担硬件安全、数据隐私、误报漏报和实际部署风险。
