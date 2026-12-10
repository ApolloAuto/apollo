
该用户手册旨在帮助用户完成使用制作好的local_map地图进行slam融合定位

## 前提条件

1. 在aarch64_jammy安装apollo11.0pro环境.
2. 完成车辆传感器驱动配置.
3. 完成雷达外参标定.
4. 完成高精地图+local_map地图制作

# 使用 SLAM 定位

`slam_local` 把车载雷达采集的实时点云与地图中的定位特征对齐，再结合 IMU 和 GNSS 数据，持续输出车辆的位置和朝向。 **如果已有带定位特征的已发布高精地图，可以直接在 Dreamview Plus（DV）选图并启动定位，不需要重新录包或建图。** 

开始前，确认车辆在地图的定位特征覆盖范围内，当前车型的传感器已按[环境配置](环境配置.md)接入。DV 能画出车道，不代表这张地图带有 SLAM 定位特征；选用地图时，要确认它带有对应场地的 `local_map/`，并且两者使用同一坐标基准。只有缺少配套地图、需要自行准备时，才参考[定位地图制作](定位地图制作.md)。

## 1. 在 Dreamview Plus 选图并启动

1. **选择地图。** 打开 DV，切到「Vehicle Test」模式，在地图列表选择要使用的已发布高精地图。例如，园区地图 `park_east_hd_v01` 在本例中显示为 `Park East Hd V01`。这里选的是发布后的地图，不是在「地图编辑」里打开底图。只换图时，不需要改配置文件。

![](images/usage_1.png)
2. **检查传感器。** 启动所需驱动，在 DV 的「终端」面板运行 `cyber_monitor`。确认当前车型的点云、IMU、GNSS 定位和 GNSS/INS 里程计通道正在更新。如果启用了轮速或驻车判断，也要确认 `/apollo/canbus/chassis` 有数据。

![](images/usage_2.png)
![](images/usage_3.png)
3. **开启定位。** 在模块面板确认 `RtkLocalization` 已关闭，避免它与 SLAM 同时发布位姿。先开启 `Transform`，再开启 `SlamLocalization`。换图后，检查驱动和模块开关是否仍处于开启状态；如果已停止，按上述顺序重新开启。

![](images/usage_4.png)
如果用录包代替实车输入，只回放所需的传感器和底盘通道，不回放旧的 `/apollo/localization/pose`、`/tf` 或 `/tf_static`。`/apollo/sensor/gnss/odometry` 是 GNSS/INS 的输入，应保留。回放时不要让实车驱动同时向相同通道发送数据。

## 2. 确认位姿由 SLAM 发布

在 DV 的「终端」面板中运行 `cyber_monitor`（如果已打开，则继续使用），找到 `/apollo/localization/pose`，展开 `header`，检查两项：

|字段|应看到什么|
|:---|:---|
|`module_name`|为 `SLAM_localization`。这是消息里的模块名，与 DV 开关 `SlamLocalization` 的拼写不同。|
|`timestamp_sec`|持续更新。只有一条消息或时间戳停在最后一帧，都不能说明定位还在输出。|

![](images/usage_5.png)
这两项用来确认消息来源和输出是否持续。DV 上的车标会动，并不能代替消息来源检查；收到 SLAM 位姿也不代表每一帧都用了激光匹配。确认消息正常后，再按第 4 节检查车辆在地图上的位置和朝向。

## 3. SlamLocalization在后台启动什么

DAG 是 Apollo 的组件启动清单。按本例车型的「Vehicle Test」模式配置，DV 开启 `SlamLocalization` 时，会在同一个定位进程中加载 `/apollo/modules/slam_local/dag/` 下的三个 DAG。它们在定位流程中各有分工，不需要在终端逐个启动。

![](images/usage_6.png)
### laser_odometry.dag：整理点云，准备匹配初值

`LaserOdoMetryNode` 读取点云和 IMU 数据，过滤无效点，并根据静态坐标变换将点云转换到 IMU 坐标系。已有可用的融合位姿时，它也会读回该位姿，给后续匹配提供起始位置和朝向。处理结果通过 `liorf/deskew/cloud_info` 送给地图匹配组件。

### localization_mapping.dag：把当前点云匹配到已有地图

`MapOptimization` 读取 DV 所选地图附带的 `local_map/`，把处理后的点云与地图中已有的关键帧和点云特征对齐。匹配得到的激光位姿通过 `liorf/mapping/odometry` 送给融合组件。虽然文件名中有 `mapping`，这里是在已有地图中定位，不会重新建图。

### laser_multiscan_registration.dag：融合并发布车辆位姿

`MultiScanRegistrationNode` 启动 `IMUPreintegration` 和 `TransformFusion`。前者用 IMU 数据估计车辆的短时运动；后者结合运动估计、地图匹配得到的激光位姿以及 GNSS 提供的位置参考，向 `/apollo/localization/pose` 发布融合位姿。点云处理组件也会读取这份结果，作为下一次匹配的参考。

### 为什么要先开 Transform

`Transform` 是独立的开关。它加载 `/apollo/modules/transform/dag/static_transform.dag`，通过 `/tf_static` 提供雷达、IMU 和车辆定位参考点之间的固定坐标关系。这些关系描述的是传感器装在哪里、朝向哪里，点云处理和位姿融合都需要它们，因此先在 DV 开启 `Transform`，再开启 `SlamLocalization`。

## 4. 启动后确认定位结果

确认 `/apollo/localization/pose` 持续更新且来源为 `SLAM_localization` 后，先在 DV 上对照车辆的实际位置和车头方向。比如车辆停在园区东侧入口时，车标应出现在对应的入口，朝向应与车头一致。如果条件允许，在有人看护的安全场地内人工低速驶过一小段直道和一个转弯，确认车标随车辆移动，转向与实际一致，没有明显跳到附近道路上。

这一步是使用前的基本检查，不是精度验收。如果车标的位置或朝向明显不符，应先停下来排查，不能仅凭模块已开启就判断定位可用。

## 5. 常见问题

|现象|先查什么|
|:---|:---|
|找不到要用的地图|确认地图已经「发布」，而不是只在「地图编辑」中保存了草稿。刷新 DV 后，检查地图列表里显示的名称。|
|没有位姿，或时间戳不再更新|确认驱动、`Transform` 和 `SlamLocalization` 都已开启。在 `cyber_monitor` 中检查点云、IMU 和 GNSS 输入是否有更新；再确认当前地图带有定位特征，车辆在特征覆盖范围内。|
|位姿来源不对或来回变化|确认 `RtkLocalization` 已关闭，回放的录包没有向 `/apollo/localization/pose` 发布旧位姿。|
|位姿持续更新，但车标明显偏离实际位置或朝向|先核对是否选错地图，地图与定位特征是否来自同一场地并使用同一坐标基准。如果更换过雷达或调整过安装位置，再按[环境配置](环境配置.md)核对点云通道、雷达坐标系和静态坐标变换。|

排查后，回到第 2 节确认位姿来源和更新时间，再到 DV 对照实际位置与朝向。日常换图也按同样的方法检查，不需要重新建图或修改传感器参数。