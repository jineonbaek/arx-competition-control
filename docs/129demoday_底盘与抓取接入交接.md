# 129demoday 总控页：底盘与抓取接入交接

日期：2026-12-03（香港时间）

源码核对基线：`main / 1a5652d1fa5e6c648f2e6c9311c25df7af22b1e8`

适用对象：负责底盘导航、抓取感知与执行、总控联调的同学。

## 1. 先看这里

入口：<http://192.168.31.101:9983/129demoday.html>。

这个页面把两路相机、抓取结果、地图、任务启动/停止和日志放到一起；后端复用已有比赛任务编排器。它已经有导航和抓取接入口，接入时应沿用下面的适配器，不需要另外写一个网页状态机。

当前 Demo Day 场景是**从桌面的打印电池仓中取出打印电池**。D435 先找电池并引导右臂，D405 接手近距离抓取，之后交给携物导航与放置。

给两位负责同学的最短说明：

- **底盘同学**：重点看第 4、6、9 节。保持原导航交接服务和 ROS 底盘调度接口，准备包含 T1/T2 的路线；尤其确认抓取后的 200 mm 抽出能获得有效雷达位姿与扫描。
- **抓取同学**：重点看第 3、5、6、8 节。沿用 `GraspModule → BatteryTask`；D435 强制 Qwen 首次确认，D405 优先继承目标并本地重新定位，失败再调用自己的 Qwen 任务。
- **总控联调**：确认模块完成回执和控制权交接，不要把“请求已发出”“HTTP 202”或“Qwen 识别成功”当作机器人动作完成。

本次交接是对现有实现的说明，**不新增门控、容差、重试策略，也不修改原比赛任务和原 Plan F 的行为**。Demo Day 专用逻辑用 `mode='demoday'` / `pickup_flow='demoday'` 区分。

## 2. 页面、服务和代码的关系

```text
129demoday.html
  ├─ map.js：地图、整场任务按钮、导航交接和总控日志
  └─ demoday.js：两路相机、本轮识别结果、抓取工具结果和执行日志
       ↓ 同一个 9983 HTTP 服务
CompetitionTask：步骤顺序、控制权、任务身份、停止及异常处理
  ├─ NavigationSession → TaskClient → 127.0.0.1:9985 导航交接服务
  ├─ GraspModule → BatteryTask → BatteryFlowRunner → 感知/规划/执行后端
  ├─ CarryReceiptModule → 核实抓取已有的运输姿态完成回执
  └─ NavigationPlacement / ChassisReleaseModule → 放置与退出

底盘运动：任务持有者 → 已有 ROS 底盘客户端/调度器 → 硬件驱动
```

机器人主仓库：`/home/arx/arx-competition-control`。Windows 工作副本目前是 `D:\Documents\Thirdhand\.codex-129demoday`，仍在 `main`。

视觉运行环境仍保留在 `/home/arx/arx-vision-demo`；`vision/demo/` 的已部署源码已同步收入主仓库 `main`，运行目录和虚拟环境没有迁移。拉取 `main` 得到源码，不等于自动装好了模型权重、私有配置或硬件驱动。

| 要看/改什么 | 入口文件（相对仓库根目录） |
|---|---|
| 总控页面与布局 | `web/public/129demoday.html`、`web/public/css/demoday.css` |
| 相机、识别与抓取日志显示 | `web/public/js/demoday.js`、`web/public/js/grasp-task-view.js` |
| 总控按钮、地图与整场日志 | `web/public/js/map.js` |
| 后端模块装配 | `web/src/server.py` 的 `main()` |
| 整场步骤与模块协议 | `web/src/competition_task.py` |
| 抓取、运输回执适配 | `web/src/competition_modules.py` |
| 导航会话、到点通知和交接 | `web/src/navigation_session.py` |
| 路线命令与 ROS 观察中继 | `web/src/navigation_route.py`、`web/src/navigation_view.py` |
| 导航本机 HTTP 协议 | `navigation/polarbear_adapt/task_client.py`、`task_http.py` |
| 抓取任务配置、状态、网页结果 | `web/src/battery_task.py` |
| 抓取步骤与相机交接 | `agent/battery_flow.py`、`agent/perception_worker.py` |
| D435 引导的 D405 观察位规划 | `agent/demoday_observer.py` |
| 抓取抽出、运输与底盘短退 | `agent/battery_extract.py`、`agent/chassis_retreat.py` |
| 统一底盘客户端与调度 | `chassis_runtime/arx_chassis/`、`navigation/polarbear_adapt/chassis_command.py` |
| 放置与底盘入仓后松爪退出 | `web/src/navigation_placement.py`、`web/src/chassis_placement.py` |

## 3. 当前整场步骤：谁负责、何时交接

页面下拉框选 **demoday（D435 → D405）**，再从总控启动。

| 顺序 | 动作 | 所属模块/关键完成依据 |
|---|---|---|
| 1 | 核对待开始路线，登记导航作业 worker；预热视觉模型 | 总控 + `NavigationSession.prepare()` |
| 2 | 提前下发 Demo Day 升降目标 **5.52 rad**，准备左臂保持位与右臂避障位 | 总控 + 已有机构到位判断 |
| 3 | 导航至 T1 取电池工位并停稳 | `navigate_pick`；本轮 `point_1` 到访身份与交接状态有效 |
| 4 | D435 首次拍照、DINO 候选、Qwen 选择电池、SAM2 分割及深度粗定位 | 抓取 `head` 阶段；这里的目标仍是电池，不是电池仓 |
| 5 | 复用 D435 标定转换，计算目标基座粗位置，规划 D405 观察位 | `coarse_plan`；Demo Day 观察位规划器复用 Plan F 规划 |
| 6 | 按 Plan F 接近执行器把 D405 送到观察位 | `observer_execute`；沿用已有路径和到位检查 |
| 7 | D405 新拍照，优先关联 D435 目标并本地定位；本地/跟踪无法确认时再走 D405 Qwen 兜底 | `wrist`；不是把 D435 像素或分割掩码直接当作 D405 结果 |
| 8 | 电池 CAD 位姿、抓取几何、预抓规划、接近、重拍与精纠 | FoundationPose 与原 Plan F 链路 |
| 9 | 插入、闭爪、夹持确认 | 原 Plan F 执行与回执 |
| 10 | 底盘后退约 200 mm 抽出电池，并确认停车 | 抓取内部 `extract`；需要已有底盘定位/扫描及运动回执 |
| 11 | 右臂返回运输姿态 | 抓取内部 `carry`；形成 `CARRY_READY`；总控运输段核实该回执 |
| 12 | 交还 T1 作业控制，携物导航至 T2；总控下发升降到 0 rad | `navigate_place`；降升降与导航衔接由现有总控负责 |
| 13 | 按当前放置配置执行入仓、释放、退出与机械臂返回 | 放置及收尾模块，见下文 |

当前读取到的放置模式是 `lidar_special_point`：T2 到达后进入保存的放置预观察位并完成已有 J4 补偿，保持夹持；导航沿保存路线到特殊终点，前推 **0.30 SDK × 6 秒**并结束输出，再松爪、退回 T2、机械臂返回。SDK 值不是 m/s。该分支跳过 T2 视觉入仓/坐底检查，不能把第 5 段的旧“红框 A 口”文案理解为额外视觉验收。

若切换放置模式，具体入仓动作跟随原配置；这份文档不要求重写放置段。

## 4. 底盘同学：接现有导航交接，不直接接按钮

### 4.1 已有装配位置

`web/src/server.py` 已装配：

```python
navigation = NavigationSession(controller, RouteMailbox(...))
modules = {
    'navigate_pick': navigation.stage('point_1'),
    'navigate_place': navigation.stage('point_2'),
    'place': t2_placement,
}
# 当前底盘入仓配置还会接入 release_after_chassis。
```

`NavigationSession` 适配现有导航协议。路线中作业点的 `point_id` 需要按顺序是 `point_1`（T1）、`point_2`（T2）；中间可有普通路点或特殊路段。保留真实 `route_id`、`map_id` 和各点 ID，不要在网页侧编造坐标或手动伪造到点完成。

### 4.2 需要维持的两条通道

| 通道 | 当前接口 | 用途 |
|---|---|---|
| 作业交接 | 机器人本机 `http://127.0.0.1:9985` | worker 登记、心跳、到点作业、完成/失败回执 |
| 路线启动与显示 | `/pb/waypoints/*`、`navigation/state/` 中继 | 路线定义、开始、取消/清理及状态显示 |

本机交接 API：

| 请求 | 调用方与含义 |
|---|---|
| `GET /v1/state` | 只读核实导航/路线/worker/当前任务 |
| `POST /v1/worker` | `TaskClient.register()` 登记 `worker_id='battery'` 和作业点，取得令牌 |
| `POST /v1/heartbeat` | `NavigationSession` 按服务返回的租约持续保活 |
| `GET /v1/task` | 读取本轮到访任务 |
| `POST /v1/task` | 通过 `TaskClient.event()` 发 `accept`、`complete`、`fail`、`cancelled` 等已有事件 |

**9985 是本机接口，不是让队友浏览器从另一台电脑直接调用的公网服务。** `TaskClient` 已负责令牌、实例身份和请求。优先复用，不另起一个 worker 与总控争用。

交接过程：

```text
总控登记 worker → 总控启动原路线
  → 导航到 T1 并停稳 → 发布本轮到访 notified
  → 总控核对身份、转入作业控制 → accept
  → 抓取 + 抽出 + 运输姿态完成 → 释放作业占用
  → complete(control_released=True, navigation_ready=True)
  → 导航继续到 T2 → 对下一次到访执行同样的身份核对与作业交接
```

身份字段包括 `mission_id`、`visit_id`、`point_id`、`route_point_id`、`map_id`。网络重试沿用原请求身份，不能新建一次“到点任务”重跑已经完成的抓取。

### 4.3 地图显示与真实运动不是同一条证明

- 页面地图来自 `/pb/map`（`nav_msgs/OccupancyGrid`）。
- 路径来自 `/pb/path`（`nav_msgs/Path`）。
- 页面机器人箭头来自地图坐标系到 `base_link` 的 TF；通常是 `map → base_link`。
- 导航观察环境使用 `ROS_DOMAIN_ID=192`；底盘 ROS 输出通道使用 191，保持现有跨域组织。
- 有地图不等于导航已经能执行；有控制台在线也不等于底盘驱动、调度器及位姿均已就绪。

### 4.4 抓取后的后退特别需要共同联调

抓取段内部的 `ChassisRetreatStep` 已用 `WebChassis` 和统一调度链输出，沿原后退路线及停车判定执行。它还使用 `/pb/chassis_pose`、`/pb/scan`、`/localization/odometry` 和已有定位有效性检查；相应运行模式还需要底部标记/双光心健康反馈。

**所以：即使仅在自动抓取页测试、不走 T1/T2 导航，当前后退抽出仍不是一个不依赖定位的“盲发后退指令”。** 没启动雷达/定位时，可能已经夹到电池，但停在 `extract` 等待位姿，最后中断。既有后退实现跳过的是 costmap 碰撞检查，不是所有定位和传感器有效性检查。

底盘同学要提供的是：可用的调度/驱动、持续有效的定位与所需扫描、明确的输出结束与停车反馈。不要再额外启动一个直接写 SDK/CAN 的输出源，也不要用定时后退替换现有抽出判断。

## 5. 抓取同学：复用任务所有者和两个相机配置

### 5.1 已有装配与完成边界

```python
grasp = GraspModule(battery_task)
modules.update(pick=grasp, carry=CarryReceiptModule(grasp))
```

总控把 `competition_mode='demoday'` 传给抓取适配器；后者调用已有 `BatteryTask.start_owned(token, environment_clear, demoday=True)`。抓取子任务复用总控交下来的控制令牌，不重新争夺手动控制权。

`pick` 当前包含识别、规划、夹取、底盘抽出和右臂返回运输姿态；`carry` 是核实已有 `CARRY_READY` 回执。**不要在独立脚本完成一次抓取后，再让 `CarryReceiptModule` 凭空认领完成；也不要在总控运输段把已执行的运输动作重复发一遍。** 如果以后替换抓取实现，需同时适配它与运输回执模块的内部记录约定。

启动 9983 后端时需要启用现有 `--battery-policy` 配置；未提供该参数，`make_battery_task()` 返回 `None`，页面即使能打开，也没有抓取执行模块。沿用现场已部署的启动参数，不新造策略文件。

### 5.2 D435 → D405 交接到底继承了什么

- D435 首次使用自身图像，DINO 提候选，**强制 Qwen** 确认电池，SAM2 分割，结合深度转到基座粗位置。
- 该粗位置用于规划 D405 观察位，也作为 D405 本地目标关联的先验。
- D405 到观察位后**仍会采新图并进行本地检测、分割/关联**；继承的是目标身份和三维位置先验，不是 D435 的像素坐标、掩码或一张旧照片。
- 本地目标关联/跟踪能确认就继续；无法确认时才用 D405 专用 Qwen 兜底任务。现状不要求 D405 再强制调用一次 Qwen。
- 后续 FoundationPose、预抓、复测、精纠、闭爪、夹持确认、抽出与运输沿原 Plan F；不要引入 Plan A 的旧升降/关节到位规则。

### 5.3 配置去哪里改

`web/src/battery_task.py` 的 `DEMODAY_CAMERA_PROFILES` 提供两个默认相机配置。页面自定义/选中方案持久化位置是 `web/config/battery-recognition-profiles.json`。

| 相机 | 方案 | 参考图 | Qwen 调用时机 |
|---|---|---|---|
| D435 | `demoday-d435`，首次观察 | `demoday-d435-first` | 首次强制确认 |
| D405 | `demoday-d405`，近处观察兜底 | `demoday-d405-first` | 本地关联/跟踪失败时 |

当前共用的 DINO 提示词：

```text
battery pack . rectangular battery pack with a handle .
```

每个相机调用 Qwen 时提供自身视角的**完整参考图 + 由它裁剪的电池局部图**，另有当前待判断图像；图像标签与任务文字区分参考场景、参考局部和 CURRENT。参考实拍位于 `web/public/grasp-reference/`，参考 ID/裁剪定义见 `agent/battery_references.py`；图像消息标签支持在 `vision/demo/pipeline.py`。

Demo Day 升降目标默认 **5.52 rad**。Demo Day 参数面板已去掉右臂预观察 Z 输入；存量 API/通用策略中仍可能见到 `observer_z_mm`，不代表需要把这个旧参数重新加入 Demo Day 页面。不要为了清理字段顺便改原模式。

## 6. 若要接自己的实现，遵守已有模块协议

优先改现有适配器连接的内部实现；确实要替换模块时，在后端进程装配处接入，不能靠网页注册一个运动执行器。

每个模块实现四个方法：

| 方法 | 当前总控期待 |
|---|---|
| `start(context)` | 启动本次动作一次，立即或较快返回状态字典；耗时执行放入原工作线程/后端 |
| `inspect(context)` | 查询同一任务的真实进度/完成回执；不能借查询再次启动动作 |
| `stop(context)` | 实际停止并核实停止结果，成功返回 `{'stopped': True}` |
| `resume(context)` | 仅恢复被明确支持的原任务；没有恢复能力就明确报错，不能从头重放 |

总控约每 0.1 秒轮询 `inspect()`。模块执行状态允许 `accepted`、`running`、`completed`、`failed`、`stopped`、`unknown`；`accepted`/`running` 继续轮询，其他为本轮结果。

```python
# 返回结构示意，不是用于直接驱动硬件的代码。
{'status': 'running', 'reason': '等待原任务执行回执'}
{'status': 'completed', 'run_id': '原任务编号'}  # 仅在已有完成依据成立后
{'status': 'failed', 'reason': '明确失败原因'}
{'status': 'unknown', 'reason': '无法确认原动作是否完成，需核实'}
```

常用 `context` 字段：

| 字段 | 含义 |
|---|---|
| `run_id` | 整场任务 ID，通常 `competition-...` |
| `stage` / `request_id` | 当前步骤和该步骤请求 ID，通常 `整场run_id:步骤名` |
| `competition_mode` | `demoday` / `stable` / `fast` |
| `controller` / `token` | 原控制器与当前作业运动令牌 |
| `competition_token` | 整场控制权租约 |
| `cancelled` | `threading.Event`，后台任务必须响应停止 |
| `environment_clear` | 沿用总控作业区确认 |

导航模块显式声明 `navigation=True`，总控才会按导航方式交还机构控制权；普通抓取模块不要设置它。`CompetitionTask.register()` 只接受既有五个主步骤，当前底盘入仓的收尾模块由装配字典另外接入。

`execution_unknown` 是未取得明确执行完成回执，**不能当成功**，也不能换个请求 ID 重发动作。总控已有恢复逻辑里的 Qwen 只选择已注册恢复任务，不生成轨迹；视觉 Qwen 选电池也不生成机械臂路径。

## 7. 前端接口：复用即可

| 接口 | 页面用途 |
|---|---|
| `GET /api/navigation-view` | 地图、TF、路径，以及其中 `competition` 总控快照，约 1 秒一次 |
| `GET /api/competition-task` | 单独读取总控快照 |
| `POST /api/competition-task` | 总控开始、停止、检查后继续；由 `map.js` 发起 |
| `GET /api/battery-task` | 抓取状态、阶段、设置和执行日志，约 1 秒一次 |
| `GET /api/battery-task/result?after=<revision>` | 同轮识别、规划与工具结果；未改变时返回 `unchanged` |
| `GET /camera-live/d435.json`、`d405.json` | 画面元数据，约 0.5 秒一次；按已有相机路径/新鲜度逻辑取图 |

总控启动请求结构（仅说明字段；不要把示例自动执行）：

```text
POST /api/competition-task
{
  "action": "start",
  "request_id": "本次操作唯一编号",
  "expected_epoch": 当前总控快照的command_epoch整数,
  "environment_clear": true,
  "mode": "demoday"
}
```

停止只传 `action='stop'` 和 `request_id`；继续传 `action='continue'`、`request_id`、最新 `expected_epoch`、`environment_clear`，沿用原任务模式。浏览器走现有会话与同源请求。网络超时后先读状态，确认原请求结果，避免重复启动。

总控页和自动抓取详情页共用同一个抓取任务所有者；整场运行期间不要从自动抓取页另开一轮抓取。`competition-...` 与 `run-...` 是整场/抓取两个编号，不能因为编号不同就认为它们互不占用。

服务空闲时，`GET /api/competition-task` 的 `mode` 可能仍是默认 `stable`；实际新任务模式由页面启动请求中的 `mode='demoday'` 决定。

## 8. 日志与可视化结果怎么接

页面右侧有三类输出：

| 输出 | 数据来源 | 适合查看 |
|---|---|---|
| 抓取计划与工具结果 | `BatteryTask.result().tool_results` | 识别、观察位、FoundationPose、运动规划、执行回执详情 |
| 实时执行日志 | `/api/battery-task` 的 `logs` | `time`、`event`、`data` 组成的抓取过程 |
| 任务与异常恢复记录 | 总控快照的 `logs` | 子任务启动/完成、停止、恢复及整场控制权 |

抓取日志示例结构：

```json
{"time": 1796310000.0, "event": "demoday_observer", "data": {"name": "D405 观察位到位"}}
```

时间是 Unix 秒，界面按浏览器本地时间显示。抓取日志通过已有 `RunStore.event()` 写入；整场日志由 `CompetitionTask._save()` 写入。不要在每次查询时生成新时间戳或重写已完成步骤。

实时执行日志已支持滚动、选中文字和“复制日志”；同轮未变化的内容不重绘，追加时保留选区/滚动位置。新增事件尽量沿用现有渲染器，必要时只补 `executionNames` / `toolNames` 的中文名称。

识别输出应保持 `observations.d435`/`head` 与 `observations.d405` 各归各自相机。D435 栏只显示 D435 结果；不要用 D405 的最新识别结果覆盖它。

落盘记录：

- 整场：`agent/competition-runs/<competition-run-id>/state.json`、`events.jsonl`。
- 抓取：`agent/runs/<run-id>/state.json`、`events.jsonl`，以及该轮的观察/规划/执行文件。
- 导航中继：`navigation/state/` 中的状态、命令与回执文件。

报错交接至少带：整场 ID、抓取 ID、发生时间、当前阶段、完整 `reason`、相应执行回执。截图能显示现象，源日志才能区分视觉失败、规划失败、驱动拒绝和完成回执缺失。

## 9. 联调顺序与当前未完成项

### 9.1 建议沿用的启动与检查入口

1. 在机器人端使用现有“一键启动与自检”（`scripts/start-console.py`），检查左右臂、升降/底盘、相机及独立调度器。它与导航启动是不同入口。
2. 底盘调度器对应用户服务 `arx-chassis-scheduler.service`；硬件驱动是否在线、是否绑定，以自检和实时状态为准。只启动调度器不等于启动硬件。
3. 雷达与导航沿用机器人桌面的“雷达开关”“导航一键启动”。导航入口为 `navigation/desktop/start_navigation.sh navigation`；按原流程初始化并加载现场地图、准备路线，不要在机构运动中重新初始化融合。
4. 在导航端准备 T1/T2 和需要的特殊路线，再开总控页，选 demoday，确认相机/地图/任务状态；沿已有作业区确认启动。

以下是机器人终端上的**只读检查**，不会登记 worker 或发送运动命令：

```bash
cd /home/arx/arx-competition-control
git rev-parse --short HEAD
systemctl --user is-active arx-chassis-scheduler.service
python3 navigation/polarbear_adapt/task_client.py
```

9983 的任务 GET 接口也需要网页会话，直接裸 `curl` 可能返回 403。以下只读脚本先打开总控页取得会话，再读取状态（不发任何 POST）：

```python
import http.cookiejar
import json
import urllib.request

base = 'http://127.0.0.1:9983'
client = urllib.request.build_opener(
    urllib.request.HTTPCookieProcessor(http.cookiejar.CookieJar()))
with client.open(base + '/129demoday.html', timeout=8):
    pass
for path in ('/api/competition-task', '/api/battery-task', '/api/navigation-view'):
    with client.open(base + path, timeout=8) as response:
        data = json.load(response)
    print(path, json.dumps(data, ensure_ascii=False, indent=2))
```

### 9.2 各方联调交付物

| 联调项 | 负责方给出的证据 |
|---|---|
| 导航到 T1 后停稳并交给抓取 | 同轮到访身份、作业通知、`accept`，以及控制占用交接 |
| D435 引导、D405 抓取 | 两路本轮结果、D435 的 Qwen 选择、D405 的本地继承或兜底记录 |
| 夹取后抽出 | 底盘运动回执、有效位姿/扫描、抽出完成和停车记录 |
| 携物导航前状态 | `CARRY_READY`、作业占用释放、T1 `complete` |
| T2 放置与退出 | 当前放置模式对应回执、末点前推结束、松爪/退回/机械臂返回记录 |
| 中途停止 | 相关模块停止结果与控制权释放；不能只看页面按钮变灰 |

这些是核对现有实现的联调清单，不要求再添加新的程序门控或修改判定阈值。

### 9.3 本次交接时的只读观测

2026-12-03 编写时访问了部署页及三个 GET 状态接口：

- `129demoday.html` 返回 HTTP 200，总控快照是 `idle`，主要模块均显示已连接。
- 导航 `route.available=false`，9985 交接服务显示 `Connection refused`，定位 TF 暂不可用。因此本次没有验证整场路线可执行。
- 抓取页保留上一轮 `run-20261203T151507Z-2b23b298`，状态 `needs_attention`、阶段 `extract`，原因指向抓取后退定位不可用。这个旧记录不代表现在正在执行，也不证明整场总控完成。

**本次文档工作没有启动任务、重启驱动或触发机器人运动。** 后续现场状态可能变化，联调前重新读取，不把上述快照当作永久设备状态。

## 10. 改动协作约定

- 以 `main` 为同步入口，先核对当前提交；只提交负责模块的源码和必要配置。
- 当前仓库已有现场状态、相机输出和其他未提交修改，保留它们，避免用整仓覆盖来部署。
- 模型权重、私有 Qwen 配置、标定/现场策略和实际 ROS 构建环境按现有机器配置使用，不从截图或示例重新猜值。
- 前后端字段有变化时一起核对总控页和自动抓取详情页；协议保持不变时优先只改模块内部。
- 需要部署重载时，先确认任务已结束、控制权已释放；这份文档本身不需要重载服务。

验收目标是能从总控页完成并记录一次**T1 到点 → D435/D405 抓取 → 底盘抽出 → 运输交接 → T2 放置退出**，每一步都有当前轮次的真实完成依据。
