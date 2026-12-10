# kuka_arctech_ws

面向 KUKA ArcTech（KSS 8.x / ArcTech Advanced 3.8）的 ROS 2 Humble / C++17 工作区。`kuka_arctech_adapter`（B 组）接收上位系统（A 组）下发的 `AtomicInstruction` 原子指令序列，完成语义映射、KUKA 边界与工艺时序校验、黄金模板 `SRC/DAT` 实例化、静态安全门检查与 SHA-256 清单生成，并通过可插拔的 `IKrcTransport`（`Mock` / `Manual` / 预留 `Verified`）执行或导出程序包、回传全量逐步结果。

---

## 一、工作区目录结构

```text
kuka_arctech_ws/
├── build.sh                                    # 一键 colcon --symlink-install 构建脚本
├── run_manual.sh                               # 一键启动 Manual 人工导出模式 Adapter 脚本
├── run_sim_a.sh                                # 一键启动 sim_A 测试发单客户端脚本
├── src/
│   ├── atomic_adapter_interfaces/              # [契约层] A/B 组冻结 ROS 2 通信接口定义
│   │   ├── msg/AtomicInstruction.msg           #   单步原子指令消息
│   │   ├── msg/BackendStatus.msg               #   后端周期状态消息
│   │   ├── action/ExecuteBackendJob.action     #   作业执行 Action (Goal / Result / Feedback)
│   │   └── srv/StopBackendJob.srv              #   紧急/主动停止服务
│   │
│   ├── kuka_arctech_adapter/                   # [核心层] B 组 KUKA ArcTech 适配器包
│   │   ├── include/ & src/                     #   仅顶层保留节点入口，其余按 6 个子目录分层组织
│   │   │   ├── adapter_node.*                  #     [顶层入口] ROS 2 组件节点：单作业互斥槽位、状态广播、停机锁槽恢复
│   │   │   ├── common/                         #     [公共定义] 仅头文件：无上层依赖的数据契约与常量
│   │   │   │   ├── error_code.h                #       11 个内部 KA_* 错误码枚举，及到对外 B_* 错误码的映射
│   │   │   │   ├── job_ir.h                    #       内部中间表示 (KukaArcTechJobIR) 与各步载荷结构
│   │   │   │   └── status_constants.h          #       程序状态/电弧状态/步骤终态/Action 终态字符串常量
│   │   │   ├── config/                         #     [配置模块] 每个配置文件一个结构体 + 加载函数，配置非法时节点启动失败
│   │   │   │   ├── validator_config.*          #       vali_config 结构体、validator.json 加载（含 A1~A6 / E1~E6 软限位）
│   │   │   │   └── mapper_config.*             #       MapperConfig 结构体、mapper.json 加载（本体轴映射 + E1~E6 外部轴双表校验）
│   │   │   ├── frontend/                       #     [前端解析] 输入校验与语义映射
│   │   │   │   ├── job_validator.*             #       双阶段校验器：Goal 外层校验 + IR 限位/外部轴契约(AX-T01~06)/时序/白名单校验
│   │   │   │   └── semantic_mapper.*           #       语义映射器：AtomicInstruction JSON -> KukaArcTechJobIR（含外部轴 SI->KRL 换算）
│   │   │   ├── compiler/                       #     [编译检查] KRL 代码生成与离线安全门
│   │   │   │   ├── template_engine.*           #       模板引擎：白名单占位符渲染生成 KRL .src / .dat（含 E6AXIS/E6POS 外部轴实值）
│   │   │   │   ├── weld_recipe_loader.*        #       焊接工艺配方加载器：解析 weld_recipes.json 生成 *_WDAT 声明
│   │   │   │   └── static_checker.*            #       静态检查器：语法/成对指令/未验证模板安全门 + 含外部轴快照的 Manifest 生成
│   │   │   ├── runtime/                        #     [运行传输] 执行状态机与控制器通信抽象
│   │   │   │   ├── program_executor.*          #       作业执行编排器：只读分流、PLC 焊缝握手、超时/取消与结果汇总
│   │   │   │   ├── krc_transport.h             #       控制器传输抽象接口 (IKrcTransport) 与 TransportMode 枚举
│   │   │   │   ├── mock_krc_transport.*        #       Mock 仿真后端（联调与故障注入单测）
│   │   │   │   └── manual_krc_transport.*      #       Manual 人工兜底后端（原子落盘导出至 output/）
│   │   │   └── utils/                          #     [通用工具] 无业务状态算法与旁路诊断库
│   │   │       ├── json_config.*               #       与业务无关的 JSON 配置严格读取：类型检查、多级键、未知字段报错
│   │   │       ├── krl_utils.*                 #       KRL 程序名/轴槽位/外部轴 SI<->KRL 换算、注释清洗、CRLF 与数值格式化
│   │   │       ├── package_path.*              #       ROS 2 包 share 目录与本地路径回退解析
│   │   │       ├── pose_conversion.*           #       ROS 米/四元数 <-> KUKA 毫米/ZYX 欧拉角互转
│   │   │       ├── wire_status.*               #       ROS 2 通信边界对外状态与模式枚举转换
│   │   │       ├── result_json.*               #       统一组装契约要求的 result_json / step_results / V2.10 1.1.0 外部轴证据
│   │   │       ├── sha256.*                    #       生成 .src / .dat 的 SHA-256 指纹
│   │   │       ├── time_utils.*                #       UTC ISO-8601 毫秒时间戳格式化
│   │   │       ├── debug_recorder.*            #       异步后台写入 debug/*.jsonl 全链路通信审计日志
│   │   │       └── terminal_color.h            #       终端日志 ANSI 状态配色常量
│   │   │
│   │   ├── config/                             #   运行期外部配置（热修改无需重编）
│   │   │   ├── mapper.json                     #     程序名前缀、工具/基座/WDAT/本体轴映射表及 E1~E6 外部轴双表标定（默认开启 E1/E2）
│   │   │   ├── validator.json                  #     本体/外部轴软限位、笛卡尔限位、程序名上限、最大速度加速度及 WDAT/通道白名单
│   │   │   └── weld_recipes.json               #     AS/AW/AC/WV_WDAT 焊接工艺参数组与起收弧覆盖配置
│   │   ├── templates/kss8_arctech38/           #   KRL 黄金模板库
│   │   │   ├── dry_run_motion/                 #     已验证纯运动/空跑黄金模板 (verified_on_krc: true)
│   │   │   └── straight_weld/                  #     实焊草稿模板 (Arc_On/Arc_Off + *_WDAT，verified_on_krc: false)
│   │   ├── launch/kuka_arctech_adapter.launch.py
│   │   └── test/test_kuka_arctech_adapter.cpp  #   自动化单元测试套件（25 个用例，含 KA-T01 ~ KA-T09 与 AX-T01 ~ AX-T07）
│   │
│   └── sim_A/                                  # [测试端] 模拟 A 组客户端包（详见 src/sim_A/README.md）
│       ├── config/*.json                       #   8 组单步/多步预设作业样例
│       ├── include/ & src/sim_a_node.*         #   SimANode Action Client 组件节点
│       └── launch/sim_a.launch.py
│
├── docs/hardware_integration.md                # 真机接入清单：模拟数据、待实现项与上真机前要修的问题
├── output/                                     # [运行期生成] Manual 模式导出的 .src/.dat/manifest (gitignored)
└── debug/                                      # [运行期生成] DebugRecorder 记录的 JSONL 通信日志 (gitignored)
```

---

## 二、系统架构与模块间关系

### 1. 模块协作拓扑图

```mermaid
flowchart TB
    subgraph GroupA["A 组上位编排层 / 测试客户端"]
        SimA["sim_A (SimANode)<br/>config/*.json"]
    end

    subgraph Contract["ROS 2 冻结通信契约 (atomic_adapter_interfaces)"]
        Act["Action: /adapter/kuka_arctech/execute_job<br/>(ExecuteBackendJob)"]
        Srv["Service: /adapter/kuka_arctech/stop_job<br/>(StopBackendJob)"]
        Top["Topic: /adapter/kuka_arctech/status<br/>(BackendStatus, 默认 5Hz)"]
    end

    SimA -->|"发送 Goal / Cancel"| Act
    Act -->|"Feedback / Result"| SimA
    SimA -.->|"请求急停/重试解锁"| Srv
    Top -.->|"状态订阅"| SimA

    subgraph Adapter["B 组核心包 (kuka_arctech_adapter)"]
        Node["AdapterNode<br/>单作业槽位互斥 · 工作线程管理 · KA_STOP_FAILED 锁槽保护"]

        Act <--> Node
        Srv <--> Node
        Node --> Top

        subgraph Pipeline["编译与安全校验流水线"]
            ValGoal["1. JobValidator::validate_goal<br/>外层字段与空指令检查"]
            Mapper["2. SemanticMapper::map<br/>JSON 解析 · 单位/位姿转换 · 生成 KukaArcTechJobIR"]
            ValIR["3. JobValidator::validate_ir<br/>限位 · 速度 · 起收弧成对 · WDAT 白名单校验"]
            QueryGate{"纯只读查询?<br/>is_read_only_query_job<br/>(仅含 WLD-024)"}
            Tpl["4. TemplateEngine::render<br/>按黄金模板渲染 .src / .dat"]
            Check["5. StaticChecker::check<br/>KRL 语法/残留占位符/安全门检查<br/>计算 SHA-256 生成 artifact_manifest.json"]
        end

        Exec["6. ProgramExecutor::execute<br/>逐步推进 · PLC seam_id 握手 · 超时监控 · 停机收敛"]

        subgraph Transports["控制器传输抽象层 (IKrcTransport)"]
            ITrans["IKrcTransport (抽象接口)"]
            MockT["MockKrcTransport<br/>内存仿真执行 · 支持故障注入"]
            ManualT["ManualKrcTransport<br/>原子写入 output/AI_xxx/<br/>返回 WAITING_OPERATOR"]
            VerT["VerifiedKrcTransport<br/>(预留真机 KRC / PLC 通信)"]
        end

        subgraph Configs["配置与黄金模板资产"]
            CfgV["config/validator.json"]
            CfgM["config/mapper.json"]
            CfgW["config/weld_recipes.json"]
            Tpls["templates/kss8_arctech38/*"]
        end

        subgraph Utils["通用支撑层 (utils/)"]
            UKrl["krl_utils / package_path / time_utils<br/>KRL 清洗校验 · 路径解析 · UTC 时间戳"]
            UPose["pose_conversion<br/>米/四元数 ↔ 毫米/欧拉角"]
            UJson["result_json<br/>组装契约 JSON 结果"]
            USha["sha256<br/>文件指纹计算"]
            UDebug["DebugRecorder<br/>异步落盘 debug/*.jsonl"]
        end
    end

    Node --> ValGoal --> Mapper --> ValIR --> QueryGate
    QueryGate -->|"是（跳过模板与部署）"| Exec
    QueryGate -->|"否（运动 / 焊接作业）"| Tpl --> Check --> Exec

    Exec --> ITrans
    Node -.->|"周期读取连接状态 / 锁槽重试 stop"| ITrans
    ITrans <|.. MockT
    ITrans <|.. ManualT
    ITrans <|.. VerT

    CfgV -.-> ValGoal
    CfgV -.-> ValIR
    CfgV -.-> Check
    CfgM -.-> Mapper
    CfgW -.-> Tpl
    Tpls -.-> Tpl

    Mapper -.-> UPose
    Tpl -.-> UKrl
    Check -.-> UKrl
    UJson -.-> UPose
    Node -.-> UJson
    Exec -.-> UJson
    Check -.-> USha
    Node -.-> UDebug
```

### 2. 各模块职责与数据交接表

| 层级 | 模块 | 输入 | 输出 | 关键依赖 / 外部配置 |
| --- | --- | --- | --- | --- |
| **顶层节点入口** | `AdapterNode` (`adapter_node.*`) | Action `Goal` / `Cancel`、`StopBackendJob` 请求 | Action `Feedback` / `Result`、200ms `BackendStatus` | 持有单槽位 `active_job`，串联后续全部组件；旁路调用 `utils::DebugRecorder` 与 `utils::make_rejected_result_json` |
| **公共定义 (`common/`)** | `error_code` / `job_ir` / `status_constants` | — | 标准 `ErrorCode`、`KukaArcTechJobIR`、状态字符串常量 | 纯头文件契约定义，无上层业务依赖 |
| **配置模块 (`config/`)** | `load_validator_config` / `load_mapper_config` | 配置文件路径 | `vali_config` / `MapperConfig` | 基于 `utils::ConfigNode` 严格读取；文件缺失、解析失败、类型错误、未知字段或取值不合理时抛 `utils::ConfigError`，节点构造失败退出 |
| **前端解析 (`frontend/`)** | `JobValidator` | 原始 `Goal` 或 `KukaArcTechJobIR` | `ErrorCode`（通过为 `OK`，拒绝为 `KA_JOB_INVALID`） | 使用 `vali_config`（[`validator.json`](src/kuka_arctech_adapter/config/validator.json) 的 `A1~A6` / `E1~E6` 软限位、速度阈值、`seam_id` 上限与白名单），校验 `ROB-010` 轴名映射及 V2.10 外部轴准入规则（`AX-T01 ~ AX-T06`） |
| **前端解析 (`frontend/`)** | `SemanticMapper` | `ExecuteBackendJob::Goal`（含各 `*_json` 字符串） | 结构化中间表示 `KukaArcTechJobIR` | 使用 `MapperConfig`（[`mapper.json`](src/kuka_arctech_adapter/config/mapper.json)，`max_program_name_length` 由节点从 `validator_config` 同步注入）；完成笛卡尔位姿换算及外部轴 `q_krl = direction * scale * q_si + offset` 换算 |
| **编译检查 (`compiler/`)** | `TemplateEngine` / `weld_recipe_loader` | `KukaArcTechJobIR` | `ProgramPackage`（内存中的 `.src` 与 `.dat` 文本） | 读取 [`templates/kss8_arctech38/`](src/kuka_arctech_adapter/templates/kss8_arctech38) 黄金模板，向 `.dat` `E6AXIS`/`E6POS` 写入 `E1~E6` 原生实值（未配置槽位保持 `0.0`），实焊作业动态加载 [`weld_recipes.json`](src/kuka_arctech_adapter/config/weld_recipes.json) 生成 `Arc_On` / `Arc_Off` 与 `*_WDAT` 声明 |
| **编译检查 (`compiler/`)** | `StaticChecker` | `ProgramPackage` + `KukaArcTechJobIR` + 当前传输模式 | 填充 `artifact_manifest_json` 或返回 `KA_STATIC_CHECK_FAILED` | 与 `JobValidator` 共用节点加载的同一份 `vali_config`（`wdat_allowlist`、程序名长度上限）；调用 `utils::sha256_hex`；记录生效的外部轴绑定摘要；拦截非 Mock 模式下的未验证模板 |
| **运行传输 (`runtime/`)** | `ProgramExecutor` | `KukaArcTechJobIR` + 可选 `ProgramPackage` + `stop_requested` 原子标志 | `ExecutionResult`（终态、错误码、完整 N 条 `step_results`） | 独占调用 `IKrcTransport` 的部署/启停/焊缝握手接口；调用 `utils::result_json` 构造逐步证据 |
| **运行传输 (`runtime/`)** | `IKrcTransport` | 部署包、启停命令、`seam_id` 许可请求 | `DeployResult` / `CommandResult` / `SeamHandshakeResult` | `MockKrcTransport`（仿真执行）与 `ManualKrcTransport`（`.tmp` + `rename` 原子导出至 `output/`） |
| **通用工具 (`utils/`)** | `utils/*` | 位姿结构体、字节流、执行步骤、ROS 通信事件 | 欧拉角/四元数、SHA-256 字符串、JSON 文本、`debug/*.jsonl` | 纯算法或独立后台日志队列，不反向耦合前端或执行状态机 |

### 3. 关键并发与安全机制

1. **单作业互斥与停机锁槽保护**：`AdapterNode` 同一时刻只允许一个 `active_job` 运行。若取消或超时停机时底层 `stop_program()` 未确认成功（包括断连 `KA_KRC_UNREACHABLE`），统一收敛为 `KA_STOP_FAILED` 并**锁定作业槽位**、持续广播故障码，直到运维或上位通过 `/adapter/kuka_arctech/stop_job` 重试停机确认成功后才释放槽位接收新任务。
2. **双路径分流**：纯 `WLD-024`（`welder.measure.get_process`）作业由 `is_read_only_query_job()` 识别，直接跳过黄金模板渲染与 KRL 静态检查，避免无意义的运动文件生成。
3. **未验证模板硬安全门**：实焊模板 `straight_weld` 当前标记为 `verified_on_krc: false`，`StaticChecker` 会在所有非 `MOCK` 模式下强制拦截，防止未经真机验证的焊接指令流出到控制器。

---

## 三、ROS 2 通信接口与支持能力

### 1. ROS 2 接口清单

节点内部使用相对 ROS 名称（`adapter/kuka_arctech/...`）注册接口：默认根命名空间 `/` 下解析为 `/adapter/kuka_arctech/...`，多机器人场景可通过 `--ros-args -r __ns:=/robot1` 按台隔离为 `/robot1/adapter/kuka_arctech/...`。

| 类型 | 名称（默认 `/` 命名空间） | 接口定义 | 说明 |
| --- | --- | --- | --- |
| Action | `/adapter/kuka_arctech/execute_job` | `atomic_adapter_interfaces/action/ExecuteBackendJob` | 提交单条或多步原子指令作业，回传实时 `Feedback`、`artifact_manifest_json` 与包含全量 N 条 `step_results[]` 的 `result_json` |
| Topic | `/adapter/kuka_arctech/status` | `atomic_adapter_interfaces/msg/BackendStatus` | 默认 200ms（5 Hz，可通过 `status_period_ms` 配置）周期发布控制器连接状态、当前运行模式、焊缝/电弧状态与故障码 |
| Service | `/adapter/kuka_arctech/stop_job` | `atomic_adapter_interfaces/srv/StopBackendJob` | 请求停止指定作业；发生 `KA_STOP_FAILED` 锁槽时通过本服务重试停机恢复 |

### 2. 支持的 7 类原子指令

| `instruction_id` | `capability_id` | 说明 |
| --- | --- | --- |
| `ROB-010` | `robot.motion.move_joint` | 关节运动（ROS `rad` -> KRL `deg` `E6AXIS` / `SPTP`，支持按 `joint_names` 映射 `A1..A6` 及 V2.10 `external_axes` 同步写入 `E1..E6`） |
| `ROB-011` | `robot.motion.move_linear` | 笛卡尔直线运动（ROS `m` + 四元数 -> KRL `mm` + ZYX 欧拉角 `E6POS` / `SLIN`，支持 V2.10 `external_axes` 同步写入 `E1..E6`） |
| `ROB-015` | `robot.motion.follow_path` | 多路点连续笛卡尔轨迹跟随（展开为多段 `SLIN`，支持 `waypoints[i].external_axes` 逐路点写入 `E6POS` 的 `E1..E6`） |
| `WLD-003` | `welder.recipe.select` | 焊接配方选择（通过 `recipe_wdat_map` 映射并校验 `WDAT` 白名单） |
| `WLD-015` | `welder.arc.start` | 起弧请求（校验 `lease_ms` 并执行 PLC `seam_id` 许可握手） |
| `WLD-016` | `welder.arc.stop` | 收弧请求（强制与 `WLD-015` 成对闭合校验） |
| `WLD-024` | `welder.measure.get_process` | 焊接电流/电压过程量采样（回传于对应 `step_results[i].payload.readings`） |

### 3. V2.10 外部轴配置与模式切换（`E1..E6`）

外部轴启用状态直接由 [`config/mapper.json`](src/kuka_arctech_adapter/config/mapper.json) 决定，无需额外布尔开关：

- **启用外部轴（默认）**：`external_joint_map`（逻辑 `axis_id -> E1..E6`）与 `external_axis_map`（`E1..E6 -> {type: "revolute"|"prismatic", direction: 1|-1, offset: <deg|mm>}`）严格 1:1 对应，且 `external_axis_binding_version` 非空（仓库默认启用 `E1: positioner_01.rotation` 与 `E2: linear_track_01.translation`）。此时三条运动指令必须携带完整的已配置外部轴目标与匹配的 `constraint_json.external_axis_binding_version`，软限位由 [`config/validator.json`](src/kuka_arctech_adapter/config/validator.json) 的 `external_axis_limits` 与可选的 `constraint_json.external_axis_limits` 求交收紧（`TIGHTEN_ONLY`），运动步结果按 `1.1.0` 契约回传 SI 单位的 `external_axis_states`、`external_axis_tracking`（及 `ROB-015` 的 `external_axis_waypoints_completed`）。
- **纯 6 轴模式（V2.9 兼容）**：将 `mapper.json` 中 `external_axis_binding_version` 置为 `""`（或省略），并将 `external_joint_map`、`external_axis_map` 置为 `{}`，即自动退回纯 6 轴契约，`.dat` 中 `E1..E6` 恒为 `0.0`，`result_json` 与 `artifact_manifest.json` 不输出任何 `external_axis_*` 字段。

---

## 四、构建与单元测试

环境要求：Ubuntu 22.04、ROS 2 Humble、C++17 编译器、CMake 3.12+、`colcon`。

```zsh
# 1. 编译工作区（启用 --symlink-install，改配置/模板/launch 无需重编）
./build.sh

# 2. 加载环境（Bash 用户请替换为 setup.bash）
source /opt/ros/humble/setup.zsh
source install/setup.zsh

# 3. 运行自动化单元测试套件 (25 个用例：KA-T01 ~ KA-T09 + AX-T01 ~ AX-T07)
colcon test --packages-select kuka_arctech_adapter --event-handlers console_direct+
colcon test-result --all
```

---

## 五、启动与联调指南

### 1. 启动 B 组 Adapter

```zsh
# 方式 A：Mock 联调模式（默认，走完整校验 + 模板渲染 + 静态检查 + 内存模拟执行）
ros2 launch kuka_arctech_adapter kuka_arctech_adapter.launch.py transport_mode:=mock

# 方式 B：Manual 人工导出模式（校验通过后将 .src/.dat/manifest 原子导出到 output/）
./run_manual.sh
# 或通过 ros2 launch 启动：
ros2 launch kuka_arctech_adapter kuka_arctech_adapter.launch.py transport_mode:=manual
```

`kuka_arctech_adapter.launch.py` 参数说明：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `namespace` | `""` | 节点命名空间（例如传入 `robot1` 时接口变为 `/robot1/adapter/kuka_arctech/...`） |
| `node_name` | `kuka_arctech_adapter` | 节点名称 |
| `log_level` | `info` | 日志级别（`debug` / `info` / `warn` / `error` / `fatal`） |
| `transport_mode` | `mock` | 传输后端：`mock` 或 `manual`（`verified` 待现场控制器协议确认后接入） |
| `manual_export_dir` | `output` | `manual` 模式下的程序包导出根目录 |
| `status_period_ms` | `200` | `BackendStatus` 状态广播周期（毫秒，默认 200ms / 5 Hz） |
| `idle_prompt_period_ms` | `500` | 空闲等待上游任务时的终端单行循环提示周期（毫秒，设为 `<=0` 可关闭） |
| `templates_dir` | `""` | 自定义黄金模板目录覆盖路径（为空时默认使用安装目录下的 `share/templates`） |
| `validator_config_path` | `""` | 自定义 `validator.json` 覆盖路径（为空时默认使用安装目录下的 `share/config/validator.json`）；配置非法时节点启动失败 |
| `mapper_config_path` | `""` | 自定义 `mapper.json` 覆盖路径（为空时默认使用安装目录下的 `share/config/mapper.json`）；配置非法时节点启动失败 |
| `recipes_config_path` | `""` | 自定义 `weld_recipes.json` 覆盖路径（为空时默认使用安装目录下的 `share/config/weld_recipes.json`） |
| `debug_dir` | `debug` | 全链路 JSONL 调试记录目录（传入空字符串 `""` 可关闭记录） |

### 2. 使用 `sim_A` 发送单步 / 多步预设作业

`sim_A` 内置了 **4 个单步预设** 与 **4 个多步连续运动预设**（如矩形巡航、多点关节往返、双段轨迹空跑、8 步标准演示），完整列表与参数说明见 [`src/sim_A/README.md`](src/sim_A/README.md)（注：内置运动预设为 V2.9 纯 6 轴样例；在默认开启 `E1/E2` 的 `mapper.json` 下仅 `job_single_wld024.json` 可直接通过，回放其余 6 轴运动预设前需先按上文清空 `mapper.json` 外部轴表或补充外部轴字段）：

```zsh
# 默认发送 8 步空跑焊接联调作业 (job_8steps_demo.json)
./run_sim_a.sh

# 直接传入预设文件名（或查看内置预设列表：./run_sim_a.sh --list）
./run_sim_a.sh job_multi_motion_square.json

# 发送纯 WLD-024 只读测量查询作业
./run_sim_a.sh job_single_wld024.json

# 模拟执行中途取消（发送后 0.3 秒触发 Cancel）
./run_sim_a.sh job_multi_motion_square.json cancel_after_sec:=0.3
```

### 3. 查看后端状态、调用停止服务与组件加载

```zsh
# 订阅后端实时状态
ros2 topic echo /adapter/kuka_arctech/status

# 调用 StopBackendJob 主动停止当前作业（或解除 KA_STOP_FAILED 锁槽）
ros2 service call /adapter/kuka_arctech/stop_job \
  atomic_adapter_interfaces/srv/StopBackendJob \
  '{job_id: "job_mock_002"}'

```

### 4. 查看全链路调试记录（`debug/*.jsonl`）

每次启动 Adapter 会在 `debug/` 下生成按时间命名的 JSONL 审计日志，记录 `action_goal`、`action_feedback`、`action_cancel`、`action_result`、`stop_request`、`stop_response` 及状态跳变时的 `backend_status`：

```zsh
jq -c 'select(.job_id == "job_mock_002" or .current_job_id == "job_mock_002")' debug/*.jsonl
```

---

## 六、标准错误码与当前里程碑

### 1. 错误码定义

内部控制流使用 11 个 `KA_*` 错误码（[error_code.h](src/kuka_arctech_adapter/include/common/error_code.h)）。在 ROS 2 通信边界，`ExecuteBackendJob.Result.error_code` 和 `result_json.step_results[].error_code` 统一映射为 A 组契约规定的 `B_*` 错误码，原始 `KA_*` 码保留在 `result_json` 顶层及逐步 `evidence.backend_error_code` 中。成功时 `error_code` 为空字符串 `""`，作业被取消时为 `B_CANCELLED`。

| 内部错误码 | 对外错误码 | 触发场景 |
| --- | --- | --- |
| `KA_JOB_INVALID` | `B_INVALID_INSTRUCTION` | Goal 字段缺失、JSON 格式非法、限位超界、指令时序非法或无法映射到 KUKA IR |
| `KA_TEMPLATE_NOT_FOUND` | `B_UNSUPPORTED_CONTRACT` | 找不到匹配目标版本或工艺类型的黄金模板 |
| `KA_TEMPLATE_RENDER_FAILED` | `B_EXECUTION_FAILED` | 模板渲染失败（如存在未声明占位符或展开异常） |
| `KA_STATIC_CHECK_FAILED` | `B_SAFETY_DENIED` | 生成的 KRL 未通过静态检查，或在非 Mock 模式下命中未验证模板安全门 |
| `KA_KRC_UNREACHABLE` | `B_PRECONDITION_FAILED` | 无法连接或探测 KRC（含 Manual 模式执行纯在线查询） |
| `KA_DEPLOY_FAILED` | `B_EXECUTION_FAILED` | 程序包部署或本地导出失败 |
| `KA_PROGRAM_START_FAILED` | `B_EXECUTION_FAILED` | 控制器选程序/启动失败，或 Manual 模式导出后等待人工在示教器启动 |
| `KA_SEAM_PERMISSION_TIMEOUT` | `B_PRECONDITION_FAILED` | 等待 PLC 焊缝许可握手超时或授予的 `seam_id` 不匹配 |
| `KA_ARCTECH_FAULT` | `B_DEVICE_FAULT` | ArcTech 焊接过程故障（保留控制器原始故障证据） |
| `KA_PROGRAM_TIMEOUT` | `B_TIMEOUT` | 单步或作业运行超过 `timeout_ms` 并已触发停机 |
| `KA_STOP_FAILED` | `B_DEVICE_FAULT` | 停机未获确认，自动锁定作业槽位并持续上报故障，需人工确认或调用 `stop_job` 重试解锁 |

`BackendStatus.fault_code` 不经过这层映射：锁槽期间广播的是内部码 `KA_STOP_FAILED`。

### 2. 当前进度

- **已完成**：
  - 路线 A（ROS 2 契约闭环、7 类指令映射校验、单槽位互斥与 `KA_STOP_FAILED` 锁槽保护、`MockKrcTransport`）
  - 路线 B（KSS 8.x `dry_run_motion` 已验证空跑模板、`straight_weld@1.1-draft` 实焊草稿模板与 `weld_recipes.json` 动态参数渲染、`StaticChecker` 安全门与 SHA-256 清单、`ManualKrcTransport` 原子落盘导出）
  - V2.10 外部轴软件闭环（`E1..E6` 双表 1:1 映射与 `direction`/`offset` 标定换算、`AX-T01 ~ AX-T06` 准入与 `TIGHTEN_ONLY` 软限位求交、`.dat` `E6AXIS`/`E6POS` 外部轴实值渲染、`artifact_manifest.json` 绑定摘要及 `1.1.0` SI 结果回传）
  - `utils/` 公共工具层去重解耦（`json_config` / `krl_utils` / `package_path` / `time_utils` / `pose_conversion` / `wire_status` / `result_json` / `sha256`）、`DebugRecorder` JSONL 审计日志、`sim_A` 测试客户端、25 项自动化单测套件（全绿通过）
- **待现场条件具备后接入**：
  - 在真实 KRC 示教器上加载验证 `straight_weld` 实焊模板、`weld_recipes.json` 工艺参数字段及外部轴联动基坐标系/零偏方向标定，确认无误后将 `verified_on_krc` 切换为 `true`
  - 实现连接真实 KRC / PLC 的 `VerifiedKrcTransport`（程序自动部署启停、本体与外部轴实时位置/速度采集与停机停稳核验 `AX-T08`、实时电流电压采集）及现场验收测试 `KA-T10 ~ KA-T12`

> **注意**：目前只有 Mock 模式能走到成功执行路径，`result_json.step_results` 中的观测数据（实际关节角与位姿、误差、电弧状态、电流电压等）全部是模拟值或目标值回填，每步完成也是靠计时判定，不是靠控制器反馈。尚未建立真实观测数据到 Result 的生成路径，非 Mock、非 Manual 模式会被执行器直接拒绝。逐字段清单、结构上缺失的接口以及上真机前要修的 KRL 问题，见 [真机接入清单](docs/hardware_integration.md)。
