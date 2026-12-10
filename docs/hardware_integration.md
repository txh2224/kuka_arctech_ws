# 真机接入清单：模拟数据与待实现项

本文列出 `kuka_arctech_adapter` 中尚未接入真实设备的部分，供上真机调试时逐项替换。代码位置以 2026-12-10 的代码结构为准，行号可能随后续修改漂移，以函数名为准。

## 1. 现状总览

| 环节 | 状态 | 说明 |
| --- | --- | --- |
| Goal 校验、语义映射、IR 校验（含 V2.10 外部轴 `AX-T01~06`） | 已实现 | 处理真实输入，完成本体轴与 `E1~E6` 外部轴单位换算及软限位求交 |
| 模板渲染（含 `.dat` `E6AXIS`/`E6POS` 外部轴实值）、静态检查、SHA-256 清单 | 已实现 | 生成真实文件，但程序本身仍有上真机前待修问题，见第 5 节 |
| Manual 导出 | 已实现 | 不伪造执行结果，各层状态见下文 |
| 取消、超时、停机失败锁槽等状态机 | 已实现 | 通过 Mock 故障注入测试 |
| 成功执行路径与 `step_results` 中的观测数据 | **仅有 Mock 模拟** | 尚无真实观测数据到 Result 的生成路径，见第 2、3 节 |
| `VerifiedKrcTransport` | 未开始 | `transport_mode:=verified` 会拒绝启动 |

Manual 模式下三个层面的状态是不同的字段，不要混淆：

| 层面 | 字段 | Manual 导出成功后的对外值 | 内部值 |
| --- | --- | --- | --- |
| Adapter 运行状态 | `/adapter/kuka_arctech/status` 的 `program_state` | `UNKNOWN` | `WAITING_OPERATOR`（`ManualKrcTransport::deploy` 设置，`utils::to_wire_program_state` 映射为 `UNKNOWN`） |
| Action 终态 | action 状态、`result.success`、`result.error_code` | `ABORTED`、`false`、`B_EXECUTION_FAILED` | `KA_PROGRAM_START_FAILED`，写在 `evidence.backend_error_code` |
| 步骤状态 | `result_json.step_results[].state` | `NOT_EXECUTED`，`evidence.not_started` 为 `true` | `SKIPPED`，`evidence.adapter_state` 为 `WAITING_OPERATOR` |

`result_json` 顶层另有 `export_dir`、`execution_completed: false`、`manual_handoff_required: true`（[`ProgramExecutor::execute_manual_export()`](../src/kuka_arctech_adapter/src/runtime/program_executor.cpp#L328)）。只读查询作业（全部为 WLD-024）在 Manual 模式下直接以 `KA_KRC_UNREACHABLE`（对外 `B_PRECONDITION_FAILED`）失败，不导出文件。

## 2. `step_results` 中的模拟字段

Mock 成功路径下，这些字段全部由 [`build_mock_step_output()`](../src/kuka_arctech_adapter/src/utils/result_json.cpp#L214) 根据 IR 中的**目标值**生成，与控制器无关。接入真机时，这张表就是需要从真实数据重新构造的字段清单。

| 指令 | 字段 | 当前实现 | 真实数据来源 |
| --- | --- | --- | --- |
| ROB-010 | `payload.actual_rad` | 回填目标角度 `target_rad` | KRC 实际轴角 `$AXIS_ACT`（deg，需换算成 rad，并按 `joint_names` 反向映射） |
| ROB-010 | `payload.max_error_rad` | 固定 `0.0` | 实际值与目标值逐轴求差取最大 |
| ROB-010 | `payload.settled` | 固定 `true` | 由连续采样判定：误差小于 `joint_tolerance_rad`，速度小于 `settle_velocity_rad_s`，并持续 `settle_duration_ms` |
| ROB-010 | `evidence.settle_duration_ms` | 回填请求值 | 实际测得的稳定持续时间 |
| ROB-010 | `evidence.settle_velocity_rad_s` | 固定 `0.0` | KRC 轴速度反馈，或由相邻采样差分估算 |
| ROB-011 | `payload.actual_pose` | 回填目标位姿 | KRC 实际 TCP 位姿 `$POS_ACT`（mm/deg，需经 `kuka_to_ros_pose` 换算） |
| ROB-011 | `payload.position_error_m` / `orientation_error_rad` | 固定 `0.0` | 实际位姿与目标位姿求差 |
| ROB-011 | `payload.max_path_deviation_m` | 固定 `0.0` | 运动过程中采样实际轨迹，计算到理想直线的最大距离 |
| ROB-011 | `payload.settled`、`evidence.settle_duration_ms` | 固定 `true`、回填请求值 | 同 ROB-010 的稳定判定 |
| ROB-015 | `payload.completed_waypoints` | 等于输入路径点数 | 控制器实际走过的路径点数（中途停止时会小于总数） |
| ROB-015 | `payload.actual_pose` | 回填最后一个路径点 | KRC 实际 TCP 位姿 |
| ROB-015 | `payload.max_path_deviation_m` | 固定 `0.0` | 实际轨迹采样 |
| ROB-010/011/015（启用外部轴时） | `payload.external_axis_states[*].position` | 回填请求 SI 目标值 `position_si`（ROB-015 取末路径点，`rad` 或 `m`） | KRC 实际外部轴位置 `$AXIS_ACT.E1..E6`（`deg`/`mm`），经 `utils::external_axis_krl_to_si()` 按 `direction` 与 `offset` 反向换算为 SI 单位 |
| ROB-010/011/015（启用外部轴时） | `payload.external_axis_states[*].velocity` | 固定 `0.0` | KRC 外部轴实际速度 `$VEL_AXIS_ACT[7..12]`（或相邻采样差分）换算为 `rad/s` 或 `m/s` |
| ROB-010/011/015（启用外部轴时） | `payload.external_axis_states[*].valid` | 固定 `true` | 由采集链路与对应外部轴使能/有效性状态判定 |
| ROB-010/011/015（启用外部轴时） | `payload.external_axis_tracking[*].max_abs_error` / `settled` | 固定 `0.0` / `true` | 外部轴过程/终点误差采样与停稳判定（对照 `position_tolerance`、`settle_velocity` 与 `settle_duration_ms`） |
| ROB-015（启用外部轴时） | `payload.external_axis_waypoints_completed` | 等于 `waypoint_external_axes.size()` | 控制器实际完成的外部轴协同路径点数 |
| ROB-010/011/015（启用外部轴时） | `evidence.external_axis_validation` | Mock 模式下写 `"MOCK_ONLY"` | 真机路径（`simulated=false`）不得标记 `"MOCK_ONLY"`，应按实测证据输出 |
| WLD-003 | `payload.active_program_id` | 回显请求的 `program_id` | 焊机或 PLC 回读的当前配方号 |
| WLD-015 | `payload.arc_established` | 固定 `true` | ArcTech 或 PLC 的电弧建立信号 |
| WLD-016 | `payload.arc_stopped` | 固定 `true` | ArcTech 或 PLC 的电弧熄灭信号 |
| WLD-024 | `readings[current].value` | 固定 `182.4` A | 焊机或 PLC 采集 |
| WLD-024 | `readings[voltage].value` | 固定 `22.7` V | 焊机或 PLC 采集 |
| WLD-024 | `readings[*].valid` | 固定 `true` | 由采集链路判断数据是否有效 |
| 全部 | `observed_at` | Adapter 本机 UTC 时间 | 控制器或采集设备的采样时间戳 |
| 全部 | `evidence.simulated` | `mode == "MOCK"` 时为 true | 见 3.3 |

## 3. 结构上缺失的部分

### 3.1 `IKrcTransport` 没有读取观测数据的接口

[`krc_transport.h`](../src/kuka_arctech_adapter/include/runtime/krc_transport.h) 现有方法只有 `probe`、`deploy`、`select_program`、`start_program`、`stop_program`、`read_status`、`set_seam_permission`、`read_faults`。`read_status()` 返回的 `KrcStatus` 只有几个状态字符串，没有任何数值。

接入真机前需要新增的能力（命名仅供参考）：

| 能力 | 用于 |
| --- | --- |
| 读取本体与外部轴实际位置及速度（`$AXIS_ACT` 的 `A1..A6`、`E1..E6` 与轴速度） | ROB-010 的 `actual_rad`、ROB-010/011/015 的 `external_axis_states` / `external_axis_tracking`、误差与停稳判定，以及停机时外部轴是否实际停稳（`AX-T08`） |
| 读取实际 TCP 位姿 | ROB-011/015 的 `actual_pose` 和误差 |
| 读取程序执行进度（当前在第几步） | 见 3.2 |
| 读取焊接过程量（电流、电压） | WLD-024 |
| 读取电弧状态和当前配方 | WLD-003/015/016 |

数据来自哪条链路（RSI、EKI、OPC UA、PLC）要等现场确定后再选，这会决定接口是同步读取还是订阅推送。

### 3.2 步骤完成是靠计时，不是靠控制器反馈

[`ProgramExecutor::execute_online_program()`](../src/kuka_arctech_adapter/src/runtime/program_executor.cpp#L383) 在 `start_program()` 之后逐步遍历 IR，并通过 [`wait_mock_step_completion()`](../src/kuka_arctech_adapter/src/runtime/program_executor.cpp#L517) 按 `step_delay_ms_` 模拟每步执行时长（默认 50 ms，见 [program_executor.h:94](../src/kuka_arctech_adapter/include/runtime/program_executor.h#L94)）。到达模拟完成时间并通过停止和超时检查后，调用 `make_mock_step_json` 标记成功（[program_executor.cpp:508](../src/kuka_arctech_adapter/src/runtime/program_executor.cpp#L508)）。

真机上，KRC 会一次性运行整个 `.src`，Adapter 需要知道程序当前执行到哪一步。可选做法：

- 在每步运动前后生成写全局变量或输出位的 KRL 语句（例如写一个步骤计数变量），Adapter 轮询这个值。这需要同步修改模板引擎和静态检查的白名单。
- 读取程序指针（当前行号），再与生成时记录的“步骤到行号”映射表对照。

Mock 执行使用 `std::chrono::steady_clock` 计算完成时间与超时截止时间。每次唤醒先检查停止和超时，再判断步骤是否完成。同一时刻达到两者时判为超时。代码中 `timeout_ms=0` 表示不设截止时间，但 A 组 V2.10 规格书 5.2 节要求 `timeout_ms` 必须大于 0，validator 目前不拒绝 0，需要补上。接入真机进度轮询时，需一并迁移超时检查。

计时起点在故障检查、焊缝许可握手和执行进度反馈之后。握手耗时是否应计入 `timeout_ms`，仍需与 A 组确认。

### 3.3 成功执行路径只有 Mock 模拟结果

当前成功执行路径仅支持 Mock 模拟结果，尚未建立真实观测数据到 Result 的生成路径。

执行器已有强类型模式保护：[program_executor.cpp:204](../src/kuka_arctech_adapter/src/runtime/program_executor.cpp#L204) 对 `TransportMode::MOCK`、`TransportMode::MANUAL` 以外的模式直接以 `KA_PROGRAM_START_FAILED` 失败，Manual 模式在 `execute_manual_export()` 导出后提前返回（见第 1 节）。因此 `make_mock_step_json` 的两处调用（[:276](../src/kuka_arctech_adapter/src/runtime/program_executor.cpp#L276) 只读查询路径，[:508](../src/kuka_arctech_adapter/src/runtime/program_executor.cpp#L508) 运动路径）实际只有 Mock 能走到，目前不存在 Verified 模式返回伪造数据的问题。

接入 Verified 模式时：

1. 必须保留现有模式保护，禁止使用模拟结果替代真实执行证据。放开保护的前提是真实路径已经实现。
2. 新增由真实采样结果构造 payload 的路径，`evidence.simulated` 为 false 只能出现在这条路径上。
3. 采不到数据时，返回失败或 `valid: false`，不能回退成目标值。

### 3.4 运行状态由执行器写入，不是从控制器读取

执行器通过 `set_runtime_state()` 主动设置 `RUNNING`/`WELDING`/`IDLE`（例如 [program_executor.cpp:486](../src/kuka_arctech_adapter/src/runtime/program_executor.cpp#L486)），`/adapter/kuka_arctech/status` 发布的就是这个值。接入真机后，`program_state` 和 `weld_state` 应以控制器回读为准，`set_runtime_state` 在 Verified 实现中应为空操作（接口注释已有此约定）。

### 3.5 焊接安全相关逻辑不完整

| 问题 | 位置 | 说明 |
| --- | --- | --- |
| 焊缝许可是模拟握手 | `MockKrcTransport::set_seam_permission` | Mock 直接授予；Manual 一律拒绝 |
| 焊缝许可从不收回 | [program_executor.cpp:455](../src/kuka_arctech_adapter/src/runtime/program_executor.cpp#L455) 是唯一调用，参数固定为 `true` | 收弧、失败、取消后都没有调用 `set_seam_permission(seam_id, false)` |
| `lease_ms` 只做了校验，没有执行 | `job_validator.cpp` 只检查非零 | 没有租约计时，到期也不会自动收弧或停机 |
| 故障只在每步开始前检查 | [program_executor.cpp:438](../src/kuka_arctech_adapter/src/runtime/program_executor.cpp#L438) | 步骤执行中发生的故障要等到下一步才会发现 |
| 停机结果是模拟的 | `MockKrcTransport::stop_program` | 真机需同时回读程序状态以及本体轴与已配置外部轴（`E1..E6`）的实际速度是否归零停稳（`AX-T08`），全部确认停稳后才返回 `ok=true`；若外部轴未确认停稳须返回失败以触发 `KA_STOP_FAILED` 锁槽与对外 `UNKNOWN` 状态 |

#### `seam_id` 与 PLC 焊缝许可（暂时保留，待现场确认）

来源：B 组规格书第 6、7、9、10 节要求 IR 和 `straight_weld` 模板带 `seam_id`，并通过 `set_seam_permission` 桥接 PLC 焊缝许可。依据是 ArcTech Advanced 3.8 手册 2.10 节"通过 PLC 开通焊缝许可（选项）"：机器人执行到 ARC ON 时把焊缝编号发给 PLC，PLC 发回同一编号后程序才继续执行。焊缝编号在 ARC ON 行指令的"焊缝数据"选项窗口中设置（手册 8.5 节），前提是 WorkVisual 中激活了该选项并配置了焊缝编号的输入输出。

当前实现与这个机制不符：

| 问题 | 位置 | 说明 |
| --- | --- | --- |
| 焊缝编号没有写进可执行的 KRL | [straight_weld/golden.src:9](../src/kuka_arctech_adapter/templates/kss8_arctech38/straight_weld/golden.src#L9)、`render_step_krl(const ArcStartStep &)`（[template_engine.cpp:272-282](../src/kuka_arctech_adapter/src/compiler/template_engine.cpp#L272-L282)） | `SEAM_ID` 只出现在注释里。`Arc_On(1, AS_WDATn, ...)` 中的 `n` 是本程序内 WDAT 的序号，不是焊缝编号。控制器拿不到编号，也就不会发给 PLC |
| 编号没有来源 | [semantic_mapper.cpp:440-441](../src/kuka_arctech_adapter/src/frontend/semantic_mapper.cpp#L440-L441)、`config/mapper.json` 的 `default_seam_id` | A 组 V2.10 契约中 WLD-015 只有 `start_profile_id` 和 `lease_ms`，没有焊缝编号字段。映射时总是填入默认值 1，因此 [job_validator.cpp:379](../src/kuka_arctech_adapter/src/frontend/job_validator.cpp#L379) 对实焊 `seam_id == 0` 的检查不会触发 |
| 许可由 Adapter 自己批准 | [program_executor.cpp:455](../src/kuka_arctech_adapter/src/runtime/program_executor.cpp#L455) | 手册中批准许可的是 PLC。执行器在 ROS 侧调用 `set_seam_permission(seam_id, true)`，而且和 KRL 执行进度不同步（见 3.2），起弧前实际没有把关 |

处理决定：暂时保留 `seam_id`、`IKrcTransport::set_seam_permission`、错误码 `KA_SEAM_PERMISSION_TIMEOUT` 和单测 KA-T07。Mock 下握手总是成功，Manual 下总是拒绝，对现有行为没有影响；非 Mock 模式下未验证的实焊模板会被拦截，不会下发到控制器。Mock 结果里的"焊缝许可已授予"不代表这个功能可用。

接入 Verified 之前，先在 WorkVisual 工程中确认"通过 PLC 开通焊缝许可"选项是否激活。从同事的样例 `Weld_RobotA/B.src` 看，现场两台机器人用普通的 `$IN`/`$OUT` 和 `WAIT FOR` 协调，没有使用焊缝编号，这个选项很可能未激活。确认后按以下方式处理：

- 未激活：通过配置关闭握手路径，删除 `default_seam_id` 默认值，validator 不再要求 `seam_id`。
- 已激活：焊缝编号写入 ARC ON 的焊缝数据，由 B 组配置决定（例如按 `start_profile_id` 或工位映射），不依赖 A 组传入。许可由 PLC 批准，Adapter 只回读握手状态做桥接，不能自己授予。焊缝编号的 I/O 地址必须来自 WorkVisual 工程或现场配置（B 组规格书第 10 节），不得写死在代码中。

#### 跨 Goal 的工艺状态（A/B 协议待确认）

现状：工艺状态只在单个 Goal 内有效。

- validator 要求同一 Goal 内配方选择（WLD-003）在起弧之前，起弧与收弧成对出现（`JobValidator::validate_sequence()`，[job_validator.cpp:263-296](../src/kuka_arctech_adapter/src/frontend/job_validator.cpp#L263-L296)）。
- 执行器在每个 Goal 结束时把状态置为 `IDLE`/`ARC_OFF`，不在 Goal 之间保留配方、电弧和焊缝许可。

因此，如果 A 组把配方选择、起弧、路径跟随、收弧分别作为独立 Goal 下发，当前会被校验拒绝。

如果协议确定要支持拆分下发，B 组需要：

- 维护跨 Goal 的真实工艺状态：当前生效的配方、电弧是否已建立、哪个 seam 持有许可。状态应以设备回读为准。
- 让电弧租约 `lease_ms` 跨 Goal 计时，租约到期且没有续约时，自动收弧并停机。
- 定义 Goal 之间的异常处理：A 组断连、取消，或在电弧未关闭时下发了无关作业。
- 调整单作业锁：起弧后只接受同一 seam 的后续 Goal。
- 确认 ArcTech 是否允许电弧跨 KRL 程序保持。如果不允许，拆分的 Goal 只能先在 Adapter 内部合并，再一次性生成程序，这会改变“每个 Goal 独立返回结果”的语义。

### 3.6 部分执行约束与结果契约尚未参与判定

`SemanticMapper` 与 `JobValidator` 目前仅解析并落实了部分 `constraint_json` 字段；`safety_json` 与 `result_contract_json` 仍只校验为合法 JSON 对象后原样存入 IR 并写入调试记录，尚未参与准入或执行成功判定。

| 字段 | 当前用途 | 尚未落实 |
| --- | --- | --- |
| `constraint_json` | 读取 `settle_duration_ms`（Mock 结果回填）、`external_axis_binding_version`（`AX-T06` 绑定版本强校验）及 `external_axis_limits`（将 `position_min` / `position_max` 换算后与本地 `validator.json` 做 `TIGHTEN_ONLY` 位置软限位求交，`AX-T04`） | `max_state_age_ms`、`joint_tolerance_rad`、`settle_velocity_rad_s`、`position_tolerance_m`、`orientation_tolerance_rad`、`max_path_deviation_m` 未参与判定；`external_axis_limits` 中的 `max_velocity`、`max_acceleration`、`position_tolerance`、`settle_velocity` 仅校验 `> 0`，未折算写入 KRL 限速也未参与真机停稳判定 |
| `safety_json` | 无 | `policy_id`、`applied_bundle_ids`、`constraint_revision` 没有对应的后端执行条件，例如拒绝未知的 `policy_id` |
| `result_contract_json` | 无 | `contract_version`、`completion_condition` 和 `required_outputs` 没有参与准入或成功判定。Mock 输出字段按指令类型及是否携带外部轴固定组装（携带外部轴时按 `1.1.0` 输出 `external_axis_*`），不校验 `result_contract_json` 版本号 |

接入真机后，一个步骤只有同时满足以下条件才能判为成功：

1. `completion_condition` 对应的真实条件成立（`target_reached`、`path_completed`、`arc_established` 等，含本体与外部轴同时到位停稳）。
2. `required_outputs` 中的字段全部由真实数据填充。
3. 本体与外部轴误差均在 `constraint_json` 的容差之内。
4. 观测数据的时间不早于 `max_state_age_ms`。

任一条件不满足，都返回失败。

遇到不支持的契约时怎么处理，A 组 V2.10 规格书 5.3 节已经给出答案：不支持的 `contract_version` 必须拒绝；`policy_id` 由 B 组核对，必要时拒绝；B 组无法落实的约束不能用于真实执行。目前 V2.10 外部轴的位置目标、绑定版本和位置收紧限位已接入校验与编译，但 `result_contract_json.contract_version` 与 `safety_json.policy_id` 的显式白名单检查仍待补齐。

## 4. Mock 模式可注入的故障

`MockTransportOptions`（[mock_krc_transport.h](../src/kuka_arctech_adapter/include/runtime/mock_krc_transport.h)）支持以下开关，目前只在单元测试中使用，launch 参数不能设置：

| 选项 | 效果 |
| --- | --- |
| `reachable=false` | 探活、部署、启停都返回 `KA_KRC_UNREACHABLE` |
| `fail_deploy` | 部署返回 `KA_DEPLOY_FAILED` |
| `fail_start` | 启动返回 `KA_PROGRAM_START_FAILED` |
| `fail_stop` | 停止返回 `KA_STOP_FAILED`，触发锁槽 |
| `deny_seam_permission` | 焊缝许可返回 `KA_SEAM_PERMISSION_TIMEOUT` |
| `injected_fault_code` / `injected_fault_message` | `read_faults()` 返回该故障，触发 `KA_ARCTECH_FAULT` |

## 5. 生成的 KRL 程序在上真机前需要处理的问题

这些问题在 Mock 和 dry run 下看不出来，但会影响真机运行。

原则：B 组生成的程序必须忠实执行 A 组的原子指令序列。凡是会改变机器人实际轨迹的处理（增加运动、圆滑过渡等），都要先确认约束、并与 A 组对齐后再做，不能由 B 组自行决定。

| 优先级 | 问题 | 位置 | 建议 |
| --- | --- | --- | --- |
| 实机运动阻断 | 速度、加速度的换算基准是假设值：关节速度以 3.14 rad/s 为 100%，关节加速度以 10 rad/s² 为 100%，直线加速度以 5 m/s² 为 100%。KUKA 的 `SVEL_JOINT` 百分比是相对每根轴各自的最大速度，各轴不同，统一基准会让各轴实际速度与请求不符。另外存在下限抬速：百分比被 clamp 到至少 1%，直线速度被 `std::max` 到至少 0.001 m/s，请求低于下限时，实际速度会高于 A 组请求 | [template_engine.cpp](../src/kuka_arctech_adapter/src/compiler/template_engine.cpp) | 按目标控制器机器数据中各轴的最大速度、最大加速度和 CP 加速度上限设定基准（做成配置项，具体参数以现场 KSS 版本文档为准）。按各轴最大速度中的最高值换算，保证任一轴都不超过请求。请求低于下限时拒绝作业，不要抬高速度 |
| 高（外部轴动态限速未写入 KRL） | `.dat` 已写入 `E6AXIS`/`E6POS` 的 `E1..E6` 实值且 `EXAX_IGN 0` 允许同步运动，但 `.src` 仅靠 `BAS(#INITMOV, 0)` 将 `$VEL_EXTAX[1..6]` / `$ACC_EXTAX[1..6]` 置为默认 100%，`constraint_json.external_axis_limits` 中的 `max_velocity` / `max_acceleration` 仅做了 `> 0` 校验，未折算写入 KRL | `job_validator.cpp`、`template_engine.cpp` | 在配置中补充各物理外部轴（`E1..E6`）的机器额定最大速度与最大加速度，在运动步骤前按请求动态约束折算并写入 `$VEL_EXTAX[k]` / `$ACC_EXTAX[k]`（请求低于下限时拒绝作业） |
| 高（外部轴标定与运动学耦合基座待核对） | `config/mapper.json` 默认启用 `E1` / `E2` 的 `direction: 1, offset: 0.0` 及 `validator.json` 的 `external_axis_limits` 均为 Mock 参数；且 `FDAT` 当前固定输出 `IPO_FRAME #BASE` 与 `frame_id_map` 对应的 `BASE_NO`（`base -> 0`） | `config/mapper.json`、`config/validator.json`、`template_engine.cpp` | 上真机前必须对照 WorkVisual 工程核实 `$EX_AX_NUM`、各外部轴正方向、机械零偏与行程软限位；若变位机/地轨启用了 KUKA 外部运动学耦合（`EK` / 移动基坐标系 `BASE_DATA[17..32]`），需将 `frame_id_map` 映射到对应的耦合基座号并确认 `IPO_FRAME` 模式 |
| 低（换行防注入已收敛） | 写入 KRL 注释与元信息占位符的字符串已通过 `utils::sanitize_krl_comment_field()` 替换 `\r` / `\n` 为空格，防止折行注入可执行代码；但尚未限制非 ASCII 或 `{`、`}` 字符 | `template_engine.cpp`、[krl_utils.cpp](../src/kuka_arctech_adapter/src/utils/krl_utils.cpp) | 若现场 KSS 对注释字符集或花括号敏感，可在 `JobValidator` 中进一步限制为可打印 ASCII 并禁止 `{`、`}` |
| 高（待确认） | 只含 ROB-011/015 的作业第一条运动是 SLIN，真机上可能触发 BCO 运行 | 模板中去掉了真机导出里的 `SPTP XHOME` | 先确认 KSS 的 BCO 要求、程序启动时的起始姿态和启动条件，再决定处理方式。**不能直接在程序首尾加 HOME**：A 组的指令序列未必要求回 HOME，自行增加运动会改变执行轨迹，并可能引入新的碰撞风险。可讨论的方向包括由 A 组在序列开头给出 ROB-010，或由 validator 拒绝不满足启动条件的作业 |
| 高（待研究） | ROB-015 路径点之间没有圆滑过渡，每点都会精确暂停，实焊时可能影响焊缝连续性 | `render_step_krl(const FollowPathStep &)` 生成的 `SLIN` 没有 `C_SPL` | `C_SPL` 或 `SPLINE ... ENDSPLINE` 可以研究，但**不能直接套用**：圆滑过渡会让实际路径偏离路径点，而 A 组规定了 `max_path_deviation_m`（`sim_A/config/job_8steps_demo.json` 中 ROB-015 为 0.002 m，ROB-011 为 0.001 m）。需要同时权衡焊接连续性和路径精度，例如按偏差上限限制圆滑距离，并用真实轨迹采样（3.1）验证偏差。LDAT 里照抄的 `APO_DIST 500`（mm）在没有 `C_SPL` 时不生效，一旦启用圆滑必须按偏差上限重新设定 |
| 实焊阻断（待示教器验证） | `straight_weld`（`1.1-draft`）已包含 `Arc_On` / `Arc_Off` 调用并由 `config/weld_recipes.json` 动态生成 `AS/AW/AC/WV_WDAT` 与 `ATBg_*ErrSetField` 声明，但尚未在真实 KRC 示教器上加载验证（保持 `verified_on_krc: false`，非 Mock 模式下强制拦截） | `templates/kss8_arctech38/straight_weld/`、`config/weld_recipes.json`、[weld_recipe_loader.cpp](../src/kuka_arctech_adapter/src/compiler/weld_recipe_loader.cpp) | 在真实 KRC 示教器上核对 ArcTech 3.8 数据结构、外部符号声明与 `JobModeId` / `ParamSetId` 映射，低速试运行确认无误后再将 `verified_on_krc` 置为 `true` |
| 中 | 姿态和关节零位约定未与 A 组确认 | `ros_to_kuka_pose`、`utils::resolve_krl_joint_axes_deg` | 确认工具作业方向（KUKA 为 +X，ROS 常用 +Z）以及轴角零位和正方向 |
| 中 | `dry_run_motion` 标记为 `verified_on_krc: true`，但改写后的模板本身没在 KRC 上加载过 | `template_manifest.json` | 先导入一份生成程序到示教器，确认能加载、能空跑，再保留 true |
| 低 | ROB-015 的 LDAT 加速度写死 100%，ROB-011 按输入计算 | `render_step_krl(const FollowPathStep &)`（`template_engine.cpp`） | 统一按输入或配置取值 |
| 低 | 路径首点与当前目标重合时会生成零长度运动段 | 语义映射 | 丢弃与上一个目标重合的首个路径点 |
| 低 | 不同 `job_id` 换算后可能得到同名程序，Manual 导出会互相覆盖 | `SemanticMapper::make_program_name` | 冲突时追加序号或短哈希 |

## 6. 建议的接入顺序

1. 按目标控制器参数确定速度、加速度换算基准（第 5 节，实机运动阻断项），并与 A 组确认 BCO 和起始姿态的处理方式（如需收紧注释字符集，可同步在 `JobValidator` 中增加可打印 ASCII / 禁 `{}` 校验）。用 Manual 模式导出一份空跑程序，在示教器上加载并以 T1 低速空跑。
2. 确定数据链路，扩充 `IKrcTransport`（3.1），实现 `VerifiedKrcTransport` 的探活、部署、启停和状态回读。
3. 改造执行器：用控制器进度替代计时（3.2），建立真实观测数据到 Result 的路径并保留现有模式保护（3.3），状态改为从控制器读取（3.4），让约束和结果契约参与成功判定（3.6）。
4. 有了真实轨迹采样后，评估 ROB-015 圆滑过渡在 `max_path_deviation_m` 内是否可行。
5. 与 A 组确认是否拆分 Goal 下发工艺步骤（3.5），并在现场确认是否激活 PLC 焊缝许可选项（3.5 `seam_id` 小节）。然后接入焊接链路：焊缝许可的授予与收回、`lease_ms` 租约、过程量采集（3.5）。
6. 在真实 KRC 示教器上核对并验证 `straight_weld`（`1.1-draft`）及 `config/weld_recipes.json` 工艺参数结构（实焊阻断项），验证通过后将 `verified_on_krc` 置为 `true`，再做实焊验收（KA-T10 ~ KA-T12）。
