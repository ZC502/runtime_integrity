# AlpaSim 命令与观测对账 · P0 使用说明

## 先看一个可复核的问题

使用浏览器打开 `adapters/alpasim/examples/official_driver_change/report.html`。第 27 次决策距日志起点 3.0 秒。同一批 8 条候选中，基线返回几何上匹配索引 5 的轨迹，对照副本改为索引 0。下游参考轨迹也同步转换，两份单次坐标检查仍然通过。比较命令来源后才会显出分叉。工具能检出记录变化，不据此判断自动驾驶模型做错了选择。

**证据边界**　模型实际使用的图像、内部候选索引、缓存中的对象、Cosmos 提交版本和网络延迟没有独立记录时一律不可观测。输出中的 PASS 只覆盖可观察字段。FAIL 表示某项明确约定未满足。两者均不能用作车辆安全结论。

## Windows 快速运行

解压后在 `runtime_integrity-main` 目录打开 PowerShell。推荐 Python 3.12。下面各行分开执行。无需激活环境。

```powershell
cd .\adapters\alpasim
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m ri_alpasim demo -o .\out_demo
Start-Process .\out_demo\report.html
```

可直接从随包的两个合成 ASL 重新生成对照。图片位置使用测试字节，验证时间与内容摘要，不提供可视化原图。

```powershell
.\.venv\Scripts\python.exe -m ri_alpasim diff .\examples\demo\A.asl .\examples\demo\B.asl --config .\examples\demo\schedule.json --radius 2 -o .\out_pair
$LASTEXITCODE
```

合成对照的第 17 次决策在 1.6 秒处切换候选，直接运行 diff 的预期退出码为 3。demo 子命令会自行验证这个预期，验证完成后返回 0，报告内保留 diff 本身的 3。每次请指定新的输出目录，工具拒绝覆盖非空目录。

### 自己的回放

```powershell
.\.venv\Scripts\python.exe -m ri_alpasim audit .\baseline.asl --config .\generated-user-config-0.yaml -o .\audit_01
.\.venv\Scripts\python.exe -m ri_alpasim diff .\baseline.asl .\candidate.asl --config .\baseline.yaml --config-b .\candidate.yaml --radius 2 -o .\comparison_01
```

如省略 `--config-b`，两侧共用 A 的配置。如省略配置，仍能对比已有记录、输出轨迹、反算可重建的变换。计划延迟与相机排期未知的检查降为 UNOBSERVABLE。不按默认值虚构同步条件。

## 输入与降级

- 一个文件对应一次 rollout。按大端 4 字节长度读取每条 protobuf，记录上限 256 MiB。用固定描述符解析可兼容字段。保存未知类型计数，跳过不支持的记录。拒绝截断、损坏、会话混用、决策时间逆序及重复时间。未知二进制调试字段只跳过，不反序列化。
- 支持旧版 `controller_return.pose_local_to_rig` 及新版 `states[-1]`。支持三维轨迹与直接执行器命令。执行器命令检查绝对时间、覆盖区间、加速度与前轮转角。不会把两种命令混成一种误差。
- 驾驶决策以 `driver_request` 切窗。仅在该窗内匹配返回与控制器请求。核对状态时戳和目标时戳。多条、跨窗或冲突的 RPC 可能无法配对。摄像头按请求前日志记录的最新曝光结束时刻取样。独立异步任务的日志先后只代表可见边界，无法证明内存中的因果顺序。
- 忽略文件名和 session UUID 的跨回放变化。核对 clip、场景资产、控制周期。已知标识冲突时拒绝对照。只有标识不足且人工已确认同一场景时才用 `--assume-same-scene`。比较默认要求相同的局部地图参考系和相同 rig 定义。没有估计跨地图的未知刚体变换。
- 时间键为决策时刻减去 session 起点。若 B 的同一事件已知比 A 晚 200000 微秒，使用 `--offset-b-us 200000` 从 B 的相对时刻减去该量。不要按事后误差最小化寻找偏移。严格按整数微秒取并集，缺失的决策单独显示。没有公共时刻时降为不可比。
- 高帧率传感器只比较每个决策边界的最新帧。保留图像摘要的前提是 `image_bytes` 存在。只有 IPC 引用时不解引用。两次不同采样的字节相同只会产生 REVIEW。字节不同也未必意味着画面内容变化。以 `static_review: false` 可在已记录速度小于 0.1 m/s 时将合法重复降为跳过，未知速度不豁免。

## P0 的检查对象

| 检查 | 判断依据与限制 |
|---|---|
| 相机与位姿 | 对每个相机求上一个应到曝光结束时刻，再减去已记录帧的结束时刻。相位从配置的 phase_us 取得，缺省时从第一张图推定，相位初始偏移不可检。 |
| Driver 候选 | 使用结构化 sampled_trajectories。按相同时间网格计算位置最大差与姿态最小角差，候选集合做一对一匹配。限制为每步最多 64 条参与跨回放匹配。候选顺序变化可等价。空候选、时间网格不兼容、无可用基准会限制比较。 |
| 返回轨迹 | 在各自的估计自车坐标下比较。只有两侧均能唯一匹配不同候选且候选集等价才标 same_set_different_return。合法后处理、随机采样均可能改变结果。 |
| 参考计划时间 | 依据声明的 planner_delay_us 在过去决策中查找可生效计划。启动阶段保留首项。按轨迹首点时间与预期计划时刻对照。只在首点等于决策时刻的接口假设下可解释。此项不证明缓冲区对象的真实身份。 |
| 坐标变换 | 轨迹以 Driver 估计位姿为基准，录制真值使用控制器的起始车体位姿。刚体位置按 R 的转置乘以位置差。姿态用相对旋转角。处于可能的真值阶段时保留可行解释。仅在真值覆盖区间内插值，无外推。 |
| 执行与反馈 | 采样控制器目标仿真时刻，比较参考与控制器反馈。单独将 EGO 的 AABB 变回 rig，展示与控制器输出的差值。地面修正允许存在合法差异。 |
| 漂移 | 每路相机用 Theil–Sen 估计额外帧龄斜率，单位 ms/s。至少 50 个观测且跨度至少 30 秒，最多均匀取 512 点。缺少标定只能展示观测值。 |

双回放比较候选集合时先用同时间网格和几何容差构造匹配代价，对超差次数赋予较高惩罚。只有在容差内存在完整一对一配对时才判集合等价。候选索引只在本步有效。四元数在任意单个变换环节整体取反都保持相同旋转。仅翻转部分分量一般改变姿态。对四元数原值做插值时还要处理符号连续性。

## 判据与 A/A 标定

默认 1 mm、0.01° 为数值复算及跨日志对照的起步容差，执行器比较为 1e−6（两字段分别在各自单位下比较）。它们未经过车队数据标定。默认几何超差进入 REVIEW。可在明确要求逐点传递的 JSON 中使用 `strict: true`，且仅在来源、时刻、配对均明确的非真值段才允许对坐标超差给出 FAIL。直接执行器有效区间不足、查询区间无效也属于硬契约。图像重复永远不触发 FAIL。

优先收集相同场景、传感器配置、软件版本、模型、种子及初始状态下的独立正常重复运行。另留正常 A/A 与故障回放验收。不同文件哈希只排除完全相同的复制品，无法确认独立采集。保留版本和场景清单。工具只核对日志可读的配置项。

```sh
python -m ri_alpasim calibrate normal1.asl normal2.asl normal3.asl --config schedule.json -o baseline_fit
python -m ri_alpasim diff heldout_A.asl changed_B.asl --config schedule.json --calibration baseline_fit/calibration.json -o heldout_diff
```

至少需要两条不同的回放。第一条与其余逐一比较，以正常分布 p99.5 的 1.25 倍作为探索性上界并保留数值下限。分别拟合单次变换、双回放几何、跟踪距离和长期斜率。双回放暂用各阶段合并容差，噪声较大的阶段可能掩盖小差异。检查警告及留出集覆盖后再决定是否应用。标定输入不能重复当被测文件。长时数据不足时不启用斜率判定。A/A 文件自比仅用于确认实现，不用于标定。

## 输出与 CI

每次输出 report.html、report.json、decisions.csv、evidence.json。双回放另有 diff.csv。单次检查截取首个 REVIEW 或 FAIL，双回放截取第一次可见差异。默认前后各两步，可设 `--radius 0` 到 `--radius 20`。证据包含数值轨迹、候选、参考矩阵、日志索引和 SHA-256。原图、未结构化 debug 内容和模型权重均不导出。保留原始 ASL 和场景配置才能复现完整仿真。分享前注意脱敏。

| 返回码 | 含义 |
|---|---|
| 0 | 在已检查范围内无阻断项。可有非必查的不可观测项和单次 REVIEW。 |
| 1 | 明确契约失败。 |
| 2 | 参数、格式、读取错误，或输出目录已有内容。 |
| 3 | 双回放首次出现可见差异，属于回归门限。 |
| 4 | 场景或时钟不可比、缺少必要证据或无可比较字段。 |
| 5 | 启用 --fail-on-review 后由 REVIEW 触发。 |

优先处理输入问题，随后依次为不可比或必查缺证、明确失败、双回放变化和复核门限。`--require` 可重复，按两侧各自的 coverage 检查。例子包括 `--require transform`、`--require samples_when_emitted`、`--require camera_bytes/front`。对未记录的内部输入用 `--require model_consumed_frames` 会退出 4。请同时检查 diff.coverage 和逐步 unobservable，避免把局部通过解读为全链路通过。回放输入有截断等错误时只返回错误和退出码，不伪造成功报告。JSON 顶层契约在 report.schema.json。扩展字段兼容，消费方应忽略未知键。

### 后续 Driver 接口

若要继续追到模型输入，建议由 Driver 在组装 PredictionInput、预处理后和返回前分别记录 decision_id、相机 ID 列表与采样时间、内容摘要、模型版本、推理种子、原始候选索引、后处理是否启用及指令生成时刻。将原始计划、优化后计划与 controller 使用的计划分开。Cosmos 额外需要块 ID、版本、预测区间、提交区间和实际使用的渲染结果标识。P0 对这些内部过程保留不可观测状态。

