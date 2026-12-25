# v0.1.0-alpha 验证记录

## 证据范围

使用一条 [AlpaSim 集成回放及其配置](https://github.com/NVlabs/alpasim/tree/8f5b8941db56cf3aaaa6bfdb5f5a565ed35fc90d/src/runtime/tests/data/integration)。回放头的 Runtime 为 0.3.0，配置使用 SensorSim。数据文件 SHA-256 为 `237d6b55f4da5b0610f1b8b1e940f52d9efdc9e39c8ca2b35c5b5285ebefdc1f`。固定描述符取自提交 `8f5b8941db56cf3aaaa6bfdb5f5a565ed35fc90d`。相容字段能解析，不能据此推断所有版本兼容。

共 60 次决策，仿真相对时刻 0.4 至 6.3 秒。两路相机，控制与相机间隔均为 100 ms，曝光 30 ms，计划延迟 0，真值配置时长 1.7 秒。

- 120 个“相机 × 决策”最近曝光结束时刻与决策相同。实际消费图像未知。跨度不足 30 秒，趋势检查不可观测。
- 前 14 次 Driver 返回空轨迹，控制器均有 51 点参考。以录制真值加控制器坐标为候选解释，714 点最大差 0.01274 mm。
- 其余 46 次各有 65 个返回航点、8 条结构化候选。共 368 条候选。按几何复算，每次都能唯一匹配一条返回候选，索引分布并不固定。比较控制器参考，2,990 点最大差 0.04837 mm。
- 以上都来自同一段记录。不能将重叠预测区间、候选数量当作独立测试样本。没有运行真实模型、独立第二次仿真、GPU 推理或车端环境。

## 可复现实验

在适配器目录中设置环境变量 RI_ASL 为上述 LFS 实体文件后，执行下列命令。没有这个文件时官方集成测试会跳过，其余测试无需网络。

```powershell
$env:RI_ASL = "F:\run\rollout.asl"
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
.\.venv\Scripts\python.exe tools\verify_fixture.py $env:RI_ASL -o check_official
```

下表为 10 项对照。除原件重读外，每项只改副本第 27 次决策附近的一组字段，预期时间为 3.0 s。按单次检查、回放差异、证据可见性分开解释。

| 对照 | 单次检查汇总 | 双回放首次变化 |
|---|---|---|
| 原件独立重读 | PASS | 无 |
| 移去广角帧 | REVIEW | camera_time |
| 改用前次图像字节，保留时戳 | REVIEW | camera_bytes |
| 删去图像字节 | 可测项 PASS | 无内容判定，该相机字节为 UNOBSERVABLE |
| 反转候选排列 | PASS | 无 |
| 中间航点的完整四元数取反 | PASS | 无 |
| 改动未返回的候选 | PASS | candidate_set |
| 控制器参考点横移 0.10 m | REVIEW | controller_reference |
| 控制器反馈位姿横移 0.05 m | 可测项 PASS | controller_feedback |
| 换返回候选并更新控制器参考 | PASS | driver_output，同步有 controller_reference |

最后一项在 A 中取到索引 5 的几何匹配，B 改为 0。候选集合不变，最大航点位置差 1,552.968 mm，发生在索引 64，距决策 6.4 s。后续执行反馈保留原值。这只证明首处差异定位机制可用，不衡量车辆最终偏航或驾驶安全。单次审计缺少正常执行偏差标定时会报告测量值，跟踪判定保持不可观测。

## 本次验证环境

- 独立 Linux x86-64 虚拟环境，Python 3.12.16、NumPy 2.3.5、SciPy 1.17.0、protobuf 6.33.5、PyYAML 6.0.3。原 ROS 2 与 PX4 服务没有启动。Windows 指令供使用，未在原生 Windows 运行。
- 36 项 unittest 全部通过，包含 1 项可选官方集成测试。另跑了上表 10 项，部分与单元测试使用同一注入方式，不应相加作为独立验证规模。
- 合成样例、官方记录单次报告、原件重读及受控改选报告均按 Draft 2020-12 校验。详见 examples/injection_results.json 与 tests/TEST_RESULTS.txt。

## 如何解释与官方工具的区别

[Replay Services](https://github.com/NVlabs/alpasim/tree/8f5b8941db56cf3aaaa6bfdb5f5a565ed35fc90d/src/runtime/alpasim_runtime/replay_services) 在运行集成测试时可验证 Runtime 发出的多个服务请求。[Driver replay service](https://github.com/NVlabs/alpasim/blob/8f5b8941db56cf3aaaa6bfdb5f5a565ed35fc90d/src/runtime/alpasim_runtime/replay_services/driver_replay_service.py) 包括图像、自车运动、导航和 drive 等调用。这里比较的是磁盘上的两条 ASL，支持不同来源的候选集合几何匹配、第一处可见差异和窗口证据索引。它们可配合使用。

[Driver 输出协议](https://github.com/NVlabs/alpasim/blob/8f5b8941db56cf3aaaa6bfdb5f5a565ed35fc90d/src/grpc/alpasim_grpc/v0/egodriver.proto) 可记录 sampled_trajectories。[Driver 返回路径](https://github.com/NVlabs/alpasim/blob/8f5b8941db56cf3aaaa6bfdb5f5a565ed35fc90d/src/driver/src/alpasim_driver/main.py#L1082-L1162) 可以经过轨迹优化。[Alpamayo 2 的模型输入与选轨](https://github.com/NVlabs/alpasim/blob/8f5b8941db56cf3aaaa6bfdb5f5a565ed35fc90d/src/driver/src/alpasim_driver/models/alpamayo2_model.py#L323-L413) 包含样本、选择策略和历史状态。普通日志无法证明内部选择过程。该集成回放不用于宣称已验证 Alpamayo 2。

## 原项目复用范围

原始 runtime_integrity v0.3-alpha 源码保持不变，新增 adapters/alpasim。复用的是命令与反馈分开、相位检查及导出思路。AFIO 的控制模式识别、新鲜度和暂态容忍用于设计参考，未复制 PX4 模块。输出只读，无降载、制动、控制写回或代数假设依赖。

