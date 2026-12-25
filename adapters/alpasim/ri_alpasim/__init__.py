"""Read-only AlpaSim adapter for runtime_integrity."""

VERSION = "0.1.0a1"
SCHEMA = "ri.alpasim/1.0"
SNAPSHOT = "8f5b8941db56cf3aaaa6bfdb5f5a565ed35fc90d"
LIMITS = [
    "只读日志只证明记录边界。实际推理帧、内部缓存、控制块提交版本和 Git 根因均不能由本报告确认。",
    "首处差异指已比较字段中最早的差异。同一步按链路阶段展示，不代表因果顺序。FAIL 只表示给定检查契约未满足。",
    "候选索引从 0 开始，仅按几何匹配。优化器可合法改变返回轨迹。重复字节仅供复核。",
    "单段回放不能外推长期稳定性，未观察到差异也不能证明所有通道相同。",
]
