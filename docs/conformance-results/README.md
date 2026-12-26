# conformance-results

brep-conformance 官方 runner 跑本仓 adapter 的成绩摘要台账 (需求 BC-02、BC-03). 原始结果 JSON 在本机 git 忽略的 `temp/bc-build/` (全套约 65 MB), 这里只提交按运行整理的 Markdown 摘要 (`cargo xtask conformance summary --results <json> [--previous <json>] --out <md>` 生成): 用例数、逐测试组的结果、失败按首个不满足的条款、被拒与崩溃的原因. 运行配方见 `docs/corpus-work.md` 的 G2 记录.

- `2026-12-26-linux-x86_64.md`: 第一份官方成绩, suite 3.0.2 (快照 `0c56dd4`), 不含 NIST 文件, 主仓 `78febb7` 之后至 `2f0fb51` 的 adapter (34/60 个协议函数).
- `2026-12-26b-linux-x86_64.md`: 第二次运行 (锥的构造修复之后), 含与第一次的逐测试对比; 由 `cargo xtask conformance summary` 生成.
- `2026-12-26c-linux-x86_64.md`: 第三次运行 (接线拉伸、圆角、倒角、偏置、抽壳, 41/60 个协议函数; 点分类提速之后), 含与第二次的逐测试对比.
- `2026-12-26d-linux-x86_64.md`: 第四次运行 (协议拒绝表四条; 跑分最慢几处的提速; 浮点逐位读入), 含与第三次的逐测试对比.
- `2026-12-26e-linux-x86_64.md`: 第五次运行 (多工具一刀切与组壳阶段的提速), 含与第四次的逐测试对比.
- `2026-12-26h-linux-x86_64.md`: 第六次入档运行 (旋转扫掠, 42/60 个协议函数; 四面边检查器; 并的空腔; 跨接缝截交线; 圆角体上的查询提速), 含与第五次的逐测试对比与按改动的归因.
