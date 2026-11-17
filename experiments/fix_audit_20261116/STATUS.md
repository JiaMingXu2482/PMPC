# STATUS

## 阶段
阶段一**已完成**（稳定快照 + 常数 τ 初步对照）；阶段二（τ 独立验证 + 机制采集）**未完成**

## 唯一实验 root
`MAIN\experiments\fix_audit_20261116`

| 项 | 值 |
|---|---|
| 快照 | `snapshots/pre_94e6543` + 我的门控补丁 |
| 模型 sha256 | 见 `snapshots/` |
| 门控补丁 | `prepare_step.m` 增加 `needEndpoints`，mode1/2 不再退速度表 |
| 端点状态 | `pmpc_step.m` 改为 `stateNext.endpoint_valid = c.endpoint_valid` |

## 已定位并修复的失败
1. **0.07 s 崩溃**：B 的 `94e6543`（46 列）与本 root 拼接后 QP 仅 ~50% 成功并隔拍回退、随后发散。
   **观察相关，未证因果**。处理：隔离该坏版，回退到可运行快照，不为此扩大排查。
2. **logVec 尺寸冲突**：pre 模型 chart 指定 `[27 1]`，post 代码推断 `[46 1]` → 编译失败。故不混用。
3. **mode1 被错误 fallback**：`endpoint_valid=false` 时无条件 `modeOverride=2`，把 1e-4 换成 0.017。已修。

## 已完成运行
`ctau_nc/ctau_cp`（Slalom80 8s）、`fh_nc/fh_cp`（FishHook80 8s），QP 均 100%。

## 阶段二判定（C 离线筛 τ）
**常数 τ 不可辨识**：最优撞 30 ms 上界、FishHook 留出段全负、误差主要来自"当前命令保持"的输入假设
（喂真实未来命令后 100 ms 误差降 73–82%）。
→ 按计划止损：停止时延补偿主线，不做近端加密（前提不成立）。

## 已完成
- 阶段一：稳定快照 + 常数 τ 成对（Slalom80、FishHook80 mu=0.9）
- 阶段二：τ 离线筛选与判定（负结果）

## 未完成
- FishHook mu=0.8/0.8 主比较
- 真实 τ/selected_plan/Ia 落盘
- 独立可复现包（缺 8 项，见 FINAL_RESULTS §5）

## 下一动作
向用户交付 best reliable + 诚实负结果；不再发明新 mode。

## 备用（不阻塞主线）
- B 的端点接线：`[4 11]` vs `[4 2]` 尺寸冲突为首因，暂停
- C 的观察 tap：`selected_plan`/`Uabs` 断言已过，待挂到主线快照
