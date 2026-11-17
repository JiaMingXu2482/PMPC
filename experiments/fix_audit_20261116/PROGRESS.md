# P0 有效性检查（进行中）

## 已确认：之前的 P0 结果是路径污染的

`pmpc_mil_fix.slx` 的 `PreLoadFcn` 原样保留了生产模型的回调：

```
root = 'D:\...\Code\Jturn';   addpath(fullfile(root,'pmpc_core'),'-begin'); ...
```

`Code\Jturn` 是 `Controller\MAIN` 的 junction，所以每次 `load_system` 都会把
**生产的** `pmpc_core` 重新放到路径最前，覆盖 `worker_boot` 加的实验副本。

→ `fix_audit_20261116` 目录下已跑出的 `fix_dlc75 / fix_sla80 / fix_fh_m3 / fix_fh_m4`
**全部是生产代码跑出来的**，与 fair_* 一致也就不奇怪了。
**这些结果一律作废，不能用来判断 P0 修复是否有效。**

## 已修：模型回调

`pmpc_mil_fix.slx` 的 `PreLoadFcn` / `InitFcn` 改为指向本实验目录；
`InitFcn` 保留 `init_valve2` + `Iref_init=0.8 / D_init_avg / D_init` 的覆盖。

## 已加：路径断言（仿真前）

`run_fix_fh` 在 `sim` 前逐个打印并断言六个函数解析到本目录：

```
WHICH pmpc_step        = ...\fix_audit_20261116\pmpc_core\pmpc_step.m
WHICH pmpc_preview     = ...\pmpc_preview.m
WHICH prepare_step     = ...\prepare_step.m
WHICH build_prediction = ...\build_prediction.m
WHICH tau_d_lookup     = ...\tau_d_lookup.m
WHICH pmpc_init        = ...\pmpc_init.m
```

六个全部通过断言 ✅

## 当前阻塞

改完后 `sim` 报新错误（**不再是** 之前的 `Fdes` 维度）：

```
无法确定模块 'pmpc_mil_fix/逆模型（1000Hz）/MATLAB Function8'
输入/输出大小
```

即逆模型那个 MATLAB Function 块的 I/O 尺寸推断失败。
怀疑与 P0 改动里 `min(c.MdhiPlan(K:N))` / `max(c.MdloPlan(K:N))` 有关
（尚未隔离验证）。下一步：先只保留 `usePreview` 那一处改动、回退 Md 约束改动，看是否恢复编译。

## 三个子任务已派发（12:55）

| 会话 | 任务 |
|---|---|
| A · ctrl-baseline | 公平性协议：实际生效参数、which 路径、允许差异清单、固定权重理由 |
| B · ctrl-nocomp | 公共实现问题：零界 preview、sorted 电流反推、时序历史、计划移位、QP 冗余 |
| C · ctrl-comp | 执行器与上层 Md 模型一致性：四种量的预测误差、最小补偿候选（离线验证） |
