# 三会话派发记录（主审接管后）

## 唯一的实验 root（不再用"27列版本/B版本"这类模糊命名）

```
D:\OneDrive - mail.scut.edu.cn\Thesis\Code\Controller\MAIN\experiments\fix_audit_20261116
```

| 项 | 内容 |
|---|---|
| 模型 | `pmpc_mil_fix.slx`（未接端点版，chart in=6/out=7，编译通过） |
| 代码 | `pmpc_core/`（B 分支 t5 快照，logVec 27 列） |
| 回调 | `PreLoadFcn` → `paths_fix.m`；`InitFcn` → `init_valve2.m` + `Iref_init=0.8` |
| 结果 | `results/pair_sla80_nc.mat`、`results/pair_sla80_cp.mat` |

## 指标 schema（唯一权威）

`logVec`: 1 ey[m], 2 epsi[rad], 3 phi[rad], 4 p[rad/s], **5 LTR**, **6 Md_actual**, **7 Md_cmd**,
8/9 MdloPlan/MdhiPlan, 18 Mz_cmd, 19 SW[deg], **20 Vx[m/s]**, 21 r[rad/s], 24 QP_OK, 25 candidate_used

⚠ 主审前版表格把 5/6/7 用错，且 `Vx_min` 未换算 km/h，**已撤回**。

## 第四轮（18:24）

| 会话 | 任务 | 日志 | 验收点 |
|---|---|---|---|
| A | T1 按正确 schema 重算 pair MAT（不重跑）；T2 baseline `-c.MdLTR` → `-[m;-m]` + 正负 m 区间验证 + 核对 pmpc_core | `r7A.out` | `CORRECTED_PAIR_RESULTS.md` |
| B | B1 tau 是否真被用上（六字段固定尺寸诊断、params 解析、build_prediction 第四参）；B2 端点接线逐步定位首因 | `r7B.out` | mode1≈1e-4 vs mode3 明显不同；preview/QP 一致 |
| C | C1 v7.3/Dataset 转 v7；C2 纠正 plan/u_prev 语义 + 清零移位前加固定尺寸 tap | `r7C.out` | 可读 struct + raw_plan 真值 |

## 约束
实验副本内；不 merge/push；共享 CarSim 串行；异步 + 短轮询，禁长 sleep。
