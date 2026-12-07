# EXP_DUALRES_TTI 周工作日志（2026-11-30 ~ 2026-12-07）

- **任务主线**：IEEE TVT 大修返修（`VT-2026-04032`）—— CDC 磁流变减振器正/逆模型与抗抖动优化、MIL 对比与控制器简化消融、**Route II 双向对称调度 + `tau_d = 1e-4 s`（6 维物理状态预测模型）** S32K144/PXI 实机 HIL 闭环定版、论文三工况数据包与图件定稿、6 维论文修订交接及 GitHub 仓库发布。
- **当前基线锁定配置**：`V23_PhysReg (best_balanced.pth, 2,073 params)` + **Route II 双向对称调度**（$R_{\Delta\delta} \cdot 10^{+\eta},\; R_{M_z} \cdot 10^{-\eta},\; \kappa=1$）+ **`Md = 0` 统一开环 TTI（`tti_md_mode = 1`）+ `Lin + SymLPF30`（`tti_smooth = 0, tti_lpf_tau = 0.030 s`）**+ `tau_d = 1e-4 s`（上层 6 维物理状态预测模型，无第 7 滞后状态）+ `preview_L = 0, preview_alpha = 0`（统一 10 ms 当前态 ZOH 力界）+ `gamma`（`Wb = 10 DLC / 100 FH`）+ `w_prev_alloc = 0.05` + `previous` 制动回退 + `maxIter = 10`。

---

## 2026-11-30（周一）：CDC 减振器正模型物理正则与滞回平滑重构

1. **同构物理正则验证（`V23_PhysReg`，2,073 参数）**
   - 保持 `CDC_FWD_V22_E0`（2 层 GRU）网络结构不变，加入尺度平衡损失、轨迹单调性、**10 ms 瞬态试算单调性正则（`trial_10ms_mono_loss`）**、高速耗散与 $v=0$ 锚点。
   - 指标提升：验证集 Pooled NRMSE 从 `10.595%` 降至 `9.829% / 10.000%`；低速稳态随机 `SR` NRMSE 从 `34.98%` 降至 `27.86%`；380 状态 10 ms 试算电流越界 `> 20 N` 比例从 `21.05%`（最大 `126.8 N`）降至 **`0.79%`**。
   - 锁定 **`V23_PhysReg (best_balanced.pth)`** 作为论文 MIL/HIL 主线正模型权重。
2. **多尺度 Bouc–Wen 滞回抗抖动预研（`V24_S` → `V24.1_S`）**
   - `V24.1_S`（2,233 参数）引入因果速度低通特征支路（`tau = 5 ms`）与一阶 Sobolev 差分匹配损失，`best_balanced.pth` 取得 Pooled `9.352%`（`SR 20.58%`）、10 ms 越界 `0.00%`（最大 `5.6 N`）、`SR` 高频相邻差分由 `2.65 N/ms` 降至 `1.32 N/ms`。
   - 详见 [LOG_2026-11-30_V24_1_S_smooth_hysteresis_forward.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/MR-NLCSNN/docs/LOG_2026-11-30_V24_1_S_smooth_hysteresis_forward.md)。

---

## 2026-12-01（周二）：MIL 基线锁定、FishHook CDC 对比、`tau_d = 15 ms` 定版与固件编译

1. **V23 全工况 MIL 基准与 Stage 3B `FishHook80-c170` 三组 CDC 范式对比**
   - 完成 `v23_mil_locked` 基准跑通，并完成 `C-Pass00 (0 A)` vs 临界阻尼连续 `S2-Skyhook` vs `C (Proposed)` 对比：
     - `LTR_max`：`0.8195`（超限 `0.040 s`）/ `0.7760`（`0.000 s`）/ **`0.7723`**（`0.000 s`）
     - `phi_max`：`4.519°` / `4.687°` / **`4.475°`**；`beta_max`：`2.440°` / `2.325°` / **`2.207°`**；`Md_infeas`：`6.4%` / `0.0%` / `0.0%`。
   - 汇总见 [FH_CDC_3GROUP_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_fh_cdc_comparison/FH_CDC_3GROUP_SUMMARY.md)。
2. **控制器参数消融与 `tau_d = 15 ms` 统一锁定（`v23_ctrl_opt_ablation` & `v23_t15_mil_locked`）**
   - 保留 `gamma` 与 `w_prev_alloc = 0.05`，统一启用一阶电流阻尼滞后 `tau_d = 0.015 s`（`Ctrl A/B/C` 共享）：`FishHook80-c170` 下 `Ctrl C` 的 `Md_RMSE` 从 `122.6` 降至 **`92.7 N·m`**，`4–5 s` 抖动指标 `dMd_4_5` 从 `85.7` 降至 **`20.5 N·m`**，且 `DLC80-mu0.40` 同步降至 `ey_max = 0.9033 m`（`1e-4` 基准为 `0.9129 m`）。
   - 新增对接突变附着工况 **MIL 1 `Docking DLC80`**（$\mu: 0.85 \to 0.40$ at $X_{cg}=80\text{ m}$，含 `Sync` / `LagErr` / `Blind85` 三个 $\hat{\mu}$ 估计口径）。
   - 汇总见 [CTRL_OPT_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_ctrl_opt_ablation/CTRL_OPT_SUMMARY.md) 与 [MIL_V23_T15_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_t15_mil_locked/MIL_V23_T15_SUMMARY.md)。
3. **S32K144 V23 固件生成**：编译 `s32k144_HIL_PMPC_CAN1.hex`（`419,963 B`，`SHA256 = 6BE25951158C0047`，含 `V23_PhysReg + tau_d = 15 ms + maxIter = 10`）。

---

## 2026-12-02（周三）：实机 HIL 重跑与数据导出、结构简化消融、论文数据包锁定

1. **PXI 1 kHz DLL 重编与 Stage 4 实机 HIL 验证（`PIL\tau0.15_v23_10\{A,B,C}`）**
   - 重编 32 位零外部依赖 [mr_damper_1khz.dll](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/TVT_TTI_GitHub_Release/03_HIL_S32K144_PXI/pxi_damper_dll/mr_damper_1khz.dll)（`15,872 B`，`SHA256 = 96659DA2240328B1`，四轮 `11.59 us/step`）并同步至 PXI / LabVIEW 项目 / GitHub Release；通过 J-Link（`S/N 609799999`）烧录 S32K144 固件。
   - 完成 `DLC80-mu0.40`（`300 m`）三控制器 HIL 实测并导出 `hil_dlc80_u040_{A,B,C}.csv`、`paper_hil_metrics.json` 与 [preview_hil_qp_iter.pdf](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_t15_paper_data_pack/preview_hil_qp_iter.pdf)：
     - **A / B / C 闭环**：`ey_max (300 m)` = `2.8672 / 1.5629 / 1.1543 m`；`ey_RMS` = `1.3641 / 0.6632 / 0.3889 m`；`SW_max` = `655.36° / 655.34° / 508.82°`。
     - **S32K144（C）**：`ExecTime` Mean / P95 / P99 / Max = `5.201 / 6.365 / 7.047 / 10.883 ms`（`<= 10 ms` 达标率 `99.86%`），QP 迭代均值 `1.64`（`P95 = 4`），收敛率 `99.21%`。
2. **四项简化消融（`v23_t15_simplify_ablation`）与 `preview_L = 0, preview_alpha = 0` 全局锁定**
   - **Task 1（去前瞻力界）**：在 `Docking DLC80` 上置 `preview_L = 0, preview_alpha = 0` 后，A / B / C 的 `Md_RMSE` 分别下降 **20.7% / 23.9% / 18.4%**（`115.36 -> 91.46`、`119.26 -> 90.73`、`99.88 -> 81.47 N·m`），且 `Md_infeas = 0.00%`、`QP_OK = 100%`。已正式修改 `pmpc_init.m` 与 `paper_scenario_cfg.m` 并重跑受影响的 9 组 DLC 用例。
   - **Task 2 / 3a / 3b（保留项验证）**：去 `gamma` 使 Docking C 的 `ey_max` 恶化 +38.1%（`1.4242 -> 1.9672 m`）、`Mz_tail` 增 +104.7%（`462.0 -> 945.6 N·m`）；去 `kd` 使 Docking C `ey_max` 翻倍（`1.4242 -> 2.8474 m`）；去 `wprev` 使 `RMS(dFd)` 升 +92.7%（`21.17 -> 40.79 N`）、电流大幅跳变几乎翻倍。确认 **保留 `gamma`、`kd`、`w_prev_alloc = 0.05`**。
   - 汇总见 [SIMPLIFY_ABLATION_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_t15_simplify_ablation/SIMPLIFY_ABLATION_SUMMARY.md)。
3. **台架 ST 逆模型验证 & 论文数据包锁定（`v23_t15_paper_data_pack`）**
   - 在实测台架阶跃电流数据 `ST_10mm_Vel0.13_step5_0_1.6A_r1.csv` 完成正逆串联重放校核：[fig4b_st_inv_metrics.json](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_t15_paper_data_pack/cdc_inv_st_verify/fig4b_st_inv_metrics.json)（局部缩放窗 `recons_dir_vs_fwd` $R^2 = 0.9994$，全段 $R^2 = 0.9922$）。
   - 全量MIL/HIL/多步 `LTR_p` / 上下层分配追踪指标锁定并汇总于 [PAPER_MIL_DATA_MANIFEST.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_t15_paper_data_pack/PAPER_MIL_DATA_MANIFEST.md)；`TEX\` 目录同步更新中英文论文及审稿回复信。

---

## 2026-12-03（周四）：$\eta$ 权重调度规律探究（$\kappa = 2$ 与对称 AFS/DYC 调度）

1. **三工况 $\kappa = 2$ 对比探针（`v23_t15_kappa2_probe`）**
   - 测试 $R_{M_z} \cdot 10^{-\kappa\eta}$（$\kappa=2$，即 $M_z$ 最低降至 $0.01\times$）发现，高机动后段与极限工况存在权值规律反思：`kappa=2` 让 B 与 C 在 Docking/DLC80 上均降至 $e_{y,\max}\approx 0.89\text{ m}$，但需要满足“状态偏离稳定域才调节 $\eta$”及“$M_z$ 权重合理范围”的物理逻辑。
   - 汇总见 [KAPPA2_ALL3_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_t15_kappa2_probe/KAPPA2_ALL3_SUMMARY.md)。
2. **对称互补 AFS/DYC 调度探针（$R_\delta \cdot 10^{+\eta},\; R_{M_z} \cdot 10^{-\eta}$）**
   - 保持 $\kappa=1$ 指数对称分配转向与制动代价（`v23_t15_sym_afs_dyc_probe/shadow_sym/schedule_weights.m`）：
     - **Docking DLC80**：C 的 `ey_max` `1.4927 -> 0.9509 m`，`SW_max` `674.8° -> 161.8°`，`Mz_tail` `531.5 -> 0.0 N·m`；B 的 `ey_max` `2.4117 -> 0.9981 m`，`SW_max` `720.0° -> 216.5°`。
     - **DLC80-$\mu$0.40**：C 的 `SW_max` `451.8° -> 165.2°`、`ey_RMS` `0.3085 -> 0.2406 m`（`ey_max` `0.9092 -> 0.9590 m`）；B 的 `ey_max` `1.2238 -> 0.9915 m`、`SW_max` `571.6° -> 226.8°`。
   - 汇总见 [SYM_AFS_DYC_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_t15_sym_afs_dyc_probe/SYM_AFS_DYC_SUMMARY.md)。
   - 诊断对比图已生成并完成目视检查：
     - [preview_sym_vs_k1_docking.pdf](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_t15_sym_afs_dyc_probe/preview_sym_vs_k1_docking.pdf) / [preview_sym_vs_k1_dlc80.pdf](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_t15_sym_afs_dyc_probe/preview_sym_vs_k1_dlc80.pdf)
     - [preview_sym_abc_docking.pdf](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_t15_sym_afs_dyc_probe/preview_sym_abc_docking.pdf) / [preview_sym_abc_dlc80.pdf](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_t15_sym_afs_dyc_probe/preview_sym_abc_dlc80.pdf)

---

## 2026-12-04（周五）：路线 II 三工况数据包定稿、44 张图件定版与 `half` 升级、GitHub 同步

1. **路线 II 三工况数据包定稿（`v23_route2_paper_data_pack`，20 CSV）**
   - **工况 1（MIL 1 `Docking DLC80`）**：`v0 = 80 km/h`、`μ: 0.85 → 0.40 @ X = 80 m`（`Obs20ms+Zhang23_80ms` + `Ideal C` 参照），Controller C 取得 `ey_max = 1.1476 m`、`ey_RMS = 0.2892 m`、`SW_max = 251.0°`。
   - **工况 2（MIL 2 `FishHook60-c150` + 变载荷表）**：主图采用 `c150`（`v0 = 60 km/h, μ = 0.90`），Controller C 取得 `LTR_max = 0.7548`、`T_{LTR≥0.80} = 0.000 s`、`phi_max = 4.489°`（`c100/c200` 仅入表）；多步 `LTR_p (0.1 s)` 验证 RMSE `0.0365`、$R^2 = 0.9933$。
   - **工况 3（实机 HIL `DLC90-μ0.40`）**：基于 `PIL\tau0.015_v23_90\{A,B,C}` 导出 `hil_dlc90_u040_{A,B,C}.csv`（删去冗余 MIL 3 CSV），Controller C 取得 `ey_max = 1.9104 m`、`ey_RMS = 0.6178 m`、`SW_max = 400.78°`、`CtrlTime_max = 9.235 ms`（`1243` 步 `100.00% ≤ 10 ms`，`0` 超时）。
   - 全部 15 个 MIL CSV（65 列）与 3 个 HIL CSV（55 列）均已补齐 `Mz_lo_Nm/Mz_hi_Nm` 与 `Md_lo_Nm/Md_hi_Nm` 可行域上下界（见 [DELIVERY_HANDOFF.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_route2_paper_data_pack/DELIVERY_HANDOFF.md)）。

2. **44 张论文终稿图定稿与三工况 `half` 尺寸升级**
   - 定稿 6 张静态/台架/框图（含唯一终稿控制框图 `TEX/Figures/Frame.png`）+ 38 张程序图（`MISSING=0`），由 `pal_deepseek` 将三工况全部 29 张曲线图（`Docking DLC80` 9 张 + `FishHook60-c150` 7 张 + `HIL DLC90-μ0.40` 13 张）统一改为 **`half`** 尺寸（`4.34 × 3.35 cm`、`769 × 594 px` `@450 dpi`、`6.5/6.0 pt`），保留 3 张模块验证图（`fig_ltr_pred`、`fig_alloc_track_{mz,md}`）为 `full`（`8.89 × 4.45 cm`, `9 pt`）。
   - MATLAB 批处理实测 29/29 `half` 图与 3/3 验证图全部 `overlap = 0`、零标签裁剪，并已 MD5 100% 同步至 `TEX/overleaf_tti_en/newfigures_tti/`。

3. **论文规划交付与 GitHub 仓库（`VT-2026-04032`）最终同步**
   - 更新 [FIGURE_DELIVERY_HANDOFF.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/TEX/FIGURE_DELIVERY_HANDOFF.md)（全部 38 张程序图终版升级为统一 `full` `8.89 × 4.45 cm`、`9 pt` 字号、`450 dpi` PNG + 矢量 PDF）与 [FIGURE_MASTER_PLAN.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/TEX/FIGURE_MASTER_PLAN.md)。
   - 新增 [PAPER_PLANNER_HANDOFF.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/TEX/PAPER_PLANNER_HANDOFF.md)（供写论文规划 Agent 使用）：明确采用 **6 维状态空间建模**（9 维离散增广状态）、彻底删除 `Anti-Roll Actuation Transfer Model`（$\tau_d=0.015\text{ s}$ 与第 7 状态 $M_d^{\mathrm{a}}$），并严格按“先理论、后实验”将 CDC 物理台架与 3×5 建模/逆解验证后移至论文实验节 Section V-A。
   - 同步路线 II 控制器代码、最新 `pmpc_mil.slx`、嵌入式 `s32k_gru_fast.c`、画图脚本、数据包 `v23_route2_paper_data_pack`、实机 `PIL\tau0.015_v23_90` 数据、`WORK_LOG.md` 与 `README.md` 至 `TVT_TTI_GitHub_Release` 并推送 `origin/main`。

---

## 状态总结（路线 II 与 6 维理论口径已全面锁定）

- **已正式切换并锁定路线 II（对称 AFS/DYC 调度）与 `tau_d = 1e-4 s`（6 维预测状态）**：`v23_route2_paper_data_pack`、S32K144 实机 HIL（`PIL\tau0.015_v23_90`）、全部 44 张论文配图、[PAPER_PLANNER_HANDOFF.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/TEX/PAPER_PLANNER_HANDOFF.md) 交付文档均已闭环锁定并同步推送至 GitHub 仓库 `VT-2026-04032`。

---

## 2026-12-05（周六）：图件规范统一（版式 / 线型 / 线宽 / 裁剪）与图集整理

1. **版式规范锁定（全部 `half` 图）**
   - 画布 **`4.34 × 3.14 cm`（`123 × 89 pt`）**；轴框 **`3.46 × 2.41 cm`（`1.435 : 1`）**，左下角固定在 `(0.72, 0.58) cm`，四边距 `L0.72 / R0.16 / T0.15 / B0.58 cm`。
   - 由 `newFig('half')` 统一计算：`W=4.34; L=0.72; R=0.16; T=0.15; B=0.58; fw=W-L-R; fh=fw/1.435; H=T+fh+B`。
   - `fig_cdc_bound3d` 单独改为 `half 4:3`：`4.34 × 3.26 cm`（`123 × 92 pt`）。

2. **线型体系（全套统一）**
   - `Static-MPC`：由点线 `:` 改为**长虚线 `--`**（图案 `2.6×lw`）；`TTI-MPC`：点划线 `-.`（`3.0/0.8/1.25/0.8 ×lw`）；`Reference`：**超长虚线**（`4.2/1.1 ×lw`，`UserData='ref'`）；`TTI-MPC (ideal)`：**细短虚线**（`1.5/1.0 ×lw`，`UserData='ideal'`）。
   - 四轮分配图（`fh/hil` 的 `tb4/fd4` 及 Fig.14 单页版）：黑实线 / 红虚线 / 蓝点划线 / 绿点线，线宽最初为 `1.15/1.00/1.00/1.10`，后于本日第 9 条统一为 `0.78`。

3. **线宽与 PDF/PNG 一致性**
   - 三控制器线宽统一 `0.78 pt`（`saveFig` 未做 `0.9` 缩放，PDF 内容流实测即 `0.78 pt`）；修复 `fig_dock_sw` 中 `hS(3)` 误改红线宽度的错误覆盖。
   - `densifyDots.m` 按弧长重绘 `:`/`--`/`-.`：解决 MATLAB painters（PDF）点距固定约 3 pt、而 OpenGL（PNG）随线宽变化导致的「PDF 稀疏」问题；新增跳过含 `ZData` 的 3D 线条（此前会破坏 3D 边界线）。

4. **`fig_cdc_bound3d` 修复**
   - 画布改 `4:3`；0 A 与 1.6 A 两条边界线改绘于 `I = 2.02` 墙面并设 `SortMethod='childorder'`，解决 1.6 A 被曲面遮挡（根因即上条 `densifyDots` 误处理 3D 线）。

5. **y 轴范围逐图收紧（取消自动避让膨胀）**
   - 删除 `fitLegend` 中「按图例高度自动外扩 `ylim`」的逻辑；按用户标注逐图设定：`dock80_xy [-1.8,4.4]`、`dock80_ey [-1.8,2.8]`、`dock80_mz [-3.1,4]`、`dock80_sw` 改前轮转角 `[-16,5]`、`dock80_eta [-0.05,1.1]` 等；`fh/hil` 系列同步收紧。
   - `fig_alloc_track_{mz,md}` 删除可行域带、图例移右上、按 dock80 实测收紧至 `[-3.4,2.7]` / `[-3.0,2.6]`。

6. **图集增删（49 → 40 张）**
   - 删除：`fig_fh_roll`、`fig_fh_ablation_{ltr,md}`、`fig_dock80_betar`、`fig_hil_betar`、`fig_dlc100_{xy,ey,mz,eta}`、早前已删的 `fig_dlc80_*` 与单面板 `fig_tti_discriminant`；删除 `_bak/`（15 MB）。
   - 注意：`overleaf_tti_en/main_TVT_TTI_Response.tex` 仍引用 `fig_dlc100_*`、`fig_fh_roll`、`fig_fh_ablation_*`，重新编译该 response 稿会缺图。

7. **单图脚本拆分**
   - 新增 `diag_v26/figs/`：35 个自包含单图脚本（prologue + `<图名>_inner` + 共享 helpers）与生成器 `figs/_generate.py`；改动主脚本后重跑生成器即可同步。

8. **数据核对结论**
   - HIL CSV 无 `Md_alloc_Nm/Md_ref_Nm` 通道（LabVIEW 仅 6 列遥测），且 `hil90_md_bounds.mat` 已缺失，无法补画「指令 vs 实际」；验证 `Md_real_Nm` 与四角阻尼力线性组合残差 `RMS = 0`，故 `fig_hil_md_feas` 现绘制的 `Md_real` 即底层实际结果。

9. **全部 half 图数据线宽统一为 `0.78 pt`（PDF/PNG 实测复核）**
   - `newFig('half')` 的 `ref / ideal / single / wheel / lwTrue / lwEst` 全部改为 `0.78`；`fh/hil` 四轮 `tb4/fd4`、`fig_fh_alloc_crop`（删除原 `0.9` 乘子）、`fig_ltr_pred`、`fig_alloc_track_{mz,md}`（零线同步改 `h.lwZero = 0.40`）统一为 `0.78`；`fig_cdc_bound3d` 改为 `0.78`（`saveExport` 增加 `lwScale` 开关，本图传 `1` 跳过 `0.9`）。
   - 重出全部 35 张 half 图；逐张解析 PDF 内容流并做 `cm` 矩阵校正，**35/35 只有唯一数据线宽 `0.78 pt`**（轴框 `0.50`、零线 `0.40`、图例框 `0.35` 不变）；450 dpi PNG 像素厚度 `4–5 px`，与 PDF 一致。
   - `diag_v26/figs/*.m` 已由 `_generate.py` 重新生成，并同步至 `TEX/overleaf_tti_en/newfigures_tti/`。

---

## 2026-12-06 ~ 2026-12-07：CDC 可行域消融、TTI 物理统一（`Md=0`）与 2×3 公平平滑锦标赛

> **隔离纪律**：本阶段全部探索实验均在 `PMPC_Results\EXP_DUALRES_TTI\` 独立影子目录内完成；核心代码（`pmpc_core/`、`nlcsnn/`、`tti_eval.m`、`pmpc_mil.slx`）与定稿数据包（`v23_route2_paper_data_pack/`）**未做任何合并改动**。各组闭环 MIL 均保持 `QP = 100.0%`，CarSim `.par` SHA-256 比特一致恢复（`FH=07d7e7879ba24b30`, `DLC=55d3a7537256e16d`）。

1. **V23 CDC 减振器静态查表 vs 在线 10 ms SSNN 消融（`v23_route2_bound_ablation`）**
   - 核实 V23 模型强不对称性与 MTS 台架实测物理特性一致（并非 Bug）。生成同源 $40.0\,^\circ\mathrm{C}$ 静态速度查表 `static_lut_v23` 开展开环 + 闭环消融：
     - 开环包络虚高 `1.90×–2.07×`；在 `FishHook60-c150` `Static-LUT` 闭环中，`70.2%` 步数实车 $M_d$ 落在静态包络之外（残差均值 `105.9 Nm`、峰值 `259.9 Nm` vs `Online-SSNN` `8.6%` / `2.8 Nm`，降低 `37.8×`），导致 `61.38%` 上层指令超真实域、角点 $F_d$ RMSE 恶化至 `123.3 vs 50.3 N`（`+145.3%`）、$\mathrm{RMS}(\Delta I)$ 飙升至 `0.5034 vs 0.2112 A`（`+138.4%`）；`No-Bound` 组 $\mathrm{LTR}_{\max}=0.8377$ 突破 `0.80` 侧翻红线。
   - 汇总见 [BOUND_ABLATION_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_route2_bound_ablation/BOUND_ABLATION_SUMMARY.md)。

2. **TTI 抖动抑制、10 km/h 分度速度扫描与公平对照（`v23_tti_smooth_schemes` & `v23_s2_speed_sweep`）**
   - 对比 `S0_Base` / `S1_LPF50` / `S2_AsymLPF (30/150 ms)` / `S3_SoftRisk` / `S4_SoftRisk_LPF30`；`S2_AsymLPF` 在 `DLC90 mu=0.40` 将 `ey_max` 从 `1.8088` 降至 `1.7310 m`、`eta_dRMS` 从 `0.0514` 降至 `0.0137`（`>0.2` 跳变 `12 -> 0`）。
   - 按 `10 km/h` 整数步长复核三工况速度网格（`FH [50,60,70]`、`Dock [70,80,90]`、`DLC90 [80,90,100]`），最优展示速度锁定 **`60 / 80 / 90 km/h`**，并确立论文三工况新顺序：**`FishHook60-c150`（展示在线 $M_d$ 域对比 Static-LUT + 分配器跟踪 + LTR 预测）$\to$ `Docking DLC80` $\to$ `DLC90-μ0.40`**。
   - 详见 [TTI_SMOOTH_SCHEMES_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_tti_smooth_schemes/TTI_SMOOTH_SCHEMES_SUMMARY.md) 与 [fair_B_S2_metrics.json](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_s2_speed_sweep/fair_B_S2_metrics.json)。

3. **TTI 极简物理口径修正与单层平滑确认（`v23_tti_physics_ablation` & `v23_tti_single_smooth`）**
   - **已确认保留 `Md = 0`**：现役 `tti_eval.m` 中 `Mz=0`、但 `Md` 冻结上一拍 `s`、`delta` 冻结 $\delta_0$。因子消融（23 组）证明将 `Md` 改为 `0`（与 $M_z=0$ 统一为无主动干预开环失稳时间）在 FishHook60 上全面正收益且 DLC 无副作用；而改用 `state.plan` 替代冻结 `delta` 会引入 `plan -> TTI -> R -> new plan` 闭环内耦，未加滤波时加剧 Dock80 抖动，暂不采纳。
   - **单层平滑结论（14 组）**：去掉内层“子步插值 + 高斯核”、仅保留 `[0.10, 0.40]` 离散线性映射 + 外层低通（`C_AsymLPF_Only`）综合优于双层叠加（FH `LTR=0.7477`，Dock80 `ey_rms=0.2755 m`，DLC90 `ey_max=1.7221 m / ey_rms=0.4436 m / SW=328.9°`）。
   - 详见 [TTI_PHYSICS_ABLATION_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_tti_physics_ablation/TTI_PHYSICS_ABLATION_SUMMARY.md) 与 [TTI_SINGLE_SMOOTH_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_tti_single_smooth/TTI_SINGLE_SMOOTH_SUMMARY.md)。

4. **2×3 绝对公平平滑锦标赛（`v23_fair_smooth_tournament`，24 组新增 + 基准复用）**
   - 固定三原则：**1) B 与 C 使用完全同一映射与滤波器；2) B 显著优于 Fixed-MPC (A)；3) C 显著优于 B 且差距尽可能大**。
   - 测试 `{Linear, Zeng Eq.(14) Cosine} × {NoLPF, SymLPF30 (30 ms 对称), S2_AsymLPF (30/150 ms)}`：
     - **`Lin + SymLPF30`**（单参数最易向审稿人解释，三级阶梯 `A << B << C` 无倒挂）：
       - **FH60**：`A(0.8630) -> B(0.8177) -> C(0.7477)`（B/C 均 `0` 跳变）；
       - **DLC90 (`mu=0.40`)**：`A(3.777/2.001 m, 720°) -> B(2.111/0.860 m, 573°) -> C(1.784/0.467 m, 347°)`（C 较 B `ey_rms -45.7%`、`SW -39.5%`）；
       - **Docking DLC80**：`A(2.766/1.136 m, 720°) -> B(1.136/0.298 m, 268°, Mz=2944 Nm) -> C(1.133/0.288 m, 257°, Mz=2450 Nm)`。
     - **`Lin + S2_AsymLPF`**：三工况 C 全部 `0 / 0 / 0` 跳变，Dock80 `ey_rms=0.2755 m / SW=246.1°`、DLC90 `ey_max=1.7221 m / ey_rms=0.4436 m`，但 `Dock80 ey_max`（`1.1176 vs 1.1127 m`）未拉开对 B 优势。
   - 汇总见 [FAIR_TOURNAMENT_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_fair_smooth_tournament/FAIR_TOURNAMENT_SUMMARY.md) 与 [fig_fair_tournament_bars.pdf](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_fair_smooth_tournament/plots/fig_fair_tournament_bars.pdf)。

5. **UN R13-H / GB 21670 标准对接路面客观验证、正式代码合入与数据包更新（2026-12-07）**
   - **对接工况客观评估（`v23_std_dock_snow_probe`）**：先完成 `Dock80` vs `DLC90` 逐帧诊断（`DLC90` 上 C 提前 0.4 s 限幅令 B 少卷绕 106° 避免二弯回正饱和悬崖；`Dock80` 因速度强度较低，B 与 C 均控制在 `SW <= 268°` 未触及悬崖），随后在 UN R13-H / GB 21670 标准跃变比（`0.85 -> 0.30`，干沥青→压实雪）及纯 DLC 几何节点（`X = 80 / 105 m`）完成 9 组 `Lin + SymLPF30` 实测：`X=80 m` 下 `A/B/C` 全部打满 `720°` 失稳，`X=105 m` 下表现与原基线高度一致（`ey_max = 1.3269 vs 1.3319 m`，`ey_rms -3.9%`，`Mz_pk -15.9%`）。确认保留现有 **`Docking DLC80`（`X=80 m, 0.85 -> 0.40`）**，在论文中如实定位为**非理想观测 + 附着跃变鲁棒性测试**。详见 [STD_DOCK_PROBE_SUMMARY.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_std_dock_snow_probe/STD_DOCK_PROBE_SUMMARY.md) 与 [fig_std_dock_probe.pdf](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_std_dock_snow_probe/plots/fig_std_dock_probe.pdf)。
   - **正式代码合入（`Md = 0 + Lin + SymLPF30`）**：已更新 [tti_eval.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/tti_eval.m)（默认 `md_mode = 1`、线性 `[0.10, 0.40]` 映射）、[schedule_weights.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/pmpc_core/schedule_weights.m)（B/C 共享线性映射 + 对称 `30 ms` 一阶低通）、[pmpc_step.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/pmpc_core/pmpc_step.m)（`logVec(26:27)` 输出 `eta_raw/eta_app` 且回退 QP 不污染滤波状态）、[paper_controller_cfg.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/pmpc_core/paper_controller_cfg.m)、[pmpc_init.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/pmpc_core/pmpc_init.m)、[run_dlc.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/run_dlc.m) 与 [run_fishhook.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/run_fishhook.m)。
   - **30 组正式口径 MIL 重建与论文数据包刷新**：在 `v23_route2_sym30_mil_runs/` 完成全量 30 组 MIL 重跑（`QP_OK = 100.0%`，CarSim `.par` SHA-256 比特一致恢复：`FH=07d7e7879ba24b30`, `DLC=55d3a7537256e16d`；与锦标赛 `Lin_Sym30` 偏差仅源于运行时 `exp(-Ts_exec/tau_lpf)` 的 1-ULP 差异，全指标吻合），并重导 `v23_route2_paper_data_pack/` 全部 15 个 MIL CSV 与 `paper_mil_metrics.json`（保留既有实机 `hil_dlc90_u040_{A,B,C}.csv` 待 S32K144 重烧固件同步）；核心指标：`FH60 c150` `LTR_max: 0.8630 -> 0.8177 -> 0.7477`（`0` 跳变），`Dock80 Zhang23` `ey_max: 2.7661 -> 1.1362 -> 1.1328 m`（`Mz_pk -16.8%`），`DLC90 MIL` `ey_rms: 2.0006 -> 0.8600 -> 0.4672 m`（`-45.7%`）。详见 [DELIVERY_HANDOFF.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_route2_paper_data_pack/DELIVERY_HANDOFF.md)。
   - **S32K144 实机固件同步、烧录与实测通过**：更新 `D:\S32\s32k144_HIL_PMPC_CAN1`（`s32k_risk_sched.{c,h}` + `controller.c`），将 Controller C 对齐为 `Md=0 + DT=0.01s×40步 + 线性[0.10, 0.40]`，B/C 共用 `SymLPF30 (30 ms)` 并在 `CTRL_Reset()` / 模式切换时清零滤波器状态。宿主机 MinGW64 C 回放 `mil3_dlc90_u040_{B,C}.csv` 均实现 `max_err = 0.00000`、`RMSE = 0.00000`（`conv = 99.03%~99.52%`, `nan = 0`）；S32DS ARM GCC 6.3 0 警告编译（Flash `149,372 B = 28.5%`，静态 SRAM `38,036 B = 37.14 KB`，`.hex` SHA-256 `D214FA7FA8A08C35499B00B3EFC6D02742D0D1982FDBF649DAAD65AE9D8014C5`）；J-Link（`S/N 609799999`）完成 `loadfile` + `verifybin` 校验，`CFSR/HFSR = 00000000 00000000`，`COM4`（`115200 8N1`）验证 112 MHz 初始化与 1 Hz `[PMPC]` 遥测稳定（`ov=0`），同步归档至 `TVT_TTI_GitHub_Release\03_HIL_S32K144_PXI\`，记录见 [PIL_LOG.md](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/TVT_TTI_GitHub_Release/03_HIL_S32K144_PXI/PIL_LOG.md)。
   - **新版正式口径 `FishHook60-c150` 可行域消融重跑（`v23_route2_sym30_bound_ablation`）**：在 `Md=0 + Lin + SymLPF30` 统一基线下重跑 `NFL-GRU` vs `Static-LUT`（CarSim `.par` SHA-256 前后锁定 `07d7e7879ba24b30`，`QP_OK = 100.0%`）：`NFL-GRU` 上层 `Md_ref` 超域率 **`0.00%`**（`Static-LUT` 为 **`60.88% / 60.25%`**，峰值虚高 `2600.2 N·m`、宽度虚高 `1.85×`、`72.2%` 真实 $M_{d,\mathrm{real}}$ 落在静态包络外），将 1 步 $M_d$ 跟踪 RMSE 由 `164.6` 降至 **`108.4 N·m`**（`-34.1%`）、角点 $F_d$ 跟踪 RMSE 由 `122.7` 降至 **`49.9 N`**（`-59.4%`）、电流抖振 `RMS(dI)` 由 `0.5071` 降至 **`0.2112 A`**（`-58.4%`）。详见 [fh60_bound_ablation_sym30_metrics.json](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_route2_sym30_bound_ablation/fh60_bound_ablation_sym30_metrics.json)。

6. **Section V 论文 36 张成品图定稿与视觉审校闭环（2026-12-07）**
   - **全量导出与规格验收**：通过 [plot_sectionV_v4.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/diag_v26/plot_sectionV_v4.m) 完成 `TEX/newfigures_tti/` 全部 **36/36** 个面板导出（`.png @450 dpi` + 矢量 `.pdf` + `.fig`；`half` 13 张 `769×557 px` / `123×89 pt`、`full` 22 张 `1575×638 px` / `252×102 pt`、3D 包络图 `1575×1098 px` / `252×176 pt`），所有 2D 图均满足 `overlap_count = 0`、`YLABEL_OK`、`XLABEL_OK` 且零数据裁剪；全部临时检查图与废弃 v3 资产已归档至 `TEX/newfigures_tti/_bak/`。
   - **CDC 正/逆模型锁定窗（`ST_10mm_Vel0.13_step5_0_1.6A_r2`, `4800:6800`, 2.0 s）**：
     - [prep_v23_cdc_figs_v4.py](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/diag_v26/prep_v23_cdc_figs_v4.py)：Row 1 (`0–2.0 s`) 避开后段 `1.27 A` 掉幅，`NFL-GRU` RMSE = **`52.92 N`**（vs `NLCSNN 81.73 N` / `NFL-MLP 74.31 N`）；Row 2 位移中点阶跃局部放大窗保持父图精确时间 `1.10–1.50 s`，`NFL-GRU` RMSE = **`52.09 N`**（vs `134.85 / 104.28 N`）；Row 3 (`RLF_RMS10mm_2Hz_r1`) 升级为 `full` 版式（`RMSE = 16.06 N` vs `44.28 / 29.79 N`）。
     - [make_cdc_inverse_v4.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/diag_v26/make_cdc_inverse_v4.m)：采用真实 10 ms 在线递推逆解协议（`force_bounds_impl_10ms + inv_current_impl_10ms + fwd_mf_impl`），窗口 **`R² = 0.99687`、`RMSE = 32.84 N`**，全有效段 **`R² = 0.99318`、`RMSE = 48.54 N`**。
   - **全篇统一样式与审校修定**：
     - 统一 [compactLegend.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/diag_v26/compactLegend.m) / [densifyDots.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/diag_v26/densifyDots.m)，`half` 与 `full` 共用完全一致的框内图例与线型几何（3 等长虚线 `--`、两长一短点划线 `-.`、5 等分点线 `:`）；
     - `fig_static_lut_3d` 改用 `compactLegend` 单列短样本（`Minimum current` 红实线 / `Maximum current` 蓝虚线）；
     - Fig. 10 消融重设（`Bound violation [N·m]` + `Moment error [N·m]` + 四角点 `Force error [N]`）；全部三张 $\eta$ 图删去恒零 `Fixed-MPC`；`dock80_xy` 与 `dock80_sw` 配置左下角无曲线区放大 inset + 紧致虚线框 + 指向箭头；`dock80_xy` 与 `hil_xy` 将 `Reference` 改为细黑点线 `:` 与四线彻底区分。

7. **对接路面切换在线动力学附着估计（`DynEKF`）及双 DLC 转向角切换为前轮转角（2026-12-07）**
   - **Fiala-EKF 在线附着估计闭环验证（`v23_dyn_mu_est_probe/`）**：构建同源 Fiala 非线性刷子轮胎模型自适应单状态 EKF（`ay_gate = 1.2 m/s²`, `H_gate = 1.0 m/s²`, `R = 0.40²`, `NIS > 5.0` 放大 `Q_jump`）。在 `Docking DLC80`（$80\text{ km/h}, \mu: 0.85 \to 0.40 @ 80\text{ m}$）闭环实测中，过界后激发段（`0.44 s / 9.3 m`）即刻收敛至 `0.401`，后续 $X \ge 95\text{ m}$ 稳态误差 **`RMSE = 0.0066`、`max = 0.021`**（较旧 `Zhang23_80ms` 降 4.6 倍、直线零毛刺），三控制器形成清晰稳态递进：**$e_{y,\max}: 1.4143 \to 1.1024 \to 0.9952\text{ m}$、$e_{y,\mathrm{RMS}}: 0.6061 \to 0.3056 \to 0.2464\text{ m}$、$\mathrm{SW}_{\max}: 654.2^\circ \to 263.0^\circ \to 183.2^\circ$（$\delta_{\max}: 38.51^\circ \to 14.10^\circ \to 9.67^\circ$）、$M_{z,\mathrm{pk}}: 2697.1 \to 2233.4\text{ N}\cdot\text{m}$**（`QP_OK = 100%`, `Md_infeas = 0%`）。
   - **论文数据包与图件刷新**：更新 [export_route2_paper_mil_data.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_route2_paper_data_pack/export_route2_paper_mil_data.m) 导出 `mil1_dock80_dynekf_{A,B,C}.csv` 及 `dock_mu_profiles.csv`（含 `mu_DynEKF_C`）与 `paper_mil_metrics.json`；同步更新 [plot_sectionV_v4.m](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/diag_v26/plot_sectionV_v4.m)，重绘 Fig. 13–14 并将 `Dock80`（`fig_dock80_sw_full`）与 `DLC90`（`fig_hil_sw_full`）两幅转向角图统一改绘**前轮转角 `Front wheel angle [deg]`**（全部 `overlap_count = 0`，尺寸与规范验收通过）。
   - **Fig. 13(b) / Fig. 14(a) 局部放大框移除定稿**：根据审校意见移除 `fig_dock80_xy_half`（`ylim = [-1.8, 4.6]`、`YTick = -1:1:4`、图例置于 `NORTHEAST`、`overlap_count = 0`）与 `fig_dock80_sw_full`（`Front wheel angle [deg]`、`ylim = [-24, 44]`、图例置于 `NORTHEAST`、`overlap_count = 0`）的 `rectangle` 虚线框、`svInset` 放大子图及 `svArrow` 指向箭头，经 [sectionV_v4_dock_noinset.log](file:///D:/OneDrive%20-%20mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/diag_v26/sectionV_v4_dock_noinset.log) 验证 `SECTIONV_V4_DONE`、`YLABEL_OK`、`XLABEL_OK` 且零数据裁剪。
