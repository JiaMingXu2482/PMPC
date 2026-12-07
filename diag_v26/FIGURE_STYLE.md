# 论文图规格（Figure Style Spec）

适用：IEEE TVT 投稿 `main_TVT_TTI`，MATLAB 出图，矢量 PDF 进 LaTeX / Word。
最后更新：2026-12-07（full 版定稿：8.89×3.60 cm + 1.0 pt 线宽 + 图框左移）。

---

## 1. 两套版式

只允许两种画布，不允许"差不多大"的第三种。

| 项 | half | full |
|---|---|---|
| 画布 W×H | **4.34 × 3.14 cm** | **8.89 × 3.60 cm** |
| PDF 页面 | 123 × 89 pt | 252 × 102 pt |
| 边距 L / R / B / T | 0.72 / 0.16 / 0.58 / 0.15 cm | **1.05 / 0.42 / 0.86 / 0.20 cm**（左边距按 4 字符刻度设计，见 §6.1） |
| 图框（axes） | 3.46 × 2.411 cm（ratio 1.435） | **7.42 × 2.54 cm（ratio 2.92）** |
| 刻度字号 | 6.0 pt | 8.0 pt |
| 轴标签字号 | 6.5 pt | 8.0 pt |
| 图例字号 | 6.0（放不下退 5.5）pt | **6.2 pt**（swatch 7.74 pt） |
| 数据线宽 | 0.78 pt | **1.00 pt** |
| 轴框线宽 | 0.50 pt | 0.55 pt |
| 网格 | `:` 0.40 pt，alpha 0.18 | `:` 0.45 pt，alpha 0.18 |
| 零线 | 0.40 pt，`[0.2 0.2 0.2]` | 0.45 pt，`[0.2 0.2 0.2]` |
| 字体 | Times New Roman | Times New Roman |
| 坐标轴颜色 | `[0.15 0.15 0.15]`，TickDir in，box on | 同左 |

**half** 用 `plot_v23_route2_mil_figs.m :: newFig('half')`。
**full** 用 `newFullFig.m` + `fullLegend.m`（本目录），两者是唯一入口，不要另写一套数字。

full 的 3.60 cm 是 2026-12-06 在真实 IEEEtran 页面里比出来的：3.70 偏高、3.50 偏扁，2.92 的框比例最平衡；
L=0.75 / R=0.72 是把图框左移 3 mm 的结果，此时 8 pt 的 y 轴标签左边缘距画布边只剩 2 mm，**这是硬边界**。

---

## 2. 轴标签长度约束（容易踩）

y 轴标签是**以图框中心为基准旋转居中**的，所以它的长度受"中心到画布上沿的距离"限制：

- full：图框中心距底 `0.86 + 2.54/2 = 2.13 cm`，画布高 3.60 cm → 标签最长 ≈ **2.9 cm**。
  实测 8 pt 下 `Velocity [km/h]`（15 字符）占 1.83 cm，约 0.12 cm/字符 → 上限约 **24 字符**。
- half：中心 `0.58 + 2.411/2 = 1.79 cm`，画布 3.14 cm → 上限 ≈ 2.7 cm，6.5 pt 下约 **27 字符**。

实测教训：`Longitudinal velocity [km/h]`（29 字符）在 full 画布里一定被裁，必须改成 `Velocity [km/h]`。
不确定时就让脚本打印 `YLABEL_OK` / `WARNING_LABEL_CLIP`（用 `ax.YLabel.Extent` 判断），不要靠目测。

---

## 3. 颜色与线型

### 3.1 三控制器对比（Docking / FishHook / HIL）

| 控制器 | 颜色 | 线型 |
|---|---|---|
| Fixed-MPC | `[0 1 0]` 绿 | 实线 `-` |
| Static-MPC | `[0 0 1]` 蓝 | 长虚线 `--` |
| TTI-MPC | `[1 0 0]` 红 | 点划线 `-.` |
| Reference path | `[0 0 0]` 黑 | 超长虚线（`UserData='ref'`） |
| Ideal TTI | `[1 0 1]` 品红 | 短细虚线（`UserData='ideal'`） |

### 3.2 四角分配（FL / FR / RL / RR）

| 角 | 颜色 | 线型 |
|---|---|---|
| FL | `[0 0 0]` 黑 | 实线 |
| FR | `[1 0 0]` 纯红 | 虚线 |
| RL | `[0 0 1]` 纯蓝 | 点划线 |
| RR | `[0 1 0]` 纯绿 | 点线 |

统一写法：`cl={[0 0 0],[1 0 0],[0 0 1],[0 1 0]}; ls={'-','--','-.',':'};`
（纯绿 `#00FF00` 打印偏淡，若评审反馈看不清，改 `[0 0.75 0]`。）

### 3.3 其它

- 可行域填充：`[0.70 0.80 0.92]`，`EdgeColor='none'`，`uistack(hF,'bottom')`。
- 浅色阴影带（Lead/Lag）：`FaceAlpha 0.12`；若要求 PDF 无透明，用预混合实色。

---

## 4. 虚线一致性（PDF vs PNG）

MATLAB 的 painters（`-dpdf -vector`）画 `:`/`--`/`-.` 用固定 ~3 pt 周期，OpenGL（`-dpng`）按线宽缩放，
同一张图 PDF 和 PNG 会不一样密。**导出前必须调用 `densifyDots(f)`**，它按屏幕弧长重画成线段：

| 线型 | 图案（× 线宽，pt） |
|---|---|
| `:` | `lw*[0.90 1.05]` |
| `--` | `lw*[2.60 1.00]` |
| `--` + `UserData='ref'` | `lw*[4.20 1.10]` |
| `--` + `UserData='ideal'` | `lw*[1.50 1.00]` |
| `-.` | `lw*[3.00 0.80 1.25 0.80]` |

注意：
- 3-D 线（有 `ZData`）会被跳过，`densifyDots` 只处理 2-D。
- `yline`/`xline` 是 ConstantLine，函数内部会先转成普通 line 再处理。
- 线宽改粗后（如 1.0 pt）虚线段同比变长，这是期望行为；若只想加粗不想拉长虚线，单独调 `pat`。

---

## 5. 图例

- 一律用 `compactLegend`（half）或 `fullLegend`（full），**不用** MATLAB 默认 `legend()`。
- 硬性要求：**`overlap_count = 0`**，即图例框不压任何曲线。
- 放不下时按顺序尝试：换角（NE→NW→SE→SW）→ 降字号 → 改列数；**禁止**靠放大 xlim/ylim 来腾地方。
- 图例框线宽：half 0.35 pt，full 0.40 pt；白色不透明底，边框 `[0.15 0.15 0.15]`。
- 无标题（title），标题信息交给图注。

---

## 6. 坐标轴

### 6.1 左边距为什么定 1.05 cm

y 刻度位数在各图之间不一样：`80` 两字符、`0.4` 三字符、`-800` 四字符（含负号）。
四字符刻度比两字符宽约 2.3 mm，**左边距必须按最宽的那一档一次性设计**，否则
`Damping force [N]` 这类标签会被推出画布。

所以 full 的左留白固定 **1.05 cm**（= 0.05 余量 + 0.28 标签 + 0.12 间隙 + 0.60 四字符刻度），
右留白 0.42 cm，轴框恒为 7.42 × 2.54 cm。

**不要按图调整左边距**：
- 两字符刻度的图左边会多一点空白，这是有意的——全套图共用一套几何，放并排时才齐；
- 若某图确实需要更宽的刻度（5 字符以上），改的是**刻度方案**（换单位、缩小数量级），不是边距。

例外：`fig_cdc_val_*` 那 6 张（CDC 验证拆图）同时带长 y 标签、双 y 轴和 `-1000` 级刻度，
固定用 L = 1.00 cm（half）/ 1.15 cm（full），六张彼此一致；它们是一组，不与上面 35 对混排。

### 6.2 其它

- `xlim`/`ylim` 显式给定，**紧贴数据**；不要为了"全部展示"把范围放大（会被审稿人抓）。
- 刻度取整数步长（0:2:14、-800:400:800 这类），端点刻度不能被裁。
- 有物理零点时画 y=0 细灰线，`HandleVisibility='off'`。
- 多子图（(a)(b)(c)）各自独立成一张 half 图，不拼 tilelayout，方便排版。

---

## 7. 导出

```matlab
set(findall(h.f,'-property','FontName'),'FontName','Times New Roman');
set(h.f,'PaperUnits','centimeters','PaperSize',[h.W h.H], ...
      'PaperPosition',[0 0 h.W h.H],'PaperPositionMode','manual');
densifyDots(h.f);                       % 必须在 print 之前
savefig(h.f, fullfile(out,[name '.fig']));
print(h.f, fullfile(out,[name '.pdf']), '-dpdf','-vector');
print(h.f, fullfile(out,[name '.png']), '-dpng','-r450');
```

- **禁止 `exportgraphics`**：它按内容裁页，页面尺寸会变成 117×86 / 191×126 之类，插进 LaTeX 尺寸全乱。
- 输出目录：`TEX/newfigures_tti/`；一图三件套 `.pdf` / `.png` / `.fig`。
- 论文只插 PDF（矢量），PNG 仅用于预览和审阅。

---

## 8. 自检（必须打印到日志）

| 检查 | 通过标准 |
|---|---|
| PDF 页面 | half `123×89 pt`，full `252×102 pt` |
| PNG 尺寸 | half `769×557 px`，full `1575×638 px`（450 dpi） |
| 轴标签 | `XLABEL_OK` / `YLABEL_OK`：Extent 完整落在 `[0,W]×[0,H]` 内 |
| 图例 | `overlap_count = 0`，且框宽高 < axes 尺寸 |
| 数据 | 打印数据 min/max 与 ylim 对比，确认没有被裁 |

---

## 9. 代码骨架

### full

```matlab
h  = newFullFig();  ax = h.ax;          % 8.89x3.60 cm, axes 7.42x2.54, L=1.05
h1 = plot(ax,tA,yA,'-', 'Color',[0 1 0],'LineWidth',h.lw);
h2 = plot(ax,tB,yB,'--','Color',[0 0 1],'LineWidth',h.lw);
h3 = plot(ax,tC,yC,'-.','Color',[1 0 0],'LineWidth',h.lw);
xlim(ax,[0 14]); ylim(ax,[73 81.2]); set(ax,'XTick',0:2:14,'YTick',74:2:80);
xlabel(ax,'Time [s]','FontSize',h.fsLab);
ylabel(ax,'Velocity [km/h]','FontSize',h.fsLab);   % <= 24 字符
fullLegend(h,[h1 h2 h3],{'Fixed-MPC','Static-MPC','TTI-MPC'},'<tag>','southwest');
saveFullFig(h,'<tag>');                            % 导出 + 全部审计
```

`saveFullFig` 会打印：`FIT / YLABEL_OK / XLABEL_OK / AUDIT pdf=252x102 pt png=1575x638 px`。

### half

```matlab
h  = newFig('half');  ax = h.ax;        % 4.34x3.14 cm, axes 3.46x2.411
hs = drawCtrl(h, tC,yC, tB,yB, tA,yA);  % 自动用绿/蓝/红 + 0.78 pt
finish(h,'Time [s]','Yaw rate [deg/s]',[0 8],[-40 40],0:2:8,-40:20:40);
fitLegend(h,hs,nm(),'<tag>',3,'northeast',1,true);
saveFig(h,'<tag>');
```

---

## 10. 文件组织与命名

- **每张图都出 half + full 两版**，文件名带尺寸后缀：

  ```
  TEX/newfigures_tti/fig_dock80_vx_half.pdf   (123x89 pt)
  TEX/newfigures_tti/fig_dock80_vx_full.pdf   (252x102 pt)
  ```

  不带后缀的旧文件（`fig_dock80_vx.pdf` 等）是历史遗留，不要再用。

- 主脚本 `plot_v23_route2_mil_figs.m` / `plot_v23_route2_hil_figs.m` 用一个循环切换尺寸：

  ```matlab
  global FIG_SZ
  for k = 1:2
      if k == 1, FIG_SZ = 'half'; else, FIG_SZ = 'full'; end
      fig_dock_mu(T); ...           % 内部 newFig('half') 会被 FIG_SZ 覆盖
  end
  ```

  `newFig` 读全局 `FIG_SZ`，图函数本身不用改；`saveFig` 自动加 `_half` / `_full`。

- 不在主脚本里的图（CDC 两张）用 `newPanelFig(sz)` + `saveFullFig(h,name)`，
  后者同样自动加后缀。

- 一张图一个独立脚本，放在 `diag_v26/figs/`；数据路径写绝对路径。
- 只依赖 `compactLegend` / `densifyDots` / `newFullFig` / `fullLegend` /
  `newPanelFig` / `saveFullFig` 这几个 helper。
- 不要为了"整理"批量重命名或移动已有结果文件。


---

## 11. 变更记录

| 日期 | 变更 |
|---|---|
| 2026-12-05 | half 统一 4.34×3.14 cm；四角分配改纯红/纯蓝/纯绿；可行域填充加深为 `[0.70 0.80 0.92]` |
| 2026-12-06 | full 候选 4.04 / 3.70 / 3.40 / 3.10 cm 在 IEEEtran 页内比较，选定 3.70 → 再调 3.60 |
| 2026-12-07 | full 定稿 8.89×3.60 cm（ratio 2.92），L/R = 0.75/0.72（图框左移 3 mm），数据线 1.00 pt |
