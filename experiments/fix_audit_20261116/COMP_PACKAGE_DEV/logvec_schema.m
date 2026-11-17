function S = logvec_schema()
%LOGVEC_SCHEMA 唯一权威的 logVec 列定义（25 行基线版 / 27 行协调版通用）。
%
%   S = logvec_schema();
%
% 返回 1×N struct 数组，每个元素是一列：
%   .idx      列号（1 基）
%   .name     字段名
%   .unit     单位（'m','rad','rad/s','-','N','N*m','deg','m/s'）
%   .in27     该列是否只存在于 27 行版（false = 两个版本都有）
%   .nanBase  25 行基线版该列是否为 NaN（基线不控 Md/不写 Fdes）
%   .agg      推荐聚合方式：'max_abs' | 'rms' | 'mean_abs' | 'last' | 'none'
%   .note     口径备注
%
% ---- 口径（不要各自发挥，改这里就够）----------------------------------
%
%   * 源：pmpc_core/pmpc_step.m 的 logVec；baseline 的 pmpc_base_step.m 写
%     同一套前 25 列（6-9、14-17 填 NaN，因为基线没有 Md 决策量）。
%   * 时间窗：**默认 t >= 1 s**（原任务口径）；全程 0..T 必须显式声明，
%     且两个窗口的峰值通常相同、只有 RMS 会变（别把 RMS 当峰值用）。
%   * LTR 超限时长 = sum(dt_k)，求和条件 |LTR_k| > 阈值 且 k <= n-2
%     （末点没有后继区间，不能用 n*Ts 或 count*Ts，会多算最多一个 Ts）。
%   * ey_rms = sqrt(mean(ey.^2))，不减均值、不按窗长归一化到峰值。
%   * Vx 单位是 **m/s**（Estimator 里已 ÷3.6）。km/h = Vx*3.6。
%     速度损失 = 目标车速[km/h] - Vx_min[km/h]。
%   * QP 三态：第 24 列 1=成功、0=求解失败、-1=本拍未尝试（例如 meas 无效提前返回）。
%     统计时**分母只算第 24 列 >= 0 的帧**，-1 不能计入失败。
%     第 25 列 =1 表示用了"投影上一拍计划"的回退方案。
%   * 峰值一律 max(abs(x))；"均值"用 mean(abs(x))，不要用 mean(x)（会互相抵消）。
%   * 27 行版的第 6/7 列是 Md_actual / Md_cmd，**必须分列**：
%     实测中"峰值相近"不能证明跟踪紧，要看全序列误差与相关（见 CORRECTED_PAIR_RESULTS.md）。
%   * baseline 的 25 行版：第 6-9（Md）与 14-17（Fdes）是 NaN，10-13（Fd）有值。任何按列号取数的脚本都应该先用
%     S(i).nanBase 判断该列是否可用，而不是假定所有文件同构。
%
% 用法：
%   S = logvec_schema();
%   j = find(strcmp({S.name}, 'LTR'));   D(S(j).idx, :);
%   names = {S(~[S.in27]).name};         % 两版都有的列

c = @(idx, name, unit, in27, nanBase, agg, note) ...
    struct('idx', idx, 'name', name, 'unit', unit, 'in27', in27, ...
           'nanBase', nanBase, 'agg', agg, 'note', note);

S = [ ...
 c( 1,'ey',        'm',     false,false,'max_abs', '横向误差')
 c( 2,'epsi',      'rad',   false,false,'max_abs', '航向误差；报表用 deg')
 c( 3,'phi',       'rad',   false,false,'max_abs', '侧倾角；报表用 deg')
 c( 4,'p',         'rad/s', false,false,'max_abs', '侧倾角速度')
 c( 5,'LTR',       '-',     false,false,'max_abs', '(Fz1+Fz2-Fz3-Fz4)/sum(Fz)，测自 CarSim')
 c( 6,'Md_actual', 'N*m',   false,true ,'max_abs', 'Bd''*Fd 实测被动阻尼力矩')
 c( 7,'Md_cmd',    'N*m',   false,true ,'max_abs', '控制器 Md 命令（与 6 分列）')
 c( 8,'Md_min',    'N*m',   false,true ,'max_abs', '力界下界（首节点）')
 c( 9,'Md_max',    'N*m',   false,true ,'max_abs', '力界上界（首节点）')
 c(10,'Fd_L1',     'N',     false,false,'none',    '四角阻尼力，CarSim 符号（压缩为正）')
 c(11,'Fd_L2',     'N',     false,false,'none',    '')
 c(12,'Fd_R1',     'N',     false,false,'none',    '')
 c(13,'Fd_R2',     'N',     false,false,'none',    '')
 c(14,'Fdes_L1',   'N',     false,true ,'none',    '期望阻尼力（基线恒 NaN）')
 c(15,'Fdes_L2',   'N',     false,true ,'none',    '')
 c(16,'Fdes_R1',   'N',     false,true ,'none',    '')
 c(17,'Fdes_R2',   'N',     false,true ,'none',    '')
 c(18,'Mz_cmd',    'N*m',   false,false,'max_abs', '横摆力矩命令（**不是** SW）')
 c(19,'SW',        'deg',   false,false,'max_abs', '方向盘角')
 c(20,'Vx',        'm/s',   false,false,'last',    '**m/s**，km/h = *3.6')
 c(21,'r',         'rad/s', false,false,'max_abs', '横摆角速度')
 c(22,'dMz',       'N*m',   false,false,'mean_abs','本拍 Mz 增量')
 c(23,'dMz_max',   'N*m',   false,false,'none',    '增量上限')
 c(24,'QP_OK',     '-',     false,false,'none',    '1=成功 0=失败 -1=未尝试；分母只算 >=0')
 c(25,'candidate', '-',     false,false,'none',    '1=用了投影上一拍计划的回退')
 c(26,'w_stab',    '-',     true ,false,'last',    '本拍生效的稳定性松弛权重（27 行版）')
 c(27,'w_LTR',     '-',     true ,false,'last',    '本拍生效的 LTR 松弛权重（27 行版）')
];
end
