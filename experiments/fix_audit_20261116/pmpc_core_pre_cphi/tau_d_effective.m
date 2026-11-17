function tau_d = tau_d_effective(M, Inow, Inext, vmag, modeOverride)
%TAU_D_EFFECTIVE 单角时滞常数 [s] —— preview 与 QP 共用的唯一口径。
%
%   tau_d = tau_d_effective(M, Inow, Inext, vmag)
%
% 输入（都是标量，单角）：
%   M       params.M
%   Inow    当前电流 [A]（0..1.6），只在 mode 3/4 用
%   Inext   目标电流 [A]（0..1.6），只在 mode 3/4 用
%   vmag    该角压缩速度幅值 [mm/s]，mode 2/3/4 用
%
% 口径（与 COORDINATION 的三条定义一致，数值一律不改）：
%   mode 1：常数 M.tau_d（noComp 用 1e-4；comp25 用 0.025 等）
%   mode 2：只按速度查表（50→0.017，100→0.019，200→0.022，分段线性、末段饱和）
%   mode 3/4：三维表 tau_d_lookup(Inow, Inext, vmag)（电流方向性在这里体现）
%
% 为什么单独抽成函数：
%   preview 与 QP 必须用**同一个** tau，否则预测矩阵与代价/约束不自洽。
%   preview 拿不到本拍力界（会成环），只能用上一拍电流状态；
%   QP 本拍有力界，但为了与 preview 一致，同样先算电流再走这个函数。
%   把口径写在一处，才谈得上"共用"。
%
% 注意：Inow/Inext 必须来自**未排序**的 F_at0/F_at16 反推（见 AUDIT_COMMON_IMPL.md
% 第 2 条：这套 CDC 是"电流越大越软"，用 min/max 排序的区间反推会镜像）。

if nargin<5, modeOverride = []; end
if isempty(modeOverride)
    if isfield(M,'tau_d_mode'), mode = M.tau_d_mode; else, mode = 1; end
else
    mode = modeOverride;   % 保守分支用：临时按 mode 2 查表（不复制 struct）
end

switch mode
    case 2
        tau_d = tau_d_vmag(vmag);
    case {3,4}
        tau_d = tau_d_lookup(Inow, Inext, vmag);
    otherwise
        tau_d = M.tau_d;
end
tau_d = max(tau_d, 1e-4);      % 下限：避免 1/tau_d 发散（与 build_prediction 一致）
end

function tau_d = tau_d_vmag(vmag)
% mode 2 的速度表：标定来自减振器力阶跃 t10-90（17/19/22/22 ms）
if vmag <= 50
    tau_d = 0.017;
elseif vmag <= 100
    tau_d = 0.017 + 0.002*(vmag-50)/50;
elseif vmag <= 200
    tau_d = 0.019 + 0.003*(vmag-100)/100;
else
    tau_d = 0.022;
end
end
