function tau_d = tau_from_state(M, state, meas, params)
%TAU_FROM_STATE preview 用的单拍 tau —— 只用"上一拍已可获得"的量，无代数环。
%
%   tau_d = tau_from_state(M, state, meas, params)
%
% 数据链（无环）：
%   pmpc_step(第 k-1 拍) ──写入──> state.Inow4 / state.Inext4 ──Unit Delay──>
%   pmpc_preview(第 k 拍) 读 state 算 tau ──> build_prediction ──> QP(复用同一套 Y/y)
%
% 为什么不用本拍力界：preview 的输出要喂给边界模型（Flo/Fhi 的预测），
% 再把本拍由 preview 生成的 Flo/Fhi 接回 preview 就是代数环。
%
% 口径：
%   mode 1/2：与电流无关，直接用 tau_d_effective 的常数/速度表。
%   mode 3/4：用上一拍四角电流 (Inow4,Inext4) + 本拍实测压缩速度查三维表，
%             再用与 prepare_step 相同的权重 |Bd_i|*|damper_prev_i - Fd_i| 聚合
%             （mode 4 取权重最大的那一角）。权重用本拍实测 Fd 与上一拍下发力，
%             都是已有信号，不引入新环。
%
% 注意：这里的 tau 与 prepare_step 里"本拍口径"的 tau 相差一拍（用上一拍电流），
% 这是为了无环而付的代价；QP 用的是 preview 这套矩阵，所以两边恒等。

V = params.vehicle;
Bd = .5*[-V.ldf; -V.ldr; V.ldf; V.ldr];
% 速度必须【有符号】：tau_d_lookup 的 VGRID 含负速度、区分压缩/复原；
% 只有 mode 2 的速度表才只看幅值。
vSigned = 1000*meas.vd(:);               % [mm/s]，压缩为正、复原为负
vAbs    = abs(vSigned);

tauC = zeros(4,1); wC = zeros(4,1);
for i = 1:4
    tauC(i) = tau_d_lookup(state.Inow4(i), state.Inext4(i), vSigned(i));   % BISECT2
    wC(i)   = abs(Bd(i)) * abs(state.damper_prev(i) - meas.Fd(i));
end
% 端点不可用时的保守分支【只对 mode 3/4】成立：mode 1/2 的 tau 与电流无关，
needEndpoints = (M.tau_d_mode==3 || M.tau_d_mode==4);
if needEndpoints && isfield(state,'endpoint_valid') && ~state.endpoint_valid
    % 端点不可用：与 prepare_step 的保守分支同口径（mode 2 速度表），
    % 否则 preview/QP 用的 tau 会和 c.tau_d_eff 不一致。
    tau_d = tau_d_effective(M, 0.8, 0.8, mean(vAbs), 2);
elseif M.tau_d_mode==4
    [~,k] = max(wC);
    tau_d = tauC(k);
elseif M.tau_d_mode==3
    w = sum(wC);
    if w < 1e-6
        tau_d = mean(tauC);
    else
        tau_d = sum(wC.*tauC)/w;
    end
else
    tau_d = tau_d_effective(M, 0.8, 0.8, mean(vAbs));   % mode 1/2：与电流方向无关，只用幅值
end
tau_d = max(tau_d, 1e-4);
end
