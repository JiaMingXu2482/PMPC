function out = run_dlc(ctrl, speed, opts)
%RUN_DLC  DLC 工况统一运行脚本（CarSim 路面 mu=0.4，力界插值逆模型）。
%
%   run_dlc(1, 70)   % MPC，70 km/h
%   run_dlc(2, 70)   % ZENG
%   run_dlc(3, 70)   % Proposed
%
% opts（可选 struct）：
%   .stopTime  仿真时长 [s]，默认 10
%   .outdir    结果目录，默认 PMPC_Results/DLC_mu0.4_interp
%   .prefix    结果文件名前缀，默认 sprintf('dlc_c%d_%g',ctrl,speed)
%   .Q_norm / .R_norm / .slack_w / .rho_I0 / .rho_dI / .Wb /
%   .w1_max / .w2_max   覆盖 pmpc_init 默认值（增益 g 固定为 1）
%
% 依赖：pmpc_mil.slx、simfile_dlc.sim（指向 Run_4d669775-...）、
%       CarSim 2019 GUI/license 已启动。

mdl = 'pmpc_mil';
root = fileparts(mfilename('fullpath'));
if isempty(root), root = pwd; end

if nargin < 3 || isempty(opts), opts = struct(); end
if ~isfield(opts,'stopTime'), opts.stopTime = 15; end
if ~isfield(opts,'outdir')
    opts.outdir = fullfile(root,'PMPC_Results','DLC_mu0.4_interp');
end
if ~isfield(opts,'prefix')
    opts.prefix = sprintf('dlc_c%d_%g', ctrl, speed);
end
allowed = {'outdir','prefix','stopTime','tstop','sstop','horizon', ...
    'Q_norm','R_norm','slack_w','rho_I0','rho_dI','Wb','w1_max','w2_max', ...
    'margin_mode','tau_d_mode','tau_lead_eff','w_fixed','tau_d','tau_lead', ...
    'gamma_on','cdc_mode','dualres','tti_on','lag_only','kappa','mu','c6_floor', ...
    'tti_static','tti_smooth','tti_lpf_tau','tti_md_mode','tti_tau','mu_split_x','mu_after', ...
    'preview_L','preview_alpha','s32k_mode'};
fn = fieldnames(opts);
for k = 1:numel(fn)
    if ~ismember(fn{k}, allowed)
        error('run_dlc: 未知 opts 字段 ''%s''', fn{k});
    end
end
if isfield(opts,'dualres') && logical(opts.dualres)
    error('run_dlc: Step 4 已归档，本轮 1x2 仅支持 dualres=false');
end
if isfield(opts,'lag_only') && logical(opts.lag_only)
    error('run_dlc: Step 4 已归档，本轮 1x2 仅支持 lag_only=false');
end
tti_on = isfield(opts,'tti_on') && logical(opts.tti_on);
kappa = 1; if isfield(opts,'kappa') && isfinite(opts.kappa), kappa = opts.kappa; end
mu_opt = []; if isfield(opts,'mu') && isfinite(opts.mu), mu_opt = opts.mu; end
mu_split_x = Inf; if isfield(opts,'mu_split_x') && isfinite(opts.mu_split_x), mu_split_x = opts.mu_split_x; end
mu_after = NaN; if isfield(opts,'mu_after') && isfinite(opts.mu_after), mu_after = opts.mu_after; end
if isfinite(mu_split_x)
    assert(~isempty(mu_opt), 'run_dlc: mu_split_x 需要 opts.mu 作为 mu1');
    assert(isfinite(mu_after), 'run_dlc: mu_split_x 需要有限 opts.mu_after');
    assert(mu_after>0 && mu_split_x>-200 && mu_split_x<400, 'run_dlc: mu split 参数越界');
end
xsplit_cs = mu_split_x;
if isfinite(mu_split_x)
    addpath(fullfile(root,'pmpc_core'),'-begin');
    Pgeo = pmpc_init(1,1,[],mu_opt);
    xsplit_cs = mu_split_x + Pgeo.vehicle.lf;   % CarSim station uses front-axle origin
end

simfile = fullfile(root,'simfile_dlc.sim');
assert(isfile(simfile), '缺少 simfile_dlc.sim：%s', simfile);
assert(~isempty(cs_dataset_name(simfile)), ...
    'simfile_dlc.sim 里找不到 Run_<dataset> 名，请检查 simfile。');

% 改 CarSim 展开 par 的初始车速 SV_VXS。
% dataset 目录从 simfile 里推导（每个 worktree 指向自己的副本，
% 避免并发时互相改写 Run_all.par 的 SV_VXS/TSTOP/SSTOP）。
resdir = fullfile('D:\Program Files\CarSim2019.0\CarSim2019.0_Data\Results', cs_dataset_name(simfile));
parfile = fullfile(resdir,'Run_all.par');
assert(isfile(parfile), '缺少 Run_all.par：%s', parfile);
lines = regexp(fileread(parfile),'\r?\n','split');
n = 0;
for k = 1:numel(lines)
    if strncmp(strtrim(lines{k}),'SV_VXS ',7)
        lines{k} = sprintf('SV_VXS %g',speed); n = n + 1;
    end
end
assert(n > 0, 'Run_all.par 中找不到 SV_VXS');
% 初始位置：CarSim 默认 SV_XO=30（车从 X=30 m 起步），改成 0 让 Xo 从原点起步，
% 便于和解析参考路径（X 从 0 开始）直接对齐画图。SV_YO/SV_YAW 保持 0 不变。
for k = 1:numel(lines)
    if startsWith(strtrim(lines{k}),'SV_XO ')
        lines{k} = sprintf('SV_XO 0');
    end
end

% 仿真终止：CarSim 的 TSTOP/SSTOP 决定物理终止，Simulink 的 StopTime 只是上限。
% 为了让三个速度都跑满 200 m（画图对齐），把 TSTOP 放宽、SSTOP 设成目标里程，
% Simulink StopTime 给足（CarSim 到里程会自己停）。
tstop = 20; sstop = 200;
if isfield(opts,'tstop') && isfinite(opts.tstop), tstop = opts.tstop; end
if isfield(opts,'sstop') && isfinite(opts.sstop), sstop = opts.sstop; end
for k = 1:numel(lines)
    if startsWith(strtrim(lines{k}),'TSTOP ')
        lines{k} = sprintf('TSTOP %g', tstop);
    elseif startsWith(strtrim(lines{k}),'SSTOP ')
        lines{k} = sprintf('SSTOP %g', sstop);
    end
end

if ~isempty(mu_opt)
    if isfinite(mu_split_x)
        [lines,nmu] = rewrite_dlc_mu_split(lines,mu_opt,mu_after,xsplit_cs);
        assert(nmu>=2, 'DLC Run_all.par 中未命中 MU_ROAD_CARPET 分段改写');
        fprintf('DLC mu split %.3f -> %.3f at Xcg=%.1f m (station %.3f, lf %.3f; %d rows)\n',mu_opt,mu_after,mu_split_x,xsplit_cs,Pgeo.vehicle.lf,nmu);
    else
        % Uniform call: clear any previous split rows and set every cell to mu.
        [lines,nmu] = rewrite_dlc_mu(lines,mu_opt);
        assert(nmu>0, 'DLC Run_all.par 中未命中 MU_ROAD_CARPET 测试区行，opts.mu 未生效');
        fprintf('DLC uniform mu %.3f applied to %d friction-map row(s)\n',mu_opt,nmu);
    end
end
fid = fopen(parfile,'w'); fprintf(fid,'%s\n',lines{:}); fclose(fid);

addpath(fullfile(root,'pmpc_core'),'-begin');
addpath(fullfile(root,'nlcsnn'),'-begin');

clear functions;
clear pmpc_init pmpc_bus pmpc_step pmpc_preview prepare_step ...
      build_prediction force_bounds_four force_bounds_impl_10ms ...
      inv_current_impl_10ms fwd_mf_impl curr_dyn_impl lon_arbitrate ...
      tti_eval rho0_static schedule_weights;

if isfield(opts,'s32k_mode') && opts.s32k_mode
    slxc = fullfile(root,[mdl '.slxc']);
    if isfile(slxc), delete(slxc); end
    slprj_sim = fullfile(root,'slprj','_sfprj');
    if isfolder(slprj_sim), rmdir(slprj_sim,'s'); end
end
if bdIsLoaded(mdl), close_system(mdl,0); end
load_system(fullfile(root,[mdl '.slx']));
addpath(fullfile(root,'pmpc_core'),'-begin');
addpath(fullfile(root,'nlcsnn'),'-begin');
assert(strcmpi(which('pmpc_init'),fullfile(root,'pmpc_core','pmpc_init.m')), ...
    'pmpc_init 未解析到当前 worktree：%s', which('pmpc_init'));
assert(strcmpi(which('pmpc_step'),fullfile(root,'pmpc_core','pmpc_step.m')), ...
    'pmpc_step 未解析到当前 worktree：%s', which('pmpc_step'));

set_param([mdl '/CarSim'],'SIMFILE',simfile);
allb = find_system(mdl,'FindAll','on','Type','block');
for k = 1:numel(allb)
    try
        if strcmp(get_param(allb(k),'BlockType'),'Constant') && ...
                contains(get_param(allb(k),'Name'),'v_target')
            set_param(allb(k),'Value',sprintf('%g',speed));
        end
    catch
    end
end
set_param(mdl,'StopTime',sprintf('%g',opts.stopTime));

hz = [];
if isfield(opts,'horizon') && ~isempty(opts.horizon), hz = opts.horizon; end
if isempty(mu_opt)
    [P,R,s0,m0] = pmpc_init(1,ctrl,hz);
else
    [P,R,s0,m0] = pmpc_init(1,ctrl,hz,mu_opt);
end
for f = {'Q_norm','R_norm','slack_w','rho_I0','rho_dI','Wb', ...
         'w1_max','w2_max','margin_mode','tau_d_mode','tau_lead_eff','w_fixed','tau_d','tau_lead', ...
         'gamma_on','cdc_mode','c6_floor','tti_static','tti_smooth','tti_lpf_tau','tti_md_mode','tti_tau','mu_split_x','mu_after', ...
         'preview_L','preview_alpha','s32k_mode'}
    if isfield(opts,f{1}), P.M.(f{1}) = opts.(f{1}); end
end
P.M.tti_on = tti_on;
P.M.kappa = kappa;
P.M.mu_split_x = mu_split_x;
if isfinite(mu_after), P.M.mu_after = mu_after; end

assignin('base','params',P);
assignin('base','Reftraj',R);
assignin('base','state0',s0);
assignin('base','meas0',m0);
[mb,sb,pb] = pmpc_bus(m0,s0);
assignin('base','PMPC_MeasBus',mb);
assignin('base','PMPC_StateBus',sb);
assignin('base','PMPC_PredictionBus',pb);

fprintf('\n===== %s | ctrl=%d | DLC %g km/h | mu=%.2f | stop=%.1f s =====\n', ...
    opts.prefix, ctrl, speed, P.road.mu, opts.stopTime);
fprintf('Q=%s R=%s slack=%s\n', mat2str(P.M.Q_norm'), mat2str(P.M.R_norm'), ...
    mat2str(P.M.slack_w'));

out = sim(mdl,'ReturnWorkspaceOutputs','on');

if ~isfolder(opts.outdir), mkdir(opts.outdir); end
for ext = {'.vs','.vsb'}
    src = fullfile(resdir,['LastRun' ext{1}]);
    if isfile(src)
        copyfile(src, fullfile(opts.outdir,[opts.prefix ext{1}]));
    end
end
L = out.pmpc_log; D = squeeze(L.Data);
if size(D,1) ~= 27, D = D.'; end
t = L.Time;
save(fullfile(opts.outdir,[opts.prefix '.mat']),'D','t');
try
    Icmd = out.pmpc_Icmd;
    save(fullfile(opts.outdir,[opts.prefix '.mat']),'Icmd','-append');
catch
end

ey = D(1,:); epsi = D(2,:); ltr = D(5,:); mdc = D(7,:);
mz = D(18,:); sw = D(19,:); vx = D(20,:); rr = D(21,:);
[~,k] = max(abs(ey));
fprintf(['t_end %.2f | Vx %.1f..%.1f | ey %.3f/%.3f fin %.3f @%.2fs | ' ...
         'epsi %.2f deg | SW %.1f | Mz %.0f/%.0f | Md %.0f/%.0f | ' ...
         'yaw %.1f | LTR %.2f | QP %.1f%%\n'], ...
    t(end), min(vx)*3.6, max(vx)*3.6, max(abs(ey)), sqrt(mean(ey.^2)), ey(end), t(k), ...
    max(abs(rad2deg(epsi))), max(abs(sw)), mean(abs(mz)), max(abs(mz)), ...
    mean(abs(mdc)), max(abs(mdc)), max(abs(rad2deg(rr))), max(abs(ltr)), ...
    100*mean(D(24,:)>0.5));
end

function [lines,nmu]=rewrite_dlc_mu(lines,mu)
% Set every cell of the DLC inline MU_ROAD_CARPET table to mu.  This also
% clears any rows left by a previous split rewrite.
% Equivalence note (M4 audit, 2026-11-23): the original table had the test
% pad on S in [-100, 400] m, L in [-9, 9] m.  All 6 locked paper DLC cases
% (v25_c1/v25_c2/v26_a at 80 and 100 km/h) stay within Xo in [0, 200] m and
% max|Yo| <= 3.87 m < 9 m, so overwriting all cells is bit-equivalent to
% overwriting only the (-100, col 3) test-pad cell on the locked trajectories.
nmu=0; inTbl=false; headerSeen=false;
for k=1:numel(lines)
    s=strtrim(lines{k});
    if strcmpi(s,'MU_ROAD_CARPET 2D_STEP')
        inTbl=true; headerSeen=false; continue;
    end
    if inTbl && strcmpi(s,'ENDTABLE'), inTbl=false; continue; end
    if inTbl
        if ~headerSeen, headerSeen=true; continue; end
        parts=strsplit(s,',');
        if numel(parts)>=2
            for j=2:numel(parts)
                parts{j}=sprintf('%g',mu);
            end
            lines{k}=strjoin(parts,', ');
            nmu=nmu+1;
        end
    end
end
end

function [lines,nrows]=rewrite_dlc_mu_split(lines,mu1,mu2,xsplit)
% Rebuild the DLC table as mu1 until xsplit and mu2 from xsplit onward.
% MU_ROAD_CARPET 2D_STEP is zero-order-hold in station S, referenced to the
% CarSim front-axle origin; the caller passes xsplit_cs = Xcg + vehicle.lf.
nrows=0; inTbl=false; headerSeen=false; iHdr=0; iEnd=0;
for k=1:numel(lines)
    s=strtrim(lines{k});
    if strcmpi(s,'MU_ROAD_CARPET 2D_STEP')
        inTbl=true; headerSeen=false; continue;
    end
    if inTbl
        if strcmpi(s,'ENDTABLE'), iEnd=k; inTbl=false; continue; end
        if ~headerSeen, headerSeen=true; iHdr=k; end
    end
end
assert(iHdr>0 && iEnd>iHdr, 'DLC Run_all.par 摩擦表结构异常');
header=lines{iHdr};
ncol=numel(strsplit(header,','));
vals=repmat({sprintf('%g',mu2)},1,ncol-1);
rows={ ['-200, ' strjoin(repmat({sprintf('%g',mu1)},1,ncol-1),', ')], ...
       [sprintf('%g, ',xsplit) strjoin(vals,', ')], ...
       ['400, ' strjoin(vals,', ')] };
lines=[lines(1:iHdr), rows, lines(iEnd:end)];
nrows=numel(rows);
end
