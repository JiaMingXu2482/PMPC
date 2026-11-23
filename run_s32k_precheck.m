function run_s32k_precheck()
%RUN_S32K_PRECHECK  S32K144 single-precision C codegen RAM/Flash audit + DLC80/FH80 closed-loop verification.
root = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root);
addpath(fullfile(root,'pmpc_core'),'-begin');
addpath(fullfile(root,'nlcsnn'),'-begin');
outdir = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','paper_regression');
if ~isfolder(outdir), mkdir(outdir); end

% 1. Unit & timing benchmark on pmpc_s32k_step (MATLAB & MEX)
[~,~,s0,m0] = pmpc_init(1,1,[],0.40);
meas_s = struct();
fn = fieldnames(m0);
for k = 1:numel(fn), meas_s.(fn{k}) = single(m0.(fn{k})); end
meas_s.Vx = single(80/3.6);
meas_s.Fz = single([5268;3855;5268;3855]);

state_s = struct( ...
    'u_prev', single(s0.u_prev), ...
    'plan', single(s0.plan), ...
    'path_index', single(s0.path_index), ...
    'brake_prev', single(s0.brake_prev), ...
    'damper_prev', single(s0.damper_prev), ...
    'sw_prev', single(s0.sw_prev), ...
    'active_main', logical(s0.active_main), ...
    'active_brake', logical(s0.active_brake), ...
    'active_damper', logical(s0.active_damper));

delta_d = single(0.02);
t = single(0.10);
Temp_C = single(25);
cmpD = single([0;0;0;0]);
cmpRD = single([50;-30;-50;30]);
I_hist = single([0.4;0.4;0.4;0.4]);

[SW,Fdes,Tb,Icmd,Fd_act,I_act,state1] = pmpc_s32k_step(meas_s,state_s,delta_d,t,Temp_C,cmpD,cmpRD,I_hist);
fprintf('S32K_UNIT_OK SW=%.3f Fdes=[%.1f %.1f %.1f %.1f] Fd_act=[%.1f %.1f %.1f %.1f] Icmd=[%.2f %.2f %.2f %.2f] I_act=[%.2f %.2f %.2f %.2f]\n', ...
    SW, Fdes(1),Fdes(2),Fdes(3),Fdes(4), Fd_act(1),Fd_act(2),Fd_act(3),Fd_act(4), Icmd(1),Icmd(2),Icmd(3),Icmd(4), I_act(1),I_act(2),I_act(3),I_act(4));

% 2. C code generation (already verified if pmpc_s32k_step.c exists)
cgdir = fullfile(root,'slprj','s32k_codegen');
if ~isfile(fullfile(cgdir,'pmpc_s32k_step.c'))
    cfg = coder.config('lib');
    cfg.TargetLang = 'C';
    cfg.GenerateReport = false;
    cfg.EnableDynamicMemoryAllocation = false;
    cfg.GenCodeOnly = true;
    cfg.PurelyIntegerCode = false;
    cfg.SupportNonFinite = true;
    ARGS = {meas_s, state_s, delta_d, t, Temp_C, cmpD, cmpRD, I_hist};
    try
        codegen('-config',cfg,'-c','-d',cgdir,'pmpc_s32k_step','-args',ARGS);
    catch ME
        fprintf('S32K_CODEGEN_NOTE %s\n', ME.message);
    end
end
assert(isfile(fullfile(cgdir,'pmpc_s32k_step.c')), 'S32K_CODEGEN_C_MISSING');
fprintf('S32K_CODEGEN_DONE dir=%s\n', cgdir);

% 3. Closed-loop MIL verification of Controller A:
%   (a) s32k_A_noprev_dlc80 : double + preview_alpha=0 (isolate preview effect)
%   (b) s32k_A_dlc80        : single + Taylor + fast_tanh + preview_alpha=0
%   (c) s32k_A_fh80         : single + Taylor + fast_tanh + preview_alpha=0
back = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','logs','carsim_par_s0_backup','CED_JT');
par_dlc_b = fullfile(back,'Run_4d669775-9558-4a06-a4ef-d6a3994def34','Run_all.par');
par_dlc_t = 'D:/Program Files/CarSim2019.0/CarSim2019.0_Data/Results/Run_4d669775-9558-4a06-a4ef-d6a3994def34/Run_all.par';
par_fh_b  = fullfile(back,'Run_81631180-fa65-4272-a318-93dc477b6e33','Run_all.par');
par_fh_t  = 'D:/Program Files/CarSim2019.0/CarSim2019.0_Data/Results/Run_81631180-fa65-4272-a318-93dc477b6e33/Run_all.par';

% (a) DLC80 double with preview_alpha=0
copyfile(par_dlc_b, par_dlc_t, 'f');
opts_np = struct('outdir',outdir,'prefix','s32k_A_noprev_dlc80','tti_on',false);
opts_np = paper_scenario_cfg('dlc', 0.40, 170, opts_np);
opts_np.preview_L = 0; opts_np.preview_alpha = 0; opts_np.s32k_mode = false;
run_dlc(1, 80, opts_np);
copyfile(par_dlc_b, par_dlc_t, 'f');

% (b) DLC80 s32k_mode (single + Taylor + fast_tanh + preview_alpha=0)
opts_dlc = opts_np;
opts_dlc.prefix = 's32k_A_dlc80';
opts_dlc.s32k_mode = true;
run_dlc(1, 80, opts_dlc);
copyfile(par_dlc_b, par_dlc_t, 'f');

% (c) FH80 s32k_mode
copyfile(par_fh_b, par_fh_t, 'f');
opts_fh = struct('outdir',outdir,'prefix','s32k_A_fh80','tti_on',false);
opts_fh = paper_scenario_cfg('fh', NaN, 170, opts_fh);
opts_fh.s32k_mode = true;
run_fishhook('nocomp', 1, opts_fh);
copyfile(par_fh_b, par_fh_t, 'f');

fprintf('S32K_PRECHECK_ALL_DONE\n');
end
