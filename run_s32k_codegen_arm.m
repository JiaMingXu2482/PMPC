function run_s32k_codegen_arm()
root = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root);
addpath(fullfile(root,'pmpc_core'),'-begin');
addpath(fullfile(root,'nlcsnn'),'-begin');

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

[SW,Fdes,Tb,Icmd,Fd_act,I_act,~] = pmpc_s32k_step(meas_s,state_s,delta_d,t,Temp_C,cmpD,cmpRD,I_hist);
fprintf('UNIT_OK SW=%.3f Fd_act=[%.1f %.1f %.1f %.1f] Icmd=[%.2f %.2f %.2f %.2f]\n', ...
    SW, Fd_act(1),Fd_act(2),Fd_act(3),Fd_act(4), Icmd(1),Icmd(2),Icmd(3),Icmd(4));

cgdir = fullfile(root,'slprj','s32k_codegen_arm');
if isfolder(cgdir), rmdir(cgdir,'s'); end

cfg = coder.config('lib');
cfg.TargetLang = 'C';
cfg.GenerateReport = false;
cfg.EnableDynamicMemoryAllocation = false;
cfg.GenCodeOnly = true;
cfg.SupportNonFinite = false;
cfg.InstructionSetExtensions = 'None';
cfg.HardwareImplementation.ProdHWDeviceType = 'ARM Compatible->ARM Cortex';

ARGS = {meas_s,state_s,delta_d,t,Temp_C,cmpD,cmpRD,I_hist};
try
    codegen('-config',cfg,'-c','-d',cgdir,'pmpc_s32k_step','-args',ARGS);
catch ME
    fprintf('CG_NOTE: %s\n', ME.message);
end
assert(isfile(fullfile(cgdir,'pmpc_s32k_step.c')), 'CODEGEN_C_MISSING');
fprintf('CODEGEN_ARM_OK dir=%s\n', cgdir);
end
