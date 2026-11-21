cd('D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI'); root=pwd; mdl='pmpc_mil';
addpath(fullfile(root,'pmpc_core'),'-begin'); addpath(fullfile(root,'nlcsnn'),'-begin');
clear functions; clear pmpc_init pmpc_bus pmpc_step pmpc_preview prepare_step build_prediction force_bounds_four force_bounds_impl_10ms inv_current_impl_10ms fwd_mf_impl curr_dyn_impl lon_arbitrate func_ZengRho tti_eval apply_mu_split;
if isfolder('slprj'), rmdir('slprj','s'); end
if isfile('pmpc_mil.slxc'), delete('pmpc_mil.slxc'); end
if bdIsLoaded(mdl), close_system(mdl,0); end
load_system(fullfile(root,[mdl '.slx'])); addpath(fullfile(root,'pmpc_core'),'-begin'); addpath(fullfile(root,'nlcsnn'),'-begin');
set_param([mdl '/CarSim'],'SIMFILE',fullfile(root,'simfile.sim')); set_param(mdl,'StopTime','0.1');
P=pmpc_init(4,1,struct('Ts',0.05,'Np',12,'Nc',6));
P.M.tti_on=true; P.M.tti_static=false; P.M.tti_smooth=1; P.M.tti_tau=0.20; P.M.kappa=1;
P.M.Q_norm=[0;10;40;0;0;0;0]; P.M.R_norm=[0.1;500;50]; P.M.slack_w=[100;100;1e4;1e-3]; P.M.tau_d=1e-4; P.M.preview_L=0; P.M.preview_alpha=0;
assignin('base','params',P); assignin('base','V_target',80);
[~,Rt,~,~]=pmpc_init(4,1,struct('Ts',0.05,'Np',12,'Nc',6)); assignin('base','Reftraj',Rt);
[~,~,s0,m0]=pmpc_init(4,1,struct('Ts',0.05,'Np',12,'Nc',6)); assignin('base','state0',s0); assignin('base','meas0',m0);
[mb,sb,pb]=pmpc_bus(m0,s0); assignin('base','PMPC_MeasBus',mb); assignin('base','PMPC_StateBus',sb); assignin('base','PMPC_PredictionBus',pb);
fprintf('PROBE CTLT %d TTI %d SMOOTH %d TAU %.2f SPLIT_X %g MU_AFTER %.2f\n',P.M.controller,P.M.tti_on,P.M.tti_smooth,P.M.tti_tau,P.M.mu_split_x,P.M.mu_after);
set_param(mdl,'SimulationCommand','update'); fprintf('V30_COMPILE_PROBE_OK\n'); close_system(mdl,0);
