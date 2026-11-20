% v17 compile-only probe: FH native grid with the new 4-state coupled TTI.
cd('D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI');
root=pwd; mdl='pmpc_mil';
addpath(fullfile(root,'pmpc_core'),'-begin');
addpath(fullfile(root,'nlcsnn'),'-begin');
clear functions;
clear pmpc_init pmpc_bus pmpc_step pmpc_preview prepare_step build_prediction ...
      force_bounds_four force_bounds_impl_10ms inv_current_impl_10ms ...
      fwd_mf_impl curr_dyn_impl lon_arbitrate func_ZengRho tti_eval;
if bdIsLoaded(mdl), close_system(mdl,0); end
load_system(fullfile(root,[mdl '.slx']));
addpath(fullfile(root,'pmpc_core'),'-begin');
addpath(fullfile(root,'nlcsnn'),'-begin');
fprintf('PATH_TOP_STEP %s\n',which('pmpc_step'));
set_param([mdl '/CarSim'],'SIMFILE',fullfile(root,'simfile.sim'));
allb=find_system(mdl,'FindAll','on','Type','Block');
for k=1:numel(allb)
    try
        if strcmp(get_param(allb(k),'BlockType'),'Constant') && contains(get_param(allb(k),'Name'),'v_target')
            set_param(allb(k),'Value','80');
        end
    catch
    end
end
set_param(mdl,'StopTime','0.02');
P=pmpc_init(4,1,struct('Ts',0.05,'Np',12,'Nc',6));
P.M.tti_on=true; P.M.kappa=1; P.M.R_Mz0=P.M.R_norm(2);
P.M.Q_norm=[0;10;40;0;0;0;0]; P.M.R_norm=[0.1;500;50];
P.M.slack_w=[100;100;1e4;1e-3]; P.M.tau_d=1e-4;
P.M.preview_L=0; P.M.preview_alpha=0;
R0=P.M.R_norm;
assignin('base','params',P);
Reftraj=pmpc_init(4,1,struct('Ts',0.05,'Np',12,'Nc',6));
[~,Rt,~,~]=pmpc_init(4,1,struct('Ts',0.05,'Np',12,'Nc',6));
assignin('base','Reftraj',Rt);
[~,~,s0,m0]=pmpc_init(4,1,struct('Ts',0.05,'Np',12,'Nc',6));
assignin('base','state0',s0); assignin('base','meas0',m0);
[mb,sb,pb]=pmpc_bus(m0,s0);
assignin('base','PMPC_MeasBus',mb); assignin('base','PMPC_StateBus',sb);
assignin('base','PMPC_PredictionBus',pb);
fprintf('PROBE_CTRL %d TTI %d NP %d NC %d R_Mz0 %.1f\n',P.M.controller,P.M.tti_on,P.M.Np,P.M.Nc,P.M.R_Mz0);
set_param(mdl,'SimulationCommand','update');
fprintf('V17_COMPILE_PROBE_OK\n');
close_system(mdl,0);
