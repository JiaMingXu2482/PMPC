function run_v26_case(prefix,scenario,speed,mu,cargo,mode)
%RUN_V26_CASE  [ARCHIVED] Historical v26 runner for Controller C ('a').
%   For unified paper reproduction of Controllers A / B / C, prefer run_paper_case.m.
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI'; addpath(root); addpath(fullfile(root,'pmpc_core'),'-begin');
assert(strcmpi(which('pmpc_step'),fullfile(root,'pmpc_core','pmpc_step.m')),'PATH_FAIL');
outdir=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','v26_smooth_tti'); if ~isfolder(outdir), mkdir(outdir); end
opts=struct('outdir',outdir,'prefix',prefix,'tti_on',false);
switch lower(mode)
 case 'base', ctrl=1;
 case 'v12', ctrl=1; opts.tti_on=true; opts.tti_smooth=0; opts.tti_tau=.20; opts.tti_static=false; opts.kappa=1;
 case 'a', ctrl=1; opts.tti_on=true; opts.tti_smooth=1; opts.tti_tau=.20; opts.tti_static=false; opts.kappa=1;
 case 'b', ctrl=1; opts.tti_on=true; opts.tti_smooth=2; opts.tti_tau=.20; opts.tti_static=false; opts.kappa=1;
 case 'a15', ctrl=1; opts.tti_on=true; opts.tti_smooth=1; opts.tti_tau=.15; opts.tti_static=false; opts.kappa=1;
 case 'a25', ctrl=1; opts.tti_on=true; opts.tti_smooth=1; opts.tti_tau=.25; opts.tti_static=false; opts.kappa=1;
 case 'b15', ctrl=1; opts.tti_on=true; opts.tti_smooth=2; opts.tti_tau=.15; opts.tti_static=false; opts.kappa=1;
 case 'b25', ctrl=1; opts.tti_on=true; opts.tti_smooth=2; opts.tti_tau=.25; opts.tti_static=false; opts.kappa=1;
 otherwise, error('mode');
end
switch lower(scenario)
 case 'dlc'
  opts.Q_norm=[0;0;10;0;50;20;0]; opts.R_norm=[100;200;0.1]; opts.slack_w=2000*ones(4,1); opts.Wb=10; opts.tau_d=1e-4; if isfinite(mu),opts.mu=mu;end
 case 'fh'
  opts.Q_norm=[0;10;40;0;0;0;0]; opts.R_norm=[0.1;500;50]; opts.slack_w=[100;100;1e4;1e-3]; opts.tau_d=1e-4; opts.preview_L=0; opts.preview_alpha=0; opts.afs_on=false;
end
fprintf('V26_CASE_START %s %s %g mu=%g cargo=%g mode=%s smooth=%g tau=%g\n',prefix,scenario,speed,mu,cargo,mode,getfield_def(opts,'tti_smooth',0),getfield_def(opts,'tti_tau',0));
switch lower(scenario)
 case 'dlc', run_dlc(ctrl,speed,opts);
 case 'fh', opts.cargo=cargo; run_fishhook('nocomp',ctrl,opts);
end
fprintf('V26_CASE_DONE %s\n',prefix);
end
function v=getfield_def(s,f,d), if isfield(s,f), v=s.(f); else, v=d; end, end
