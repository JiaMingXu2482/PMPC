function run_v30_case(prefix,scenario,speed,mu,cargo,mode,mu2,xsplit)
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root); addpath(fullfile(root,'pmpc_core'),'-begin');
assert(strcmpi(which('pmpc_step'),fullfile(root,'pmpc_core','pmpc_step.m')),'PATH_FAIL');
outdir=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','v30_docking_road');
if ~isfolder(outdir), mkdir(outdir); end
opts=struct('outdir',outdir,'prefix',prefix,'tti_on',false,'stopTime',15);
switch lower(mode)
 case 'base', ctrl=1;
 case 'c1',   ctrl=1;
 case 'c2s',  ctrl=1; opts.tti_on=true;  opts.tti_static=true;  opts.kappa=1;
 case 'prop', ctrl=1; opts.tti_on=true;  opts.tti_static=false; opts.kappa=1;
       opts.tti_smooth=1; opts.tti_tau=.20;
 otherwise, error('mode');
end
switch lower(scenario)
 case 'dock'
  opts.stopTime=10;
  opts.Q_norm=[0;0;10;0;50;20;0]; opts.R_norm=[100;200;0.1];
  opts.slack_w=2000*ones(4,1); opts.Wb=10; opts.tau_d=1e-4;
  opts.mu=mu; opts.mu_split_x=xsplit; opts.mu_after=mu2;
 case 'dlcbase'
  opts.Q_norm=[0;0;10;0;50;20;0]; opts.R_norm=[100;200;0.1];
  opts.slack_w=2000*ones(4,1); opts.Wb=10; opts.tau_d=1e-4;
  if isfinite(mu), opts.mu=mu; end
 case 'fh'
  opts.Q_norm=[0;10;40;0;0;0;0]; opts.R_norm=[0.1;500;50];
  opts.slack_w=[100;100;1e4;1e-3]; opts.tau_d=1e-4;
  opts.preview_L=0; opts.preview_alpha=0; opts.afs_on=false;
  opts.cargo=cargo;
 otherwise, error('scenario');
end
fprintf('V30_CASE_START %s %s %g mu=%g split=%g/%g mode=%s smooth=%g tau=%g\n', ...
    prefix,scenario,speed,mu,xsplit,mu2,mode,getfield_def(opts,'tti_smooth',0), ...
    getfield_def(opts,'tti_tau',0));
switch lower(scenario)
 case {'dock','dlcbase'}, run_dlc(ctrl,speed,opts);
 case 'fh', run_fishhook('nocomp',ctrl,opts);
end
fprintf('V30_CASE_DONE %s\n',prefix);
end
function v=getfield_def(s,f,d), if isfield(s,f), v=s.(f); else, v=d; end, end
