function run_v25_case(prefix,scenario,speed,mu,cargo,mode)
%RUN_V25_CASE  [ARCHIVED] Historical v25 runner for Controller A ('c1') and Controller B ('c2s').
%   For unified paper reproduction of Controllers A / B / C, prefer run_paper_case.m.
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI'; addpath(root); addpath(fullfile(root,'pmpc_core'),'-begin');
assert(strcmpi(which('pmpc_step'),fullfile(root,'pmpc_core','pmpc_step.m')),'PATH_FAIL');
outdir=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','v25_secant_vs_static'); if ~isfolder(outdir), mkdir(outdir); end
opts=struct('outdir',outdir,'prefix',prefix,'tti_on',false);
switch lower(mode)
 case 'c1', ctrl=1;
 case 'c2s', ctrl=1; opts.tti_on=true; opts.tti_static=true; opts.kappa=1;
 case 'prop', ctrl=1; opts.tti_on=true; opts.tti_static=false; opts.kappa=1;
 otherwise, error('mode');
end
switch lower(scenario)
 case 'dlc'
  opts.Q_norm=[0;0;10;0;50;20;0]; opts.R_norm=[100;200;0.1]; opts.slack_w=2000*ones(4,1); opts.Wb=10; opts.tau_d=1e-4; if isfinite(mu), opts.mu=mu; end
 case 'fh'
  opts.Q_norm=[0;10;40;0;0;0;0]; opts.R_norm=[0.1;500;50]; opts.slack_w=[100;100;1e4;1e-3]; opts.tau_d=1e-4; opts.preview_L=0; opts.preview_alpha=0; opts.afs_on=false;
end
fprintf('V25_CASE_START %s %s %g mu=%g cargo=%g mode=%s tti=%d static=%d\n',prefix,scenario,speed,mu,cargo,mode,opts.tti_on,isfield(opts,'tti_static')&&opts.tti_static);
switch lower(scenario)
 case 'dlc', run_dlc(ctrl,speed,opts);
 case 'fh', opts.cargo=cargo; run_fishhook('nocomp',ctrl,opts);
end
fprintf('V25_CASE_DONE %s\n',prefix);
end
