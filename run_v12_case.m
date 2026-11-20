function run_v12_case(prefix, scenario, speed, mu, cargo, tti_on)
root = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root);
outdir = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','v12_matrix');
if ~isfolder(outdir), mkdir(outdir); end
opts = struct('outdir',outdir,'prefix',prefix,'mu',mu, ...
    'tti_on',logical(tti_on),'dualres',false,'lag_only',false,'kappa',1);
fprintf('V12_CASE_START %s scenario=%s speed=%g mu=%g cargo=%g tti=%d\n', ...
    prefix,scenario,speed,mu,cargo,tti_on);
switch lower(scenario)
    case 'dlc'
        run_dlc(1,speed,opts);
    case 'sla'
        run_slalom(1,speed,opts);
    case 'fh'
        opts.cargo = cargo;
        run_fishhook('nocomp',1,opts);
    otherwise
        error('unknown scenario %s',scenario);
end
fprintf('V12_CASE_DONE %s\n',prefix);
end
