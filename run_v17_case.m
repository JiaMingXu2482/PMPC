function run_v17_case(prefix,scenario,speed,mu,cargo,mode)
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root); addpath(fullfile(root,'pmpc_core'),'-begin');
w=which('pmpc_step'); expect=fullfile(root,'pmpc_core','pmpc_step.m');
assert(strcmpi(w,expect),'PATH_ASSERT_FAIL pmpc_step=%s',w);
outdir=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','v17_coupled');
if ~isfolder(outdir), mkdir(outdir); end
opts=struct('outdir',outdir,'prefix',prefix,'tti_on',false);
switch lower(mode)
    case 'tti'
        ctrl=1; opts.tti_on=true; opts.kappa=1;
    case 'c6fix'
        ctrl=4; opts.c6_floor=0.1;
    case 'c1'
        ctrl=1;
    case 'base'
        ctrl=1;
    otherwise
        error('unknown mode %s',mode);
end
if ~strcmpi(mode,'base')
    switch lower(scenario)
        case 'dlc'
            opts.Q_norm=[0;0;10;0;50;20;0];
            opts.R_norm=[100;200;0.1];
            opts.slack_w=2000*ones(4,1);
            opts.Wb=10; opts.tau_d=1e-4;
            if isfinite(mu), opts.mu=mu; end
        case 'sla'
            opts.Q_norm=[0;0;5;0;50;5;0];
            opts.R_norm=[0.1;500;0.1];
            opts.slack_w=5*ones(4,1);
            opts.tau_d=1e-4;
            opts.preview_L=0; opts.preview_alpha=0;
            if isfinite(mu), opts.mu=mu; end
        case 'fh'
            opts.Q_norm=[0;10;40;0;0;0;0];
            opts.R_norm=[0.1;500;50];
            opts.slack_w=[100;100;1e4;1e-3];
            opts.tau_d=1e-4;
            opts.preview_L=0; opts.preview_alpha=0;
            opts.afs_on=false;
        otherwise
            error('unknown scenario %s',scenario);
    end
end
fprintf('V17_CASE_START %s scenario=%s speed=%g mu=%g cargo=%g mode=%s ctrl=%d tti=%d\n', ...
    prefix,scenario,speed,mu,cargo,mode,ctrl,opts.tti_on);
switch lower(scenario)
    case 'dlc'
        run_dlc(ctrl,speed,opts);
    case 'sla'
        run_slalom(ctrl,speed,opts);
    case 'fh'
        opts.cargo=cargo;
        run_fishhook('nocomp',ctrl,opts);
    otherwise
        error('unknown scenario %s',scenario);
end
fprintf('V17_CASE_DONE %s\n',prefix);
end
