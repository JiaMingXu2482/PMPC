function run_v16_case(prefix, scenario, speed, mu, cargo, mode)
% v16 fair four-way runner. mode='c2' (Zeng), 'c6' (Zhao c6_floor=.1),
% 'base' (controller 1, s1 regression).
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root); addpath(fullfile(root,'pmpc_core'),'-begin');
w=which('pmpc_step'); expect=fullfile(root,'pmpc_core','pmpc_step.m');
assert(strcmpi(w,expect),'PATH_ASSERT_FAIL pmpc_step=%s',w);
outdir=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','v16_fourway');
if ~isfolder(outdir), mkdir(outdir); end
opts=struct('outdir',outdir,'prefix',prefix,'tti_on',false);
switch lower(mode)
    case 'c2'
        ctrl=2; opts.rho_I0=0.7; opts.rho_dI=0.3;
    case 'c6'
        ctrl=4; opts.c6_floor=0.1;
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
            opts.Wb=10;
            opts.tau_d=1e-4;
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
            % run_fishhook has no rho_I0/rho_dI opts; pmpc_init defaults
            % 0.7/0.3 already equal the Zeng mechanism values.
            if isfield(opts,'rho_I0'), opts=rmfield(opts,{'rho_I0','rho_dI'}); end
        otherwise
            error('unknown scenario %s',scenario);
    end
end
fprintf('V16_CASE_START %s scenario=%s speed=%g mu=%g cargo=%g mode=%s ctrl=%d\n', ...
    prefix,scenario,speed,mu,cargo,mode,ctrl);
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
fprintf('V16_CASE_DONE %s\n',prefix);
end
