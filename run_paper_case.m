function run_paper_case(prefix, controller_id, scenario, speed, mu, cargo, outdir)
%RUN_PAPER_CASE  Unified runner for paper Controllers A / B / C across DLC and FishHook.
%   Usage:
%     run_paper_case(prefix, 'A'|'B'|'C', 'dlc'|'fh', speed, mu, cargo, [outdir])
%   Restores the external CarSim Run_all.par from the Step 0 backup before and
%   after each simulation so runs are order-independent and side-effect free.
root = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root);
addpath(fullfile(root,'pmpc_core'),'-begin');
assert(strcmpi(which('pmpc_step'),fullfile(root,'pmpc_core','pmpc_step.m')),'PATH_FAIL');

if nargin < 7 || isempty(outdir)
    outdir = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','paper_regression');
end
if ~isfolder(outdir), mkdir(outdir); end

opts = struct('outdir',outdir,'prefix',prefix);
[ctrl, opts] = paper_controller_cfg(controller_id, opts);
opts = paper_scenario_cfg(scenario, mu, cargo, opts);

back = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','logs','carsim_par_s0_backup','CED_JT');
switch lower(strtrim(char(scenario)))
    case 'dlc'
        par_b = fullfile(back,'Run_4d669775-9558-4a06-a4ef-d6a3994def34','Run_all.par');
        par_t = 'D:/Program Files/CarSim2019.0/CarSim2019.0_Data/Results/Run_4d669775-9558-4a06-a4ef-d6a3994def34/Run_all.par';
    case 'fh'
        par_b = fullfile(back,'Run_81631180-fa65-4272-a318-93dc477b6e33','Run_all.par');
        par_t = 'D:/Program Files/CarSim2019.0/CarSim2019.0_Data/Results/Run_81631180-fa65-4272-a318-93dc477b6e33/Run_all.par';
    otherwise
        error('run_paper_case: unknown scenario ''%s''', char(scenario));
end

copyfile(par_b, par_t, 'f');
cleanupObj = onCleanup(@() copyfile(par_b, par_t, 'f'));

fprintf('PAPER_CASE_START %s ctrl=%s scen=%s speed=%g mu=%g cargo=%g tti=%d static=%d\n', ...
    prefix, char(controller_id), char(scenario), speed, mu, cargo, ...
    opts.tti_on, isfield(opts,'tti_static') && opts.tti_static);

switch lower(strtrim(char(scenario)))
    case 'dlc'
        run_dlc(ctrl, speed, opts);
    case 'fh'
        run_fishhook('nocomp', ctrl, opts);
end
fprintf('PAPER_CASE_DONE %s\n', prefix);
end
