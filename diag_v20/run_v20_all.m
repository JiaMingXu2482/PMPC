function run_v20_all()
%RUN_V20_ALL  Single-process entry for Steps 16a-16d.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v20'),'-begin');
addpath(fullfile(root,'pmpc_core'),'-begin');
run_v20_unit();
run_v20_rollout();
run_v20_candidates();
run_v20_final();
end
