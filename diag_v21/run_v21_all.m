function run_v21_all()
%RUN_V21_ALL  Single-process entry for Steps 17a-17d.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin');
addpath(fullfile(root,'pmpc_core'),'-begin');
run_v21_unit();
run_v21_rollout();
run_v21_candidates();
run_v21_final();
end
