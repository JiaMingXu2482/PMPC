function run_v19_all()
%RUN_V19_ALL  Single-process entry for Steps 15a-15d.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v19'),'-begin');
addpath(fullfile(root,'pmpc_core'),'-begin');
run_v19_setup();
run_v19_grid();
run_v19_candidates();
run_v19_final();
end
