function run_v23_all()
%RUN_V23_ALL  Single-process entry for Steps 19a-19c.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'diag_v23'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
run_v23_unit();
run_v23_scan();
end
