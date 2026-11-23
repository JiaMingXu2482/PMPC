function run_paper_all()
%RUN_PAPER_ALL  Run all 9 locked paper cases (Controllers A / B / C x DLC80 / DLC100 / FH80)
%   into PMPC_Results/EXP_DUALRES_TTI/paper_regression/ for regression verification.
root = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root);
addpath(fullfile(root,'pmpc_core'),'-begin');
outdir = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','paper_regression');
if ~isfolder(outdir), mkdir(outdir); end

cases = {
    'reg_A_dlc80',  'A', 'dlc',  80, 0.40, 170;
    'reg_A_dlc100', 'A', 'dlc', 100, 0.85, 170;
    'reg_A_fh80',   'A', 'fh',   80,  NaN, 170;
    'reg_B_dlc80',  'B', 'dlc',  80, 0.40, 170;
    'reg_B_dlc100', 'B', 'dlc', 100, 0.85, 170;
    'reg_B_fh80',   'B', 'fh',   80,  NaN, 170;
    'reg_C_dlc80',  'C', 'dlc',  80, 0.40, 170;
    'reg_C_dlc100', 'C', 'dlc', 100, 0.85, 170;
    'reg_C_fh80',   'C', 'fh',   80,  NaN, 170;
};

for k = 1:size(cases,1)
    run_paper_case(cases{k,1}, cases{k,2}, cases{k,3}, cases{k,4}, cases{k,5}, cases{k,6}, outdir);
end
fprintf('PAPER_ALL_9_DONE\n');
end
