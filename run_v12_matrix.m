function run_v12_matrix(caseName)
% Reproducibility entry for the v12 14-case TTI matrix.
% The serial process-level driver (one MATLAB process per case, par restore
% after each run) is run_v12_matrix.ps1; this function documents the matrix
% and can dispatch one case by name.
root = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root);
cases = {
 'v12_dlc60_mu04_base','dlc',60,0.40,170,false
 'v12_dlc60_mu04_tti', 'dlc',60,0.40,170,true
 'v12_dlc70_mu04_base','dlc',70,0.40,170,false
 'v12_dlc70_mu04_tti', 'dlc',70,0.40,170,true
 'v12_dlc80_mu06_base','dlc',80,0.60,170,false
 'v12_dlc80_mu06_tti', 'dlc',80,0.60,170,true
 'v12_dlc100_mu085_base','dlc',100,0.85,170,false
 'v12_dlc100_mu085_tti', 'dlc',100,0.85,170,true
 'v12_sla65_mu085_base','sla',65,0.85,170,false
 'v12_sla65_mu085_tti', 'sla',65,0.85,170,true
 'v12_sla80_mu085_base','sla',80,0.85,170,false
 'v12_sla80_mu085_tti', 'sla',80,0.85,170,true
 'v12_fh80_c190_base','fh',80,0.90,190,false
 'v12_fh80_c190_tti', 'fh',80,0.90,190,true
};
if nargin < 1
    for k=1:size(cases,1)
        fprintf('%s | %s | %g km/h | mu=%g | cargo=%g | tti=%d\n', ...
            cases{k,1},cases{k,2},cases{k,3},cases{k,4},cases{k,5},cases{k,6});
    end
    return;
end
k = find(strcmp(cases(:,1),caseName),1);
assert(~isempty(k), 'unknown v12 case: %s', caseName);
run_v12_case(cases{k,1},cases{k,2},cases{k,3},cases{k,4},cases{k,5},cases{k,6});
end
