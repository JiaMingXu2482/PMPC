@echo off
cd /d "D:\OneDrive - mail.scut.edu.cn\Thesis\Code\Controller\MAIN\experiments\fix_audit_20261116"
matlab -batch "worker_boot(pwd); run_fix_fh('comp25',3,struct('stopTime',8,'cargo',170,'tau_d_mode',3,'outdir',fullfile(pwd,'results'),'prefix','fix_fh_m3')); disp('M3');" > p0_fh3.log 2>&1
echo EXIT=%ERRORLEVEL% >> p0_fh3.log
matlab -batch "worker_boot(pwd); run_fix_fh('comp25',3,struct('stopTime',8,'cargo',170,'tau_d_mode',4,'outdir',fullfile(pwd,'results'),'prefix','fix_fh_m4')); disp('M4');" > p0_fh4.log 2>&1
echo EXIT=%ERRORLEVEL% >> p0_fh4.log
