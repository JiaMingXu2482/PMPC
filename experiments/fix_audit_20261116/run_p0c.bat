@echo off
cd /d "D:\OneDrive - mail.scut.edu.cn\Thesis\Code\Controller\MAIN\experiments\fix_audit_20261116"
matlab -batch "worker_boot(pwd); run_fix_fh('comp25',3,struct('stopTime',8,'cargo',170,'tau_d_mode',1,'outdir',fullfile(pwd,'results'),'prefix','fix_fh_m1')); disp('M1');" > p0_fh1.log 2>&1
echo EXIT=%ERRORLEVEL% >> p0_fh1.log
