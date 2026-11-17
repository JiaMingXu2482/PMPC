@echo off
cd /d "D:\OneDrive - mail.scut.edu.cn\Thesis\Code\Controller\MAIN\experiments\fix_audit_20261116"
matlab -batch "worker_boot(pwd); run_fix_dlc(3,75,struct('stopTime',15,'tau_d',1e-4,'prefix','fix_dlc75')); disp('D1');" > p0_dlc.log 2>&1
echo EXIT=%ERRORLEVEL% >> p0_dlc.log
matlab -batch "worker_boot(pwd); run_fix_sla(3,80,struct('stopTime',8,'tau_d',1e-4,'prefix','fix_sla80')); disp('S1');" > p0_sla.log 2>&1
echo EXIT=%ERRORLEVEL% >> p0_sla.log
