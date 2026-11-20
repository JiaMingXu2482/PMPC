$ErrorActionPreference='Stop'
# v16: C2 x 9 + C6 x 9 + 2 Base regressions, strictly serial.
$Root='D:\OneDrive - mail.scut.edu.cn\Thesis\Code\Controller\EXP_DUALRES_TTI'
$Logs=Join-Path $Root 'PMPC_Results\EXP_DUALRES_TTI\logs'
$OutDir=Join-Path $Root 'PMPC_Results\EXP_DUALRES_TTI\v16_fourway'
$DriveLog=Join-Path $Logs 'v16_driver.log'
$CaseFile=Join-Path $Logs 'v16_case.m'
if(-not(Test-Path $OutDir)){New-Item -ItemType Directory -Path $OutDir|Out-Null}
$pars=@{
 'dlc'=@{backup=Join-Path $Logs 'carsim_par_s0_backup\CED_JT\Run_4d669775-9558-4a06-a4ef-d6a3994def34\Run_all.par';target='D:\Program Files\CarSim2019.0\CarSim2019.0_Data\Results\Run_4d669775-9558-4a06-a4ef-d6a3994def34\Run_all.par'}
 'sla'=@{backup=Join-Path $Logs 'carsim_par_s0_backup\CED_JT\Run_fb630ab5-84ec-4ba0-953f-264cba8ad32c\Run_all.par';target='D:\Program Files\CarSim2019.0\CarSim2019.0_Data\Results\Run_fb630ab5-84ec-4ba0-953f-264cba8ad32c\Run_all.par'}
 'fh'=@{backup=Join-Path $Logs 'carsim_par_s0_backup\CED_JT\Run_81631180-fa65-4272-a318-93dc477b6e33\Run_all.par';target='D:\Program Files\CarSim2019.0\CarSim2019.0_Data\Results\Run_81631180-fa65-4272-a318-93dc477b6e33\Run_all.par'}
}
$sla=@(
 @{p='v16_c2_sla65';m='c2';v=65;mu=0.85;c=170},
 @{p='v16_c2_sla80';m='c2';v=80;mu=0.85;c=170},
 @{p='v16_c6_sla65';m='c6';v=65;mu=0.85;c=170},
 @{p='v16_c6_sla80';m='c6';v=80;mu=0.85;c=170})
$dlc=@(
 @{p='v16_c2_dlc60';m='c2';v=60;mu=0.40;c=170},
 @{p='v16_c2_dlc70';m='c2';v=70;mu=0.40;c=170},
 @{p='v16_c2_dlc80';m='c2';v=80;mu=0.40;c=170},
 @{p='v16_c2_dlc80mu06';m='c2';v=80;mu=0.60;c=170},
 @{p='v16_c2_dlc100';m='c2';v=100;mu=0.85;c=170},
 @{p='v16_c6_dlc60';m='c6';v=60;mu=0.40;c=170},
 @{p='v16_c6_dlc70';m='c6';v=70;mu=0.40;c=170},
 @{p='v16_c6_dlc80';m='c6';v=80;mu=0.40;c=170},
 @{p='v16_c6_dlc80mu06';m='c6';v=80;mu=0.60;c=170},
 @{p='v16_c6_dlc100';m='c6';v=100;mu=0.85;c=170})
$fh=@(
 @{p='v16_c2_fh80';m='c2';v=80;mu='NaN';c=170},
 @{p='v16_c2_fh80c190';m='c2';v=80;mu='NaN';c=190},
 @{p='v16_c6_fh80';m='c6';v=80;mu='NaN';c=170},
 @{p='v16_c6_fh80c190';m='c6';v=80;mu='NaN';c=190})
$batches=@(@{s='sla';items=$sla},@{s='dlc';items=$dlc},@{s='fh';items=$fh})
Add-Content $DriveLog "V16_DRIVER_START $(Get-Date -Format o)"
foreach($b in $batches){
 foreach($x in $b.items){
  $bp=$pars[$b.s].backup;$tp=$pars[$b.s].target
  $bh=(Get-FileHash -LiteralPath $bp -Algorithm SHA256).Hash
  Copy-Item -LiteralPath $bp -Destination $tp -Force
  $mat=Join-Path $OutDir ($x.p+'.mat'); Remove-Item -LiteralPath $mat -Force -ErrorAction SilentlyContinue
  Add-Content $DriveLog "CASE_BEGIN $($x.p) scenario=$($b.s) v=$($x.v) mu=$($x.mu) cargo=$($x.c) mode=$($x.m) restore=$( ((Get-FileHash -LiteralPath $tp -Algorithm SHA256).Hash -eq $bh) )"
  $mm="cd('$Root');`naddpath('$Root');`nrun_v16_case('$($x.p)','$($b.s)',$($x.v),$($x.mu),$($x.c),'$($x.m)');`n"
  Set-Content -LiteralPath $CaseFile -Value $mm -Encoding ASCII
  $out=Join-Path $Logs ('v16_'+$x.p+'.out')
  $exit=-1
  try{ & matlab -batch "run('$CaseFile')" *> $out; $exit=$LASTEXITCODE }catch{ Add-Content $DriveLog "CASE_EXCEPTION $($x.p) $($_.Exception.Message)" }
  Copy-Item -LiteralPath $bp -Destination $tp -Force
  $th=(Get-FileHash -LiteralPath $tp -Algorithm SHA256).Hash
  Add-Content $DriveLog "CASE_END $($x.p) exit=$exit restore_after=$($th -eq $bh) mat=$(Test-Path -LiteralPath $mat)"
 }
}
# Base regressions (minimal opts, native par)
$base=@(
 @{p='v16_reg_base_dlc80';s='dlc';v=80;mu=0.40;c=170},
 @{p='v16_reg_base_fh80';s='fh';v=80;mu='NaN';c=170})
foreach($x in $base){
 $bp=$pars[$x.s].backup;$tp=$pars[$x.s].target
 $bh=(Get-FileHash -LiteralPath $bp -Algorithm SHA256).Hash
 Copy-Item -LiteralPath $bp -Destination $tp -Force
 $mat=Join-Path $OutDir ($x.p+'.mat'); Remove-Item -LiteralPath $mat -Force -ErrorAction SilentlyContinue
 Add-Content $DriveLog "CASE_BEGIN $($x.p) scenario=$($x.s) v=$($x.v) mu=$($x.mu) cargo=$($x.c) mode=base restore=$( ((Get-FileHash -LiteralPath $tp -Algorithm SHA256).Hash -eq $bh) )"
 $mm="cd('$Root');`naddpath('$Root');`nrun_v16_case('$($x.p)','$($x.s)',$($x.v),$($x.mu),$($x.c),'base');`n"
 Set-Content -LiteralPath $CaseFile -Value $mm -Encoding ASCII
 $out=Join-Path $Logs ('v16_'+$x.p+'.out')
 $exit=-1
 try{ & matlab -batch "run('$CaseFile')" *> $out; $exit=$LASTEXITCODE }catch{ Add-Content $DriveLog "CASE_EXCEPTION $($x.p) $($_.Exception.Message)" }
 Copy-Item -LiteralPath $bp -Destination $tp -Force
 $th=(Get-FileHash -LiteralPath $tp -Algorithm SHA256).Hash
 Add-Content $DriveLog "CASE_END $($x.p) exit=$exit restore_after=$($th -eq $bh) mat=$(Test-Path -LiteralPath $mat)"
}
Add-Content $DriveLog "V16_DRIVER_DONE $(Get-Date -Format o)"
