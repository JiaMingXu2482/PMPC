$ErrorActionPreference='Stop'
# v17: TTI-v17 x9 + C6fix x9 + C1 FH-c190 + 2 Base = 21 serial runs.
$Root='D:\OneDrive - mail.scut.edu.cn\Thesis\Code\Controller\EXP_DUALRES_TTI'
$Logs=Join-Path $Root 'PMPC_Results\EXP_DUALRES_TTI\logs'
$OutDir=Join-Path $Root 'PMPC_Results\EXP_DUALRES_TTI\v17_coupled'
$DriveLog=Join-Path $Logs 'v17_driver.log'
$CaseFile=Join-Path $Logs 'v17_case.m'
if(-not(Test-Path $OutDir)){New-Item -ItemType Directory -Path $OutDir|Out-Null}
$pars=@{
 'dlc'=@{backup=Join-Path $Logs 'carsim_par_s0_backup\CED_JT\Run_4d669775-9558-4a06-a4ef-d6a3994def34\Run_all.par';target='D:\Program Files\CarSim2019.0\CarSim2019.0_Data\Results\Run_4d669775-9558-4a06-a4ef-d6a3994def34\Run_all.par'}
 'sla'=@{backup=Join-Path $Logs 'carsim_par_s0_backup\CED_JT\Run_fb630ab5-84ec-4ba0-953f-264cba8ad32c\Run_all.par';target='D:\Program Files\CarSim2019.0\CarSim2019.0_Data\Results\Run_fb630ab5-84ec-4ba0-953f-264cba8ad32c\Run_all.par'}
 'fh'=@{backup=Join-Path $Logs 'carsim_par_s0_backup\CED_JT\Run_81631180-fa65-4272-a318-93dc477b6e33\Run_all.par';target='D:\Program Files\CarSim2019.0\CarSim2019.0_Data\Results\Run_81631180-fa65-4272-a318-93dc477b6e33\Run_all.par'}
}
$cases=@(
 @{p='v17_tti_dlc60';s='dlc';v=60;mu=0.40;c=170;m='tti'},
 @{p='v17_tti_dlc70';s='dlc';v=70;mu=0.40;c=170;m='tti'},
 @{p='v17_tti_dlc80';s='dlc';v=80;mu=0.40;c=170;m='tti'},
 @{p='v17_tti_dlc80mu06';s='dlc';v=80;mu=0.60;c=170;m='tti'},
 @{p='v17_tti_dlc100';s='dlc';v=100;mu=0.85;c=170;m='tti'},
 @{p='v17_tti_sla65';s='sla';v=65;mu=0.85;c=170;m='tti'},
 @{p='v17_tti_sla80';s='sla';v=80;mu=0.85;c=170;m='tti'},
 @{p='v17_tti_fh80';s='fh';v=80;mu='NaN';c=170;m='tti'},
 @{p='v17_tti_fh80c190';s='fh';v=80;mu='NaN';c=190;m='tti'},
 @{p='v17_c6fix_dlc60';s='dlc';v=60;mu=0.40;c=170;m='c6fix'},
 @{p='v17_c6fix_dlc70';s='dlc';v=70;mu=0.40;c=170;m='c6fix'},
 @{p='v17_c6fix_dlc80';s='dlc';v=80;mu=0.40;c=170;m='c6fix'},
 @{p='v17_c6fix_dlc80mu06';s='dlc';v=80;mu=0.60;c=170;m='c6fix'},
 @{p='v17_c6fix_dlc100';s='dlc';v=100;mu=0.85;c=170;m='c6fix'},
 @{p='v17_c6fix_sla65';s='sla';v=65;mu=0.85;c=170;m='c6fix'},
 @{p='v17_c6fix_sla80';s='sla';v=80;mu=0.85;c=170;m='c6fix'},
 @{p='v17_c6fix_fh80';s='fh';v=80;mu='NaN';c=170;m='c6fix'},
 @{p='v17_c6fix_fh80c190';s='fh';v=80;mu='NaN';c=190;m='c6fix'},
 @{p='v17_c1_fh80_c190';s='fh';v=80;mu='NaN';c=190;m='c1'},
 @{p='v17_reg_base_dlc80';s='dlc';v=80;mu=0.40;c=170;m='base'},
 @{p='v17_reg_base_fh80';s='fh';v=80;mu='NaN';c=170;m='base'}
)
Add-Content $DriveLog "V17_DRIVER_START $(Get-Date -Format o)"
foreach($x in $cases){
 $bp=$pars[$x.s].backup;$tp=$pars[$x.s].target
 $bh=(Get-FileHash -LiteralPath $bp -Algorithm SHA256).Hash
 Copy-Item -LiteralPath $bp -Destination $tp -Force
 $mat=Join-Path $OutDir ($x.p+'.mat'); Remove-Item -LiteralPath $mat -Force -ErrorAction SilentlyContinue
 Add-Content $DriveLog "CASE_BEGIN $($x.p) scenario=$($x.s) v=$($x.v) mu=$($x.mu) cargo=$($x.c) mode=$($x.m) restore=$( ((Get-FileHash -LiteralPath $tp -Algorithm SHA256).Hash -eq $bh) )"
 $mm="cd('$Root');`naddpath('$Root');`nrun_v17_case('$($x.p)','$($x.s)',$($x.v),$($x.mu),$($x.c),'$($x.m)');`n"
 Set-Content -LiteralPath $CaseFile -Value $mm -Encoding ASCII
 $out=Join-Path $Logs ('v17_'+$x.p+'.out')
 $exit=-1
 try{ & matlab -batch "run('$CaseFile')" *> $out; $exit=$LASTEXITCODE }catch{ Add-Content $DriveLog "CASE_EXCEPTION $($x.p) $($_.Exception.Message)" }
 Copy-Item -LiteralPath $bp -Destination $tp -Force
 $th=(Get-FileHash -LiteralPath $tp -Algorithm SHA256).Hash
 Add-Content $DriveLog "CASE_END $($x.p) exit=$exit restore_after=$($th -eq $bh) mat=$(Test-Path -LiteralPath $mat)"
}
Add-Content $DriveLog "V17_DRIVER_DONE $(Get-Date -Format o)"
