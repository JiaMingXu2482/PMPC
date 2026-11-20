$ErrorActionPreference = 'Stop'
$Root = 'D:\OneDrive - mail.scut.edu.cn\Thesis\Code\Controller\EXP_DUALRES_TTI'
$Logs = Join-Path $Root 'PMPC_Results\EXP_DUALRES_TTI\logs'
$OutDir = Join-Path $Root 'PMPC_Results\EXP_DUALRES_TTI\v12_matrix'
$DriveLog = Join-Path $Logs 'v12_matrix_driver.log'
$CaseFile = Join-Path $Logs 'v12_case.m'
if (-not (Test-Path $OutDir)) { New-Item -ItemType Directory -Path $OutDir | Out-Null }

$pars = @{
  'dlc' = @{
    backup = Join-Path $Logs 'carsim_par_s0_backup\CED_JT\Run_4d669775-9558-4a06-a4ef-d6a3994def34\Run_all.par'
    target = 'D:\Program Files\CarSim2019.0\CarSim2019.0_Data\Results\Run_4d669775-9558-4a06-a4ef-d6a3994def34\Run_all.par'
  }
  'sla' = @{
    backup = Join-Path $Logs 'carsim_par_s0_backup\CED_JT\Run_fb630ab5-84ec-4ba0-953f-264cba8ad32c\Run_all.par'
    target = 'D:\Program Files\CarSim2019.0\CarSim2019.0_Data\Results\Run_fb630ab5-84ec-4ba0-953f-264cba8ad32c\Run_all.par'
  }
  'fh' = @{
    backup = Join-Path $Logs 'carsim_par_s0_backup\CED_JT\Run_81631180-fa65-4272-a318-93dc477b6e33\Run_all.par'
    target = 'D:\Program Files\CarSim2019.0\CarSim2019.0_Data\Results\Run_81631180-fa65-4272-a318-93dc477b6e33\Run_all.par'
  }
}

$cases = @(
  @{p='v12_dlc60_mu04_tti'; s='dlc'; v=60;  mu=0.40; c=170; t=1},
  @{p='v12_dlc70_mu04_base'; s='dlc'; v=70; mu=0.40; c=170; t=0},
  @{p='v12_dlc70_mu04_tti';  s='dlc'; v=70; mu=0.40; c=170; t=1},
  @{p='v12_dlc80_mu06_base'; s='dlc'; v=80; mu=0.60; c=170; t=0},
  @{p='v12_dlc80_mu06_tti';  s='dlc'; v=80; mu=0.60; c=170; t=1},
  @{p='v12_dlc100_mu085_base'; s='dlc'; v=100; mu=0.85; c=170; t=0},
  @{p='v12_dlc100_mu085_tti';  s='dlc'; v=100; mu=0.85; c=170; t=1},
  @{p='v12_sla65_mu085_base'; s='sla'; v=65; mu=0.85; c=170; t=0},
  @{p='v12_sla65_mu085_tti';  s='sla'; v=65; mu=0.85; c=170; t=1},
  @{p='v12_sla80_mu085_base'; s='sla'; v=80; mu=0.85; c=170; t=0},
  @{p='v12_sla80_mu085_tti';  s='sla'; v=80; mu=0.85; c=170; t=1},
  @{p='v12_fh80_c190_base'; s='fh'; v=80; mu=0.90; c=190; t=0},
  @{p='v12_fh80_c190_tti';  s='fh'; v=80; mu=0.90; c=190; t=1}
)

Add-Content $DriveLog "V12_MATRIX_DRIVER_START $(Get-Date -Format o)"
foreach ($c in $cases) {
  $p = $c.p; $s = $c.s; $v = $c.v; $mu = $c.mu; $cargo = $c.c; $tti = $c.t
  $par = $pars[$s]
  $backup = $par.backup
  $target = $par.target
  $bh = (Get-FileHash -LiteralPath $backup -Algorithm SHA256).Hash
  Copy-Item -LiteralPath $backup -Destination $target -Force
  $th = (Get-FileHash -LiteralPath $target -Algorithm SHA256).Hash
  Add-Content $DriveLog "CASE_BEGIN $p scenario=$s v=$v mu=$mu cargo=$cargo tti=$tti restore_before=$($th -eq $bh)"
  $mat = Join-Path $OutDir ($p + '.mat')
  Remove-Item -LiteralPath $mat -Force -ErrorAction SilentlyContinue
  $m = @"
cd('$Root');
addpath('PMPC_Results/EXP_DUALRES_TTI/logs');
run_v12_case('$p','$s',$v,$mu,$cargo,$tti);
"@
  Set-Content -LiteralPath $CaseFile -Value $m -Encoding ASCII
  $out = Join-Path $Logs ('v12_' + $p + '.out')
  $batch = "run('$CaseFile')"
  $exit = -1
  try {
    & matlab -batch $batch *> $out
    $exit = $LASTEXITCODE
  } catch {
    Add-Content $DriveLog "CASE_EXCEPTION $p $($_.Exception.Message)"
  }
  Copy-Item -LiteralPath $backup -Destination $target -Force
  $th2 = (Get-FileHash -LiteralPath $target -Algorithm SHA256).Hash
  $matOk = Test-Path -LiteralPath $mat
  Add-Content $DriveLog "CASE_END $p exit=$exit restore_after=$($th2 -eq $bh) mat=$matOk"
}
Add-Content $DriveLog "V12_MATRIX_DRIVER_DONE $(Get-Date -Format o)"
