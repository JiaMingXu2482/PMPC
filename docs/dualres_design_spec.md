# Four-way TVT comparison (v16)

This branch is based on the recommended TTI baseline `exp-tti-v12-matrix`.
The dual-resolution design history lives on the experiment branches; this
document records the v16 fair-comparison contract only.

## Controllers

- C1: Fixed-MPC (`controller=1`).
- TTI: Proposed TTI v12 (`controller=1` + R_Mz scheduling).
- C2: Zeng-2025 (`controller=2`, rho_I0=0.7, rho_dI=0.3).
- C6: Zhao-2026 (`controller=4`, c6_floor=0.1).

## Shared parameters (explicit opts for C2/C6)

- DLC: Q=[0;0;10;0;50;20;0], R=[100;200;0.1], slack 2000, Wb=10,
  Ts=0.1/Np=10/Nc=5, tau_d=1e-4, preview_L=0.03/alpha=1.
- Slalom: Q=[0;0;5;0;50;5;0], R=[0.1;500;0.1], slack 5,
  Ts=0.1/Np=10/Nc=5, tau_d=1e-4, preview off.
- FH80: Q=[0;10;40;0;0;0;0], R=[0.1;500;50],
  slack=[100;100;1e4;1e-3], Ts=0.05/Np=12/Nc=6, tau_d=1e-4, preview off,
  afs_on=false, no opts.mu (native road).

`c6_floor` is whitelisted in `run_dlc/run_slalom/run_fishhook`. Unit test:
C6 high-LTR factors `[0.3223 0.1000 0.6777 1.0000 0.1000 1.0000]` vs all-1
at c6_floor=1; C2 unified Q_norm equals C1; C1 defaults unchanged.

## Result

20 serial runs: 18 competitor runs + 2 Base regressions. Base
`max|ΔD|=0.0`; all runs QP=100%, N_skip=0. C2 equals C1 at DLC70 and
DLC80-mu04 (Zeng DB `ok=0` fallback). C6 is best in FH rollover
(LTR 0.7455/0.7636) and low-mu DLC tracking (0.4260), but is poor in Slalom.
C1 remains best in Slalom. See `SUMMARY_FOURWAY_TVT.md`.
