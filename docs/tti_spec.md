# TTI specification — v17 four-state coupled yaw/roll TTI

Status: v17 (branch `exp/v17-coupled-tti`). This document supersedes the
v8–v16 static β-r envelope / dual-channel prototype. The implementation is
`tti_eval.m`; the online call in `pmpc_core/pmpc_step.m` passes only the current
vehicle state and a constant steering hold.

## 1. Inputs and outputs

```matlab
[TTI,TTI_yaw,TTI_roll,eta,eta_yaw,rho0] = ...
    tti_eval(beta,r,phi,p,Vx,delta,mu,s,P,T_horizon)
```

- `beta` [rad], `r` [rad/s], `phi` [rad], `p` [rad/s]: current four states.
- `Vx` [m/s], `delta` [rad], `mu` [-]: current speed, front-wheel angle, friction.
- `s` [N·m]: current measured/commanded damper moment (`Md_actual`, state 7).
- `P`: `pmpc_init` parameter struct (`P.vehicle`, `P.tireF`, `P.tireR`).
- `T_horizon` [s]: optional; default `0.40`, clamped to `[0.10, 1.00]`.
- `rho0`: initial LTR magnitude, diagnostics only (not used as an envelope).

The online controller uses `T_horizon = 0.40 s` (40 steps of `dt = 0.01 s`).
The offline Step-3 discriminant calls `T_horizon = 1.00 s`. There are **no
maneuver branches, no future path curvature, no lookup tables, and no
steady-state envelope**. Only the current state is used.

## 2. Four-state prediction model

Constant steering hold (`delta(t) = delta`) and constant `Vx` over the horizon.
The states are integrated with explicit Euler at `dt = 0.01 s`:

```text
alpha_f = beta + lf*r/Vx - delta
alpha_r = beta - lr*r/Vx
```

Each wheel uses a load-sensitive Fiala tire. For wheel vertical load `Fz_w`:

```text
z    = clip(2*Fz_w, fzlo, fzhi)
C_w  = Fz_w * polyval(cq, z)
mu_w = clip(mu * polyval(mq, z) / mu0, 0.05, 1.2)
t    = tan(clip(alpha, -1.45, 1.45))
t_sl = 3*mu_w*Fz_w/C_w
if |t| < t_sl:
    Fy  = -C_w*t + (C_w^2/(3*mu_w*Fz_w))*t*|t| ...
          - (C_w^3/(27*(mu_w*Fz_w)^2))*t^3
    dFy = -(C_w/cos(alpha)^2) * (1 - |t|/t_sl)^2
else:
    Fy  = -sign(t)*mu_w*Fz_w
    dFy = 0
```

`cq`, `mq`, `fzlo`, `fzhi`, and `mu0` come from `P.tireF` / `P.tireR`; no
vehicle constants are duplicated. A wheel with `Fz_w <= 1e-6` produces zero
force and zero tangent stiffness.

Vertical load transfer uses the previous lateral acceleration estimate:

```text
LTR_load = kap_ltr * ((m*h_TL - ms*h_S2R)*ay_prev + Kt*phi + Md)
Fz_fL = max(0.5*Fz_f*(1 + LTR_load), 0)   % same for fR, rL, rR
kap_ltr = 2/(m*g*tf)
```

The lateral acceleration and yaw/roll accelerations are

```text
ay   = ((FyfL + FyfR)*cos(delta) + FyrL + FyrR)/m
dVy  = ay - Vx*r
dbeta= dVy/Vx
dr   = (lf*(FyfL + FyfR)*cos(delta) - lr*(FyrL + FyrR))/Iz
pdot = ((ms*g*h_S2R - Kt)*phi + ms*h_S2R*ay - Md)/Ix
```

The roll damper is frozen at a dissipative coefficient derived from the current
state:

```text
if |p| > 0.02 and s*p > 0:
    c_roll = clip(s/p, 2500, 25000)   % N·m·s/rad
else:
    c_roll = 2500
Md(t) = c_roll * p(t)
```

`c_roll` is held constant over the horizon; `Md(t)` still varies with the
predicted roll rate. This avoids the non-dissipative branch of the actuator.

## 3. Events

Three events are checked at every 10 ms step, in this order. The first event
sets the corresponding TTI and stops the integration.

1. **Yaw stability loss.** Form the 2×2 yaw/sideslip Jacobian using the
   effective axle tangent stiffnesses `Cf_eff = CfL + CfR`,
   `Cr_eff = CrL + CrR` (absolute values are used for the stability test):

   ```text
   J11 = -(Cf + Cr)/(m*Vx)
   J12 = (lr*Cr - lf*Cf)/(m*Vx^2) - 1
   J21 = (lr*Cr - lf*Cf)/Iz
   J22 = -(lf^2*Cf + lr^2*Cr)/(Iz*Vx)
   ```

   The event fires when Routh–Hurwitz fails: `det(J) <= 0` or `tr(J) >= 0`.
   This is a local yaw-stability criterion, not a predefined β-r envelope.

2. **Front-axle controllability loss.** The event fires when the front-axle
   tangent steering stiffness collapses:

   ```text
   |Cf_eff| <= 0.05 * |CafHat|
   ```

   `CafHat` is the nominal front cornering stiffness from `pmpc_init`.

3. **Inner wheel lift.** The event fires when the instantaneous load-transfer
   ratio reaches the lift boundary:

   ```text
   |LTR| >= 1.0
   ```

   `LTR = kap_ltr*((m*h_TL - ms*h_S2R)*ay + Kt*phi + Md)`.

`TTI_yaw` records the first event-1 or event-2 time; `TTI_roll` records the
first event-3 time. Both are initialized to `T_horizon`. Because the loop starts
at `k = 1`, the earliest reported TTI is `0.01 s`.

## 4. Composite TTI and scheduling

```text
TTI = min(TTI_yaw, TTI_roll)
eta     = sat((T_th - TTI)     / (T_th - T_min), 0, 1)
eta_yaw = sat((T_th - TTI_yaw) / (T_th - T_min), 0, 1)
T_th = 0.40 s, T_min = 0.10 s
```

`eta` drives `R_Mz = R_Mz0 * 10^(-kappa*eta)` with `kappa = 1` in the v17
experiments. `eta_yaw` is diagnostic only.

## 5. Numerics, code generation, and timing

- Scalar fixed loops, `NMAX = ceil(T_horizon/DT) <= 100`; codegen-safe.
- Online default is 40 steps; the 1.0 s discriminant is offline only.
- `Vx` is floored at 1.0 m/s and `mu` clamped to `[0.05, 1.2]`.
- v17 unit/benchmark on MATLAB R2024b: 10,000 calls, mean 571.1 µs,
  p99 1044.5 µs, max 5485.9 µs (includes cold-start outliers). All event and
  C6-factor tests pass (`V17_UNIT_PASS`).

## 6. Related controller note (C6 polarity)

v17 also fixes the C6/Zhao-2026 adaptive-weight polarity in
`pmpc_core/pmpc_step.m`:

```text
f4 = max(1-gam, 0.1)   % R_delta
f5 = max(gam,   0.1)   % R_Mz
f6 = max(1-zet, 0.1)   % R_Md
```

The v16 implementation used `f4=gam`, `f5=1-gam`, `f6=zet`, which inverted the
intended stable/unstable weighting.
