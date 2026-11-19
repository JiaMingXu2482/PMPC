# TTI specification — physical β-r envelope + dual-channel TTI

Status: Step 2 prototype (REVIEW PACKET v8). The sparse Zeng DB (`ok=0` holes,
including μ=0.4/80 km/h) is **not** used. The envelope below is defined for every
(μ, V, δ) and never degrades to “no warning”.

## 1. Symbols and sign convention (aligned with `pmpc_core`)

- State: `beta` [rad] (vehicle sideslip at CG), `r` [rad/s] (yaw rate),
  `phi` [rad] (roll), `p` [rad/s] (roll rate), `Vx` [m/s], `s` [N·m] (7th state,
  damper moment `Md_actual`), `mu` [-] road friction, `delta` [rad] front-wheel angle.
- Rear slip angle (same as `prepare_step.m`):
  `alpha_r = beta - lr * r / Vx`.
- Rear vertical load and nominal rear cornering stiffness (`pmpc_init.m`):
  `Fz_r = m * g * lf / L`, `CarHat = -103.8e3 N/rad`.
- Yaw-rate friction limit: `r_lim = k_r * (mu * g / Vx)`.
- Rear-slip limit: `alpha_r_lim = k_alpha * atan(3 * mu * Fz_r / |CarHat|)`.
- Physical β-r envelope:
  `S_yaw(mu,V) = { (beta,r) : |alpha_r| <= alpha_r_lim  and  |r| <= r_lim }`.
- Static margin:
  `rho_static(beta,r) = max(|alpha_r| / alpha_r_lim, |r| / r_lim)`.
  Stable iff `rho_static <= 1`; it is independent of `delta` and of the damper
  state `s` (suspension position).
- Coefficients: `k_alpha = 0.85`, `k_r = 0.85`, `g = 9.807 m/s^2`.
  All vehicle parameters are read from the `pmpc_init` struct; no hard-coded
  vehicle constants are duplicated here.

The envelope is 100% defined for all (mu, V, delta): there is no LUT lookup and
no `ok` mask.

## 2. TTI_yaw (2-DOF nonlinear Fiala)

Inputs: current `(beta, r, Vx, delta, delta_dot, mu)`. Steering is extrapolated
open-loop (no AFS/Mz feedback):

`delta(t) = delta + delta_dot * t`, `dt = 0.01 s`, `T_max = 1.0 s`.

> **v11 Step-5 closed-loop note:** the online TTI uses `delta_dot = 0`
> (current steering hold) to cut AFS self-excitation. The Step-2/3 offline
> prototype used the measured steering gradient; both use the same envelope
> and `k_alpha = k_r = 0.85`.

2-DOF dynamics (constant Vx):

```text
alpha_f = beta + lf*r/Vx - delta(t)
alpha_r = beta - lr*r/Vx
Fyf = Fiala(alpha_f, |CafHat|, mu, Fz_f)
Fyr = Fiala(alpha_r, |CarHat|, mu, Fz_r)
dVy   = (Fyf*cos(delta) + Fyr)/m - Vx*r
dbeta = dVy / Vx
dr    = (lf*Fyf*cos(delta) - lr*Fyr) / Iz
```

Fiala lateral force (magnitude form, sign restoring the slip):

```text
t = tan(alpha),  t_sl = 3*mu*Fz/C
if |t| < t_sl:
    Fy = -C*t + (C^2/(3*mu*Fz))*t*|t| - (C^3/(27*(mu*Fz)^2))*t^3
else:
    Fy = -sign(t)*mu*Fz
```

`TTI_yaw` is the first time `rho_static(beta(t), r(t)) >= 1`, capped at
`T_max`. If the initial state already violates the envelope, `TTI_yaw = 0`.

## 3. TTI_roll (roll-LTR extrapolation, frozen s)

Same steering extrapolation and lateral dynamics, with roll states integrated and
the 7th state `s` frozen at its current value:

```text
ay    = (Fyf*cos(delta) + Fyr)/m
p_dot = ((ms*g*h_S2R - Kt)*phi + ms*h_S2R*ay - s) / Ix
phi_dot = p
LTR   = (2/(m*g*tf)) * ((m*h_TL - ms*h_S2R)*ay + Kt*phi + s)
```

`TTI_roll` is the first time `|LTR(t)| >= 0.80`, capped at `T_max`.
If the initial LTR already violates 0.80, `TTI_roll = 0`.

## 4. Composite TTI and normalization

```text
TTI  = min(TTI_yaw, TTI_roll)
eta  = saturate((T_th - TTI) / (T_th - T_min), 0, 1)
eta_yaw = saturate((T_th - TTI_yaw) / (T_th - T_min), 0, 1)
T_th = 0.4 s, T_min = 0.1 s
```

`eta` is the risk-driven scheduling signal (`eta=1` imminent, `eta=0` safe).
`eta_yaw` is output separately for diagnostics and for the Step 3 discriminant.
