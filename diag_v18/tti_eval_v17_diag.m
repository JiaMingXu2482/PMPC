function [TTI,TTI_yaw,TTI_roll,eta,eta_yaw,rho0,event_id] = tti_eval_v17_diag(beta,r,phi,p,Vx,delta,mu,s,P,T_horizon) %#codegen
%TTI_EVAL  Four-state coupled yaw-roll stability/controllability TTI.
%   Online call uses only the current state (beta,r,phi,p,Vx,delta,mu,Md)
%   and a constant steering hold. The default horizon is T_th=0.40 s (40
%   steps of dt=0.01 s); the offline discriminant may pass T_horizon=1.0 s.
%   Events (first one breaks):
%     1) yaw 2x2 Jacobian violates Routh-Hurwitz (det<=0 or tr>=0);
%     2) front-axle tangent steering stiffness |Cf_eff|<=5% |CafHat|;
%     3) inner wheel lift |LTR|>=1.0.
%   eta=sat((T_th-TTI)/(T_th-T_min)), T_th=0.40, T_min=0.10.
%   Md is a frozen dissipative damper coefficient c_roll*p(t), c_roll in
%   [2500,25000] N*m*s/rad. Pure scalar fixed loops, codegen-safe.

DT = 0.01;
T_TH = 0.40;
T_MIN = 0.10;
if nargin < 10 || isempty(T_horizon), T_horizon = T_TH; end
T_horizon = min(max(T_horizon, 0.10), 1.00);
NMAX = ceil(T_horizon / DT);

V = P.vehicle;
Vx = max(abs(Vx), 1.0);
mu = min(max(mu, 0.05), 1.2);
Fz_f = V.m * V.g * V.lr / V.L;
Fz_r = V.m * V.g * V.lf / V.L;
kap_ltr = 2 / (V.m * V.g * V.tf);

% Frozen dissipative roll-damper coefficient.
c_roll = 2500;
if abs(p) > 0.02 && s * p > 0
    c_roll = min(max(s / p, 2500), 25000);
end

TTI_yaw  = T_horizon;
TTI_roll = T_horizon;
event_id = 0;
b = beta; rr = r; ph = phi; pp = p;

% Initial LTR estimate (static-load forces) for diagnostics only.
ay_est = axle_ay(b, rr, delta, Vx, Fz_f, Fz_r, mu, V, P);
LTR0 = kap_ltr * ((V.m*V.h_TL - V.ms*V.h_S2R)*ay_est + V.Kt*ph + s);
rho0 = abs(LTR0);

for k = 1:NMAX
    t = k * DT;
    Md = c_roll * pp;
    [FyfL,FyfR,FyrL,FyrR,CfEff,CrEff,ay,LTR] = wheel_state( ...
        b, rr, ph, pp, delta, Md, Vx, mu, V, P, Fz_f, Fz_r, kap_ltr, ay_est);
    ev1 = ~yaw_stable(CfEff, CrEff, V, Vx);
    ev2 = abs(CfEff) <= 0.05 * abs(V.CafHat);
    ev3 = abs(LTR) >= 1.0;
    if ev1 || ev2
        TTI_yaw = min(TTI_yaw, t);
        if ev1, event_id = 1; else, event_id = 2; end
    end
    if ev3
        TTI_roll = min(TTI_roll, t);
        if ~(ev1 || ev2), event_id = 3; end
    end
    if ev1 || ev2 || ev3
        break;
    end
    dVy = ((FyfL + FyfR)*cos(delta) + FyrL + FyrR) / V.m - Vx * rr;
    dbeta = dVy / Vx;
    dr = (V.lf*(FyfL + FyfR)*cos(delta) - V.lr*(FyrL + FyrR)) / V.Iz;
    pdot = ((V.ms*V.g*V.h_S2R - V.Kt)*ph + V.ms*V.h_S2R*ay - Md) / V.Ix;
    b  = b  + DT * dbeta;
    rr = rr + DT * dr;
    ph = ph + DT * pp;
    pp = pp + DT * pdot;
    ay_est = ay;
end

TTI = min(TTI_yaw, TTI_roll);
eta     = min(max((T_TH - TTI)     / (T_TH - T_MIN), 0), 1);
eta_yaw = min(max((T_TH - TTI_yaw) / (T_TH - T_MIN), 0), 1);
end

function [FyfL,FyfR,FyrL,FyrR,CfEff,CrEff,ay,LTR] = wheel_state( ...
    b,rr,ph,pp,delta,Md,Vx,mu,V,P,Fz_f,Fz_r,kap_ltr,ay_est)
LTR0 = kap_ltr * ((V.m*V.h_TL - V.ms*V.h_S2R)*ay_est + V.Kt*ph + Md);
FzfL = max(0.5*Fz_f*(1 + LTR0), 0);
FzfR = max(0.5*Fz_f*(1 - LTR0), 0);
FzrL = max(0.5*Fz_r*(1 + LTR0), 0);
FzrR = max(0.5*Fz_r*(1 - LTR0), 0);
af = b + V.lf*rr/Vx - delta;
ar = b - V.lr*rr/Vx;
[FyfL,CfL] = tire_wheel(af, FzfL, mu, P.tireF);
[FyfR,CfR] = tire_wheel(af, FzfR, mu, P.tireF);
[FyrL,CrL] = tire_wheel(ar, FzrL, mu, P.tireR);
[FyrR,CrR] = tire_wheel(ar, FzrR, mu, P.tireR);
CfEff = CfL + CfR;
CrEff = CrL + CrR;
ay = ((FyfL + FyfR)*cos(delta) + FyrL + FyrR) / V.m;
LTR = kap_ltr * ((V.m*V.h_TL - V.ms*V.h_S2R)*ay + V.Kt*ph + Md);
end

function ay = axle_ay(b,r,delta,Vx,Fz_f,Fz_r,mu,V,P)
af = b + V.lf*r/Vx - delta;
ar = b - V.lr*r/Vx;
[FyfL,~] = tire_wheel(af, 0.5*Fz_f, mu, P.tireF);
[FyfR,~] = tire_wheel(af, 0.5*Fz_f, mu, P.tireF);
[FyrL,~] = tire_wheel(ar, 0.5*Fz_r, mu, P.tireR);
[FyrR,~] = tire_wheel(ar, 0.5*Fz_r, mu, P.tireR);
ay = ((FyfL + FyfR)*cos(delta) + FyrL + FyrR) / V.m;
end

function [Fy,dFy] = tire_wheel(alpha,Fz_w,mu,T)
if Fz_w <= 1e-6
    Fy = 0; dFy = 0;
    return
end
z = min(max(2*Fz_w, T.fzlo), T.fzhi);
Cw = max(Fz_w * polyval(T.cq, z), 1);
mu0 = max(T.mu, 1e-6);
muw = min(max(mu * polyval(T.mq, z) / mu0, 0.05), 1.2);
a = min(max(alpha, -1.45), 1.45);
tt = tan(a);
tsl = 3 * muw * Fz_w / Cw;
if abs(tt) < tsl
    Fy = -Cw*tt + (Cw^2/(3*muw*Fz_w))*tt*abs(tt) ...
         - (Cw^3/(27*(muw*Fz_w)^2))*tt^3;
    dFy = -(Cw/(cos(a)^2)) * (1 - abs(tt)/tsl)^2;
else
    Fy = -sign(tt) * muw * Fz_w;
    dFy = 0;
end
end

function ok = yaw_stable(CfEff,CrEff,V,Vx)
Cf = abs(CfEff); Cr = abs(CrEff);
J11 = -(Cf + Cr)/(V.m*Vx);
J12 = (V.lr*Cr - V.lf*Cf)/(V.m*Vx^2) - 1;
J21 = (V.lr*Cr - V.lf*Cf)/V.Iz;
J22 = -(V.lf^2*Cf + V.lr^2*Cr)/(V.Iz*Vx);
tr = J11 + J22;
detJ = J11*J22 - J12*J21;
ok = (detJ > 0) && (tr < 0);
end
