function [TTI,TTI_yaw,TTI_roll,eta,eta_yaw,rho0] = tti_eval_v12_ref(beta,r,phi,p,Vx,delta,delta_dot,mu,s,P) %#codegen
%TTI_EVAL  Physical beta-r envelope + dual-channel time-to-instability.
%   Inputs are SI units: beta/r/phi/delta [rad], p [rad/s], Vx [m/s],
%   delta_dot [rad/s], s (7th state Md_actual) [N*m], mu [-], P=pmpc params.
%   TTI_yaw : first rho_static >= 1 under open-loop delta(t)=delta+delta_dot*t
%   TTI_roll: first |LTR| >= 0.80 under the same input and frozen s
%   TTI=min(TTI_yaw,TTI_roll); eta/eta_yaw use T_th=0.4, T_min=0.1.
%   All loops are fixed-size for code generation.

T_MAX = 1.0;
DT    = 0.01;
NMAX  = 100;
T_TH  = 0.4;
T_MIN = 0.1;

V  = P.vehicle;
Vx = max(abs(Vx), 1.0);
mu = min(max(mu, 0.05), 1.2);

Fz_f = V.m * V.g * V.lr / V.L;
Fz_r = V.m * V.g * V.lf / V.L;
a_r_lim = 0.85 * atan(3 * mu * Fz_r / max(abs(V.CarHat), 1));
r_lim   = 0.85 * mu * V.g / Vx;
kap     = 2 / (V.m * V.g * V.tf);

alpha_r0 = beta - V.lr * r / Vx;
rho0 = max(abs(alpha_r0) / max(a_r_lim, 1e-9), abs(r) / max(r_lim, 1e-9));

% ---------------- TTI_yaw ----------------
TTI_yaw = T_MAX;
if rho0 >= 1
    TTI_yaw = 0;
else
    b  = beta;
    rr = r;
    for k = 1:NMAX
        t = k * DT;
        d = delta + delta_dot * t;
        d = min(max(d, -0.60), 0.60);
        af = b + V.lf * rr / Vx - d;
        ar = b - V.lr * rr / Vx;
        Fyf = fiala(af, abs(V.CafHat), mu, Fz_f);
        Fyr = fiala(ar, abs(V.CarHat), mu, Fz_r);
        dVy = (Fyf * cos(d) + Fyr) / V.m - Vx * rr;
        b  = b  + DT * (dVy / Vx);
        rr = rr + DT * ((V.lf * Fyf * cos(d) - V.lr * Fyr) / V.Iz);
        ar = b - V.lr * rr / Vx;
        rho = max(abs(ar) / max(a_r_lim, 1e-9), abs(rr) / max(r_lim, 1e-9));
        if rho >= 1
            TTI_yaw = t;
            break;
        end
    end
end

% ---------------- TTI_roll ----------------
TTI_roll = T_MAX;
ay0 = lat_accel(beta, r, delta, Vx, mu, V, Fz_f, Fz_r);
LTR0 = kap * ((V.m * V.h_TL - V.ms * V.h_S2R) * ay0 + V.Kt * phi + s);
if abs(LTR0) >= 0.80
    TTI_roll = 0;
else
    ph = phi;
    pp = p;
    b  = beta;
    rr = r;
    for k = 1:NMAX
        t = k * DT;
        d = delta + delta_dot * t;
        d = min(max(d, -0.60), 0.60);
        af = b + V.lf * rr / Vx - d;
        ar = b - V.lr * rr / Vx;
        Fyf = fiala(af, abs(V.CafHat), mu, Fz_f);
        Fyr = fiala(ar, abs(V.CarHat), mu, Fz_r);
        ay = (Fyf * cos(d) + Fyr) / V.m;
        p_dot = ((V.ms * V.g * V.h_S2R - V.Kt) * ph + V.ms * V.h_S2R * ay - s) / V.Ix;
        ph = ph + DT * pp;
        pp = pp + DT * p_dot;
        dVy = ay - Vx * rr;
        b  = b  + DT * (dVy / Vx);
        rr = rr + DT * ((V.lf * Fyf * cos(d) - V.lr * Fyr) / V.Iz);
        LTR = kap * ((V.m * V.h_TL - V.ms * V.h_S2R) * ay + V.Kt * ph + s);
        if abs(LTR) >= 0.80
            TTI_roll = t;
            break;
        end
    end
end

TTI = min(TTI_yaw, TTI_roll);
eta     = min(max((T_TH - TTI)     / (T_TH - T_MIN), 0), 1);
eta_yaw = min(max((T_TH - TTI_yaw) / (T_TH - T_MIN), 0), 1);
end

function ay = lat_accel(beta, r, delta, Vx, mu, V, Fz_f, Fz_r)
af = beta + V.lf * r / Vx - delta;
ar = beta - V.lr * r / Vx;
Fyf = fiala(af, abs(V.CafHat), mu, Fz_f);
Fyr = fiala(ar, abs(V.CarHat), mu, Fz_r);
ay = (Fyf * cos(delta) + Fyr) / V.m;
end

function Fy = fiala(alpha, C, mu, Fz)
a = min(max(alpha, -1.45), 1.45);
t = tan(a);
C = max(abs(C), 1);
Fz = max(Fz, 1);
mu = max(mu, 1e-3);
tsl = 3 * mu * Fz / C;
if abs(t) < tsl
    Fy = -C * t + (C^2 / (3 * mu * Fz)) * t * abs(t) ...
         - (C^3 / (27 * (mu * Fz)^2)) * t^3;
else
    Fy = -sign(t) * mu * Fz;
end
end
