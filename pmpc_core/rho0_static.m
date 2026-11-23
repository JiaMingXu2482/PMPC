function rho0 = rho0_static(c,P) %#codegen
%RHO0_STATIC  Controller B static risk ratio, paper Eq.(27) / Sec. 6.1.
%   rho0 = max( |r|/r_lim , |alpha_r|/alpha_r_lim , |LTR_meas|/LTR_lim )
%     r_lim       = 0.85*mu*g/Vx
%     alpha_r_lim = 0.85*atan(tsl_r)    (unbraked secant slip limit, prepare_step)
%     LTR_meas    = (Fz_L1+Fz_L2-Fz_R1-Fz_R2)/sum(Fz)  (measured wheel loads)
%     LTR_lim     = 0.80
%   Arithmetic mirrors tti_eval.m @725f27c (v25) line by line so that the
%   locked v25_c2_* results are reproduced; do not "simplify" the order.
K_R   = 0.85;   % yaw-rate / rear-slip envelope shrink factor
LTR_LIM = 0.80; % rollover threshold
V = P.vehicle;
beta = atan2(c.zeta(1), max(c.v,0.5));
r  = c.zeta(2);
Vx = max(abs(c.v),1.0);
mu = min(max(V.mu,0.05),1.2);
x1 = Vx*tan(beta);                       % = Vy (v25 state x(1))
rlim  = K_R*mu*V.g/Vx;
arlim = K_R*atan(c.tsl_r);
Fz = max(c.Fz(:),1);
LTRm = (Fz(1)+Fz(2)-Fz(3)-Fz(4))/sum(Fz);
ar = (x1-V.lr*r)/Vx;
rho0 = max(max(abs(r)/max(rlim,1e-9),abs(ar)/max(arlim,1e-9)),abs(LTRm)/LTR_LIM);
end
