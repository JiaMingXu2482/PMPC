function c=v23_fix_point(c,P)
V=P.vehicle; Fz_r=V.m*V.g*V.lf/V.L;
c.tsl_r=v23_tsl_no_xf(P.tireR,Fz_r);
c.alpha_r_sl=atan(c.tsl_r);
c.mu=V.mu;
end
