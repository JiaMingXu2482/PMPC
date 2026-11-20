function c=v23_make_c(C,P,i)
%V23_MAKE_C  v21 secant operating point with no-xf tsl_r.
[c,aux]=v21_make_c(C,P,i);
tsl_r=v23_tsl_no_xf(P.tireR,aux.Fz_ax(2));
c.tsl_r=tsl_r;
c.alpha_r_sl=atan(tsl_r);
c.mu=P.vehicle.mu;
end
