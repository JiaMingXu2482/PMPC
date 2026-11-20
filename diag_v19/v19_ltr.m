function [Hr,Or,off] = v19_ltr(c,V)
%V19_LTR  prepare_step LTR_LTV output row and input row.
cd=cos(c.delta); Cf=c.Cf; Cr=c.Cr; v=max(c.v,0.5);
ay=[(Cf*cd+Cr)/(V.m*v), (Cf*V.lf*cd-Cr*V.lr)/(V.m*v), 0,0,0,0];
kg=V.m*V.h_TL - V.ms*V.h_S2R;
k=2/(V.m*V.g*V.tf);
Hr=k*(kg*[ay 0] + [0 0 V.Kt 0 0 0 1]);
Or=k*kg*[-Cf*cd/V.m, 0, 0];
off=k*kg*(c.offset(1)*cd + c.offset(2))/V.m;
end
