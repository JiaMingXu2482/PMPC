function [HrT,OrT,offT,HrS,OrS]=v21_ltrs(c,V)
%V21_LTRS  Prepare tangent LTR and secant LTR rows.
k=2/(V.m*V.g*V.tf); kg=V.m*V.h_TL-V.ms*V.h_S2R; cd=cos(c.delta); v=max(c.v,.5);
ayT=[(c.Cf*cd+c.Cr)/(V.m*v),(c.Cf*V.lf*cd-c.Cr*V.lr)/(V.m*v),0,0,0,0];
HrT=k*(kg*[ayT 0]+[0 0 V.Kt 0 0 0 1]);
OrT=k*kg*[-c.Cf*cd/V.m,0,0];
offT=k*kg*(c.offset(1)*cd+c.offset(2))/V.m;
ayS=[(c.Csf+ c.Csr)/(V.m*v),(c.Csf*V.lf-c.Csr*V.lr)/(V.m*v),0,0];
HrS=k*(kg*[ayS 0]+[0 0 V.Kt 0 1]);
OrS=k*kg*(-c.Csf/V.m);
end
