function [tti,eta,ch,tr,ty]=v20_tti_t_pre(p,c,P,var)
Np=P.M.Np; Ts=P.M.Ts; X=reshape(p.y,7,Np); X=X+reshape(p.Y(:,2),7,Np)*(-c.zeta(9));
u=[c.zeta(8);0;c.zeta(10)]; [Hr,Or,off]=v20_ltrs(c,P.vehicle);
ltr=Hr(1,:)*X+Or*u+off; af=(X(1,:)+P.vehicle.lf*X(2,:))./max(c.v,.5)-c.delta;
ar=(X(1,:)-P.vehicle.lr*X(2,:))./max(c.v,.5); r=X(2,:); t=(1:Np)*Ts;
X0=c.zeta(1:7); l0=Hr(1,:)*X0+Or*u+off; a0=(X0(1)+P.vehicle.lf*X0(2))/max(c.v,.5)-c.delta;
b0=(X0(1)-P.vehicle.lr*X0(2))/max(c.v,.5);
t=[0 t]; af=[a0 af]; ar=[b0 ar]; r=[X0(2) r]; ltr=[l0 ltr];
[tti,eta,ch,tr,ty]=v20_candidate(t,af,ar,r,ltr,c,P,var.kind,var.k,var.Tth,var.Tmin,var.eta_mode);
end
