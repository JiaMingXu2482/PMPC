function c=v25_make_c(C,P,i)
V=P.vehicle; D=C.D; Vx=max(C.on.Vx(i),1); Vy=C.on.Vy(i); r=C.on.r(i);
phi=D(3,i); pp=D(4,i); ey=D(1,i); epsi=D(2,i); Md=D(6,i);
Fz=C.on.Fz(:,i); Fz=max(Fz,1);
if C.case.man==4, delta=C.on.delta(i); delta_d=delta; else, fyf=C.on.Fy(1,i)+C.on.Fy(3,i); delta=deg2rad(D(19,i))/V.isw + V.cs_fy*fyf; delta_d=0; end
alpha=[(Vy+V.lf*r)/Vx-delta; (Vy-V.lr*r)/Vx];
[Csf,~]=v25_tire_unbraked(P.tireF,alpha(1),sum(Fz([1 3])));
[Csr,tsl_r]=v25_tire_unbraked(P.tireR,alpha(2),sum(Fz([2 4])));
u_prev=[delta-delta_d;D(18,i);D(7,i)];
c=struct('zeta',[Vy;r;phi;pp;ey;epsi;Md;u_prev],'kap',zeros(P.M.Np,1), ...
 'Csf',Csf,'Csr',Csr,'tsl_r',tsl_r,'v',Vx,'delta',delta,'Fz',Fz,'Cf',Csf,'Cr',Csr,'offset',[0;0]);
end
