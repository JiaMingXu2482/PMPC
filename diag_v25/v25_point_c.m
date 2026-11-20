function c=v25_point_c(P,beta,delta,Vx)
V=P.vehicle; Fz_f=V.m*V.g*V.lr/V.L; Fz_r=V.m*V.g*V.lf/V.L;
Fz=[.5*Fz_f;.5*Fz_r;.5*Fz_f;.5*Fz_r]; Vy=Vx*tan(beta);
alpha=[Vy/Vx-delta;Vy/Vx];
[Csf,~]=v25_tire_unbraked(P.tireF,alpha(1),sum(Fz([1 3])));
[Csr,tsl_r]=v25_tire_unbraked(P.tireR,alpha(2),sum(Fz([2 4])));
u=[delta;0;0];
c=struct('zeta',[Vy;0;0;0;0;0;0;u],'kap',zeros(P.M.Np,1),'Csf',Csf,'Csr',Csr,'tsl_r',tsl_r,'v',Vx,'delta',delta,'Fz',Fz,'Cf',Csf,'Cr',Csr,'offset',[0;0]);
end
