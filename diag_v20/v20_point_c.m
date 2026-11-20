function c=v20_point_c(P,beta,delta,Vx)
V=P.vehicle; Fz_f=V.m*V.g*V.lr/V.L; Fz_r=V.m*V.g*V.lf/V.L;
Fz=[0.5*Fz_f;0.5*Fz_r;0.5*Fz_f;0.5*Fz_r]; Vy=Vx*tan(beta);
alpha=[(Vy)/Vx-delta; (Vy)/Vx];
[Ff,Cf]=v20_tire_axle(P.tireF,alpha(1),sum(Fz([1 3])),1);
[Fr,Cr]=v20_tire_axle(P.tireR,alpha(2),sum(Fz([2 4])),1);
[~,~,Csf,tsf]=v20_tire_axle(P.tireF,alpha(1),sum(Fz([1 3])),1);
[~,~,Csr,tsr]=v20_tire_axle(P.tireR,alpha(2),sum(Fz([2 4])),1);
off=[Ff-Cf*alpha(1);Fr-Cr*alpha(2)]; u_prev=[delta;0;0];
c=struct('zeta',[Vy;0;0;0;0;0;0;u_prev],'kap',zeros(P.M.Np,1), ...
 'offset',off,'Cf',Cf,'Cr',Cr,'Csf',Csf,'Csr',Csr,'v',Vx,'delta',delta, ...
 'tsl_f',tsf,'tsl_r',tsr,'xf',1,'xr',1);
end
