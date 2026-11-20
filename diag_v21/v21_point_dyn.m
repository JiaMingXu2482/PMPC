function c=v21_point_dyn(P,Vy,r,phi,p,delta,Md,Mdcmd,Vx)
V=P.vehicle; Fz_f=V.m*V.g*V.lr/V.L; Fz_r=V.m*V.g*V.lf/V.L;
Fz=[0.5*Fz_f;0.5*Fz_r;0.5*Fz_f;0.5*Fz_r];
alpha=[(Vy+V.lf*r)/Vx-delta;(Vy-V.lr*r)/Vx];
[Ff,Cf]=v21_tire_axle(P.tireF,alpha(1),sum(Fz([1 3])),1);
[Fr,Cr]=v21_tire_axle(P.tireR,alpha(2),sum(Fz([2 4])),1);
[~,~,Csf,tsf]=v21_tire_axle(P.tireF,alpha(1),sum(Fz([1 3])),1);
[~,~,Csr,tsr]=v21_tire_axle(P.tireR,alpha(2),sum(Fz([2 4])),1);
off=[Ff-Cf*alpha(1);Fr-Cr*alpha(2)]; u=[delta;0;Mdcmd];
c=struct('zeta',[Vy;r;phi;p;0;0;Md;u],'kap',zeros(P.M.Np,1), ...
 'offset',off,'Cf',Cf,'Cr',Cr,'Csf',Csf,'Csr',Csr,'v',Vx,'delta',delta, ...
 'tsl_f',tsf,'tsl_r',tsr,'xf',1,'xr',1);
end
