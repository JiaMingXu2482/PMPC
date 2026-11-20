function [c,aux]=v21_make_c(C,P,i)
%V21_MAKE_C  Fixed v19 operating point: true mu, rear alpha without -delta.
V=P.vehicle; D=C.D;
Vx=max(C.on.Vx(i),1); Vy=C.on.Vy(i); r=C.on.r(i);
phi=D(3,i); pp=D(4,i); ey=D(1,i); epsi=D(2,i); Md=D(6,i);
if C.case.man==4
    delta=C.on.delta(i); delta_d=delta;
else
    fyf=C.on.Fy(1,i)+C.on.Fy(3,i);
    delta=deg2rad(D(19,i))/V.isw + V.cs_fy*fyf;
    delta_d=0;
end
Fz=C.on.Fz(:,i); Fx=C.on.Fx(:,i);
alpha=[(Vy+V.lf*r)/Vx-delta; (Vy-V.lr*r)/Vx];
[Ff,Cf0]=v21_tire_axle(P.tireF,alpha(1),sum(Fz([1 3])),1);
[Fr,Cr0]=v21_tire_axle(P.tireR,alpha(2),sum(Fz([2 4])),1);
Fz=max(Fz,1);
xi=sqrt(max(1-(Fx./(V.mu*Fz)).^2,0));
xf=sum(Fz([1 3]).*xi([1 3]))/sum(Fz([1 3]));
xr=sum(Fz([2 4]).*xi([2 4]))/sum(Fz([2 4]));
[Ff,Cf]=v21_tire_axle(P.tireF,alpha(1),sum(Fz([1 3])),xf);
[Fr,Cr]=v21_tire_axle(P.tireR,alpha(2),sum(Fz([2 4])),xr);
Cf=-max(abs(Cf),0.032*abs(V.CafHat)); Cr=-max(abs(Cr),0.032*abs(V.CarHat));
[~,~,Csf,tsf]=v21_tire_axle(P.tireF,alpha(1),sum(Fz([1 3])),xf);
[~,~,Csr,tsr]=v21_tire_axle(P.tireR,alpha(2),sum(Fz([2 4])),xr);
off=[Ff-Cf*alpha(1); Fr-Cr*alpha(2)];
offPred=off; offPred(1)=off(1)-Cf*delta_d;
u_prev=[delta-delta_d; D(18,i); D(7,i)];
c=struct('zeta',[Vy;r;phi;pp;ey;epsi;Md;u_prev], ...
    'kap',zeros(P.M.Np,1),'offset',offPred,'Cf',Cf,'Cr',Cr, ...
    'Csf',Csf,'Csr',Csr,'v',Vx,'delta',delta, ...
    'tsl_f',tsf,'tsl_r',tsr,'xf',xf,'xr',xr);
aux=struct('alpha',alpha,'xf',xf,'xr',xr,'tsl_f',tsf,'tsl_r',tsr, ...
    'Fyf',Ff,'Fyr',Fr,'Fz_ax',[sum(Fz([1 3]));sum(Fz([2 4]))]);
end
