function c = v19_make_c(C,P,i)
%V19_MAKE_C  prepare_step-equivalent operating point at log sample i.
V=P.vehicle; D=C.D;
Vx=max(C.on.Vx(i),1); Vy=C.on.Vy(i); r=C.on.r(i);
phi=D(3,i); pp=D(4,i); ey=D(1,i); epsi=D(2,i); Md=D(6,i);
if C.case.man==4
    delta=C.on.delta(i); delta_d=delta;      % AFS off, measured steer is driver
else
    fyf=C.on.Fy(1,i)+C.on.Fy(3,i);
    delta=deg2rad(D(19,i))/V.isw + V.cs_fy*fyf;
    delta_d=0;
end
Fz=C.on.Fz(:,i); Fx=C.on.Fx(:,i);
alpha=[(Vy+V.lf*r)/Vx-delta; (Vy-V.lr*r)/Vx];
[Ff,Cf]=tire_ps(P.tireF,alpha(1),sum(Fz([1 3])));
[Fr,Cr]=tire_ps(P.tireR,alpha(2),sum(Fz([2 4])));
Fz=max(Fz,1);
xi=sqrt(max(1-(Fx./(V.mu*Fz)).^2,0));
xf=sum(Fz([1 3]).*xi([1 3]))/sum(Fz([1 3]));
xr=sum(Fz([2 4]).*xi([2 4]))/sum(Fz([2 4]));
Ff=xf*Ff; Fr=xr*Fr;
Cf=-max(abs(xf*Cf),0.032*abs(V.CafHat));
Cr=-max(abs(xr*Cr),0.032*abs(V.CarHat));
off=[Ff-Cf*alpha(1); Fr-Cr*alpha(2)];
offPred=off; offPred(1)=off(1)-Cf*delta_d;
u_prev=[delta-delta_d; D(18,i); D(7,i)];
c=struct('zeta',[Vy;r;phi;pp;ey;epsi;Md;u_prev], ...
    'kap',zeros(P.M.Np,1),'offset',offPred,'Cf',Cf,'Cr',Cr, ...
    'v',Vx,'delta',delta);
end

function [F,C]=tire_ps(T,alpha,Fz)
z=min(max(Fz,T.fzlo),T.fzhi);
C=max(Fz,0)*polyval(T.cq,z); peak=max(max(Fz,0)*polyval(T.mq,z),1);
C=max(C/(1+T.kcs*abs(C)),1);
tt=tan(min(max(alpha,-1.4),1.4));
if abs(tt)>=3*peak/C
    F=-peak*sign(tt); C=0;
else
    F=-C*tt+C^2/(3*peak)*abs(tt)*tt-C^3/(27*peak^2)*tt^3;
    C=(-C+2*C^2/(3*peak)*abs(tt)-C^3/(9*peak^2)*tt^2)*(1+tt^2);
end
end
