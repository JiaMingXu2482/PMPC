function c=v19_point_c(P,beta,delta,Vx)
%V19_POINT_C  Synthetic straight-road operating point for the Step-3 discriminant.
V=P.vehicle; mu=V.mu;
Fz_f=V.m*V.g*V.lr/V.L; Fz_r=V.m*V.g*V.lf/V.L;
Fz=[0.5*Fz_f;0.5*Fz_r;0.5*Fz_f;0.5*Fz_r]; Fx=zeros(4,1);
Vy=Vx*tan(beta);
alpha=[(Vy+V.lf*0)/Vx-delta; (Vy-V.lr*0)/Vx];
[Ff,Cf]=tire_ps(P.tireF,alpha(1),sum(Fz([1 3])));
[Fr,Cr]=tire_ps(P.tireR,alpha(2),sum(Fz([2 4])));
off=[Ff-Cf*alpha(1); Fr-Cr*alpha(2)];
u_prev=[delta;0;0];
c=struct('zeta',[Vy;0;0;0;0;0;0;u_prev], ...
    'kap',zeros(P.M.Np,1),'offset',off,'Cf',Cf,'Cr',Cr,'v',Vx,'delta',delta);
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
