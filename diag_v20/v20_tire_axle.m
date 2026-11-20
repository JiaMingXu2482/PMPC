function [Fy,Ctan,Csec,tsl]=v20_tire_axle(T,alpha,Fz_ax,xf)
%V20_TIRE_AXLE  prepare_step tire force + secant/tangent at one axle.
z=min(max(Fz_ax,T.fzlo),T.fzhi);
C=max(Fz_ax,0)*polyval(T.cq,z); peak=max(max(Fz_ax,0)*polyval(T.mq,z),1);
C=max(C/(1+T.kcs*abs(C)),1);
tt=tan(min(max(alpha,-1.4),1.4));
if abs(tt)>=3*peak/C
    F0=-peak*sign(tt); Ctan=0;
else
    F0=-C*tt+C^2/(3*peak)*abs(tt)*tt-C^3/(27*peak^2)*tt^3;
    Ctan=(-C+2*C^2/(3*peak)*abs(tt)-C^3/(9*peak^2)*tt^2)*(1+tt^2);
end
Fy=xf*F0; Ctan=xf*Ctan;
if abs(alpha)>1e-9
    Csec=Fy/alpha;
else
    Csec=xf*(-C);       % exact linear limit at alpha=0
end
xfe=max(xf,0.05);       % threshold-only safety floor: never divide by zero
tsl=3*(xfe*peak)/max(xfe*C,1);
end
