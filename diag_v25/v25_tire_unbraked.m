function [Csec,tsl]=v25_tire_unbraked(T,alpha,Fz)
z=min(max(Fz,T.fzlo),T.fzhi); C=max(Fz,0)*polyval(T.cq,z); peak=max(max(Fz,0)*polyval(T.mq,z),1);
C=max(C/(1+T.kcs*abs(C)),1); t=tan(min(max(alpha,-1.4),1.4));
if abs(t)>=3*peak/C, F=-peak*sign(t); else, F=-C*t+C^2/(3*peak)*abs(t)*t-C^3/(27*peak^2)*t^3; end
if abs(alpha)>1e-9, Csec=F/alpha; else, Csec=-C; end
tsl=3*peak/max(C,1);
end
