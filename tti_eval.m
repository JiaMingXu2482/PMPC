function [TTI,TTI_yaw,TTI_roll,eta,eta_yaw,rho0] = tti_eval(beta,r,phi,p,Vx,delta,mu,s,P,tti_smooth,tti_tau,T_horizon,md_mode) %#codegen
%TTI_EVAL  v26 single-loop 4-state nonlinear Fiala TTI (unified Md=0 open-loop dynamics).
%   tti_smooth=0: discrete first-crossing + linear [0.10, 0.40] eta (default).
%   tti_smooth=1: sub-step linear crossing + exp(-0.5*(TTI/tau)^2).
%   tti_smooth=2: sub-step linear crossing + exp(-(TTI/tau)^2).
%   md_mode=1 (default): Md = 0 (unassisted open-loop instability time, unified with Mz = 0).
%   md_mode=0: legacy frozen Md = s.
DT=0.01; NMAX=100; T_TH=0.40; T_MIN=0.10;
if nargin<12||isempty(T_horizon), T_horizon=1.0; end
if nargin<13||isempty(md_mode), md_mode=1; end
T_horizon=min(max(T_horizon,DT),1.0);
V=P.vehicle; Vx=max(abs(Vx),1.0);
mu=min(max(mu,0.05),1.2);
Fz_f=V.m*V.g*V.lr/V.L; Fz_r=V.m*V.g*V.lf/V.L;
ar_lim=.85*atan(3*mu*Fz_r/max(abs(V.CarHat),1));
r_lim=.85*mu*V.g/Vx;
kap=2/(V.m*V.g*V.tf);
alpha_r0=beta-V.lr*r/Vx;
rho0=max(abs(alpha_r0)/max(ar_lim,1e-9),abs(r)/max(r_lim,1e-9));
d=min(max(delta,-.60),.60);
if md_mode==1
    s_eff=0;
else
    s_eff=s;
end
ay0=lat_accel(beta,r,d,Vx,mu,V,Fz_f,Fz_r);
LTR0=kap*((V.m*V.h_TL-V.ms*V.h_S2R)*ay0+V.Kt*phi+s_eff);
yaw_prev=max(abs(alpha_r0)/max(ar_lim,1e-9),abs(r)/max(r_lim,1e-9));
roll_prev=abs(LTR0)/0.80;
TTI_yaw=T_horizon; TTI_roll=T_horizon;
if yaw_prev>=1, TTI_yaw=0; end
if roll_prev>=1, TTI_roll=0; end
b=beta; rr=r; ph=phi; pp=p;
for k=1:NMAX
    t=k*DT;
    if t>T_horizon+1e-12, break; end
    if TTI_yaw<T_horizon && TTI_roll<T_horizon, break; end
    af=b+V.lf*rr/Vx-d; ar=b-V.lr*rr/Vx;
    Fyf=fiala(af,abs(V.CafHat),mu,Fz_f); Fyr=fiala(ar,abs(V.CarHat),mu,Fz_r);
    ay=(Fyf*cos(d)+Fyr)/V.m;
    p_dot=((V.ms*V.g*V.h_S2R-V.Kt)*ph+V.ms*V.h_S2R*ay-s_eff)/V.Ix;
    ph=ph+DT*pp; pp=pp+DT*p_dot;
    dVy=ay-Vx*rr;
    b=b+DT*(dVy/Vx);
    rr=rr+DT*((V.lf*Fyf*cos(d)-V.lr*Fyr)/V.Iz);
    ar=b-V.lr*rr/Vx;
    yaw_new=max(abs(ar)/max(ar_lim,1e-9),abs(rr)/max(r_lim,1e-9));
    LTR=kap*((V.m*V.h_TL-V.ms*V.h_S2R)*ay+V.Kt*ph+s_eff);
    roll_new=abs(LTR)/0.80;
    if TTI_yaw>=T_horizon && yaw_new>=1
        if tti_smooth==0
            TTI_yaw=t;
        else
            f=(1-yaw_prev)/max(yaw_new-yaw_prev,1e-12);
            TTI_yaw=(k-1+f)*DT;
        end
    end
    if TTI_roll>=T_horizon && roll_new>=1
        if tti_smooth==0
            TTI_roll=t;
        else
            f=(1-roll_prev)/max(roll_new-roll_prev,1e-12);
            TTI_roll=(k-1+f)*DT;
        end
    end
    yaw_prev=yaw_new; roll_prev=roll_new;
end
TTI=min(TTI_yaw,TTI_roll);
if tti_smooth==0
    eta=min(max((T_TH-TTI)/(T_TH-T_MIN),0),1);
    eta_yaw=min(max((T_TH-TTI_yaw)/(T_TH-T_MIN),0),1);
else
    tau=max(tti_tau,1e-3);
    if tti_smooth==1
        eta=exp(-0.5*(TTI/tau)^2); eta_yaw=exp(-0.5*(TTI_yaw/tau)^2);
    else
        eta=exp(-(TTI/tau)^2); eta_yaw=exp(-(TTI_yaw/tau)^2);
    end
end
end
function ay=lat_accel(beta,r,delta,Vx,mu,V,Fz_f,Fz_r)
af=beta+V.lf*r/Vx-delta; ar=beta-V.lr*r/Vx;
Fyf=fiala(af,abs(V.CafHat),mu,Fz_f); Fyr=fiala(ar,abs(V.CarHat),mu,Fz_r);
ay=(Fyf*cos(delta)+Fyr)/V.m;
end
function Fy=fiala(alpha,C,mu,Fz)
a=min(max(alpha,-1.45),1.45); t=tan(a);
C=max(abs(C),1); Fz=max(Fz,1); mu=max(mu,1e-3); tsl=3*mu*Fz/C;
if abs(t)<tsl
    Fy=-C*t+(C^2/(3*mu*Fz))*t*abs(t)-(C^3/(27*(mu*Fz)^2))*t^3;
else
    Fy=-sign(t)*mu*Fz;
end
end
