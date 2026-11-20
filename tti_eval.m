function [TTI,TTI_yaw,TTI_roll,eta,eta_yaw,rho0] = tti_eval(beta,r,phi,p,Vx,delta,mu,s,P,c,T_horizon) %#codegen
%TTI_EVAL  v25 unbraked secant TTI: parallelogram yaw envelope + roll LTR.
%   Yaw: |r|>=0.85*mu*g/Vx OR |alpha_r|>=0.85*atan(tsl_r); roll: |LTR|>=0.80.
%   6x6 expm, dt=0.02 s; online T_horizon=0.40 s, offline up to 1.0 s.
%   eta uses T_th=0.40, T_min=0.10; rho0 is the current static envelope ratio.
DT=0.02; NMAX=50; T_TH=0.40; T_MIN=0.10; LTR_LIM=0.80; KR=.85; KAP_R=.85;
if nargin<11||isempty(T_horizon), T_horizon=T_TH; end
T_horizon=min(max(T_horizon,T_TH),1.0); NSTEP=ceil(T_horizon/DT);
V=P.vehicle; Vx=max(abs(Vx),1.0); mu=min(max(mu,0.05),1.2);
delta_t=c.delta; Csf=c.Csf; Csr=c.Csr; cd=cos(delta_t); tau=max(P.M.tau_d,1e-4);
A=[(Csf*cd+Csr)/(V.m*Vx),(Csf*V.lf*cd-Csr*V.lr)/(V.m*Vx)-Vx,0,0,0; ...
   (V.lf*Csf*cd-V.lr*Csr)/(V.Iz*Vx),(V.lf^2*Csf*cd+V.lr^2*Csr)/(V.Iz*Vx),0,0,0; ...
   0,0,0,1,0; ...
   V.ms*V.h_S2R*(Csf*cd+Csr)/(V.m*V.Ix*Vx),V.ms*V.h_S2R*(Csf*V.lf*cd-Csr*V.lr)/(V.m*V.Ix*Vx), ...
   (V.ms*V.g*V.h_S2R-V.Kt)/V.Ix,0,-1/V.Ix; ...
   0,0,0,0,-1/tau];
B=[-Csf*cd/V.m,0;-V.lf*Csf*cd/V.Iz,0;0,0; ...
   -V.ms*V.h_S2R*Csf*cd/(V.m*V.Ix),0;0,1/tau];
u=[delta_t;c.zeta(10)]; E=expm([A,B*u;zeros(1,6)]*DT);
x=[Vx*tan(beta);r;phi;p;s];
k_ltr=2/(V.m*V.g*V.tf); kg=V.m*V.h_TL-V.ms*V.h_S2R;
ayc=[(Csf*cd+Csr)/(V.m*Vx),(Csf*V.lf*cd-Csr*V.lr)/(V.m*Vx),0,0];
Hr=k_ltr*(kg*[ayc 0]+[0 0 V.Kt 0 1]); Or=k_ltr*kg*(-Csf*cd/V.m);
rlim=.85*mu*V.g/Vx; arlim=KR*atan(c.tsl_r);
Fz=max(c.Fz(:),1); LTRm=(Fz(1)+Fz(2)-Fz(3)-Fz(4))/sum(Fz);
af=(x(1)+V.lf*x(2))/Vx-delta_t; ar=(x(1)-V.lr*x(2))/Vx;
ltr=Hr*x+Or*delta_t;
rho0=max(max(abs(r)/max(rlim,1e-9),abs(ar)/max(arlim,1e-9)),abs(LTRm)/LTR_LIM);
TTI_yaw=T_TH; TTI_roll=T_TH; rp=abs(r); ap=abs(ar); lp=abs(ltr);
if rp>=rlim || ap>=arlim, TTI_yaw=0; end
if lp>=LTR_LIM, TTI_roll=0; end
for k=1:NMAX
    if k>NSTEP && TTI_yaw<T_TH && TTI_roll<T_TH, break; end
    if k>NSTEP, break; end
    if TTI_yaw<T_TH && TTI_roll<T_TH, break; end
    z=E*[x;1]; x=z(1:5); t=k*DT;
    ltr=Hr*x+Or*delta_t; ar=(x(1)-V.lr*x(2))/Vx; rv=abs(x(2)); av=abs(ar); lv=abs(ltr);
    if TTI_yaw>=T_TH
        ty=T_TH;
        if rp<rlim && rv>=rlim, ty=min(ty,t-DT*(rv-rlim)/max(rv-rp,1e-12)); end
        if ap<arlim && av>=arlim, ty=min(ty,t-DT*(av-arlim)/max(av-ap,1e-12)); end
        if ty<T_TH, TTI_yaw=ty; end
    end
    if TTI_roll>=T_TH && lp<LTR_LIM && lv>=LTR_LIM
        TTI_roll=t-DT*(lv-LTR_LIM)/max(lv-lp,1e-12);
    end
    rp=rv; ap=av; lp=lv;
end
TTI=min(TTI_yaw,TTI_roll);
eta=min(max((T_TH-TTI)/(T_TH-T_MIN),0),1);
eta_yaw=min(max((T_TH-TTI_yaw)/(T_TH-T_MIN),0),1);
end
