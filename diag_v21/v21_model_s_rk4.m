function [t,af,ar,r,ltr,x]=v21_model_s_rk4(c,P,Tend,dt)
%V21_MODEL_S_RK4  RK4 on 4 mechanical states; Md integrated analytically (mean forcing).
if nargin<3||isempty(Tend), Tend=P.M.Np*P.M.Ts; end
if nargin<4||isempty(dt), dt=0.02; end
V=P.vehicle; v=max(c.v,.5); tau=max(P.M.tau_d,1e-4); delta=c.delta; Mdcmd=c.zeta(10);
N=ceil(Tend/dt); t=0:dt:N*dt; x=zeros(4,numel(t)); x(:,1)=c.zeta(1:4);
Md=c.zeta(7); md=zeros(1,numel(t)); md(1)=Md; emd=exp(-dt/tau);
for k=2:numel(t)
 Mdnext=emd*Md+(1-emd)*Mdcmd;
 Mdmid=Mdcmd+(Md-Mdcmd)*(1-emd)/(dt/tau);
 y=x(:,k-1);
 k1=f4(y,Mdmid,delta,c,V); k2=f4(y+0.5*dt*k1,Mdmid,delta,c,V);
 k3=f4(y+0.5*dt*k2,Mdmid,delta,c,V); k4=f4(y+dt*k3,Mdmid,delta,c,V);
 x(:,k)=y+(dt/6)*(k1+2*k2+2*k3+k4); Md=Mdnext; md(k)=Md;
end
[Hr,Or]=ltr_rows(c,V); ltr=Hr*[x;md]+Or*delta;
af=(x(1,:)+V.lf*x(2,:))/v-delta; ar=(x(1,:)-V.lr*x(2,:))/v; r=x(2,:); x=[x;md];
end
function dx=f4(x,Md,delta,c,V)
v=max(c.v,.5); cd=cos(delta);
af=(x(1)+V.lf*x(2))/v-delta; ar=(x(1)-V.lr*x(2))/v;
Fyf=c.Csf*af; Fyr=c.Csr*ar; Fy=Fyf*cd+Fyr;
dx=[Fy/V.m-v*x(2); (V.lf*Fyf*cd-V.lr*Fyr)/V.Iz; x(4); ...
    ((V.ms*V.g*V.h_S2R-V.Kt)*x(3)+V.ms*V.h_S2R*Fy/V.m-Md)/V.Ix];
end
function [Hr,Or]=ltr_rows(c,V)
k=2/(V.m*V.g*V.tf); kg=V.m*V.h_TL-V.ms*V.h_S2R; v=max(c.v,.5); cd=cos(c.delta);
ay=[(c.Csf*cd+c.Csr)/(V.m*v),(c.Csf*V.lf*cd-c.Csr*V.lr)/(V.m*v),0,0];
Hr=k*(kg*[ay 0]+[0 0 V.Kt 0 1]); Or=k*kg*(-c.Csf*cd/V.m);
end
