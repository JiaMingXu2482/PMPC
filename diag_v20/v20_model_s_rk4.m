function [t,af,ar,r,ltr,x]=v20_model_s_rk4(c,P,Tend,dt)
%V20_MODEL_S_RK4  RK4 on 4 mechanical states; Md updated analytically.
if nargin<3||isempty(Tend), Tend=P.M.Np*P.M.Ts; end
if nargin<4||isempty(dt), dt=0.02; end
V=P.vehicle; v=max(c.v,.5); tau=max(P.M.tau_d,1e-4); delta=c.delta; Mdcmd=c.zeta(10);
N=ceil(Tend/dt); t=0:dt:N*dt; x=zeros(4,numel(t)); x(:,1)=c.zeta(1:4);
Md=c.zeta(7); md=zeros(1,numel(t)); md(1)=Md;
for k=2:numel(t)
    Mdnext=exp(-dt/tau)*Md+(1-exp(-dt/tau))*Mdcmd;
    y=x(:,k-1);
    k1=f4(y,Mdnext,delta,c,V); k2=f4(y+0.5*dt*k1,Mdnext,delta,c,V);
    k3=f4(y+0.5*dt*k2,Mdnext,delta,c,V); k4=f4(y+dt*k3,Mdnext,delta,c,V);
    x(:,k)=y+(dt/6)*(k1+2*k2+2*k3+k4); Md=Mdnext; md(k)=Md;
end
[Hr,Or]=ltr_rows(c,V);
ltr=Hr*[x;md] + Or*delta;
af=(x(1,:)+V.lf*x(2,:))/v-delta; ar=(x(1,:)-V.lr*x(2,:))/v; r=x(2,:);
x=[x;md];
end
function dx=f4(x,Md,delta,c,V)
v=max(c.v,.5);
af=(x(1)+V.lf*x(2))/v-delta; ar=(x(1)-V.lr*x(2))/v;
Fyf=c.Csf*af; Fyr=c.Csr*ar;
dx=[(Fyf+Fyr)/V.m - v*x(2); ...
    (V.lf*Fyf-V.lr*Fyr)/V.Iz; ...
    x(4); ...
    ((V.ms*V.g*V.h_S2R-V.Kt)*x(3)+V.ms*V.h_S2R*(Fyf+Fyr)/V.m-Md)/V.Ix];
end
function [Hr,Or]=ltr_rows(c,V)
k=2/(V.m*V.g*V.tf); kg=V.m*V.h_TL-V.ms*V.h_S2R; v=max(c.v,.5);
ay=[(c.Csf+c.Csr)/(V.m*v),(c.Csf*V.lf-c.Csr*V.lr)/(V.m*v),0,0];
Hr=k*(kg*[ay 0]+[0 0 V.Kt 0 1]); Or=k*kg*(-c.Csf/V.m);
end
