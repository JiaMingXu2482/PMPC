function [t,af,ar,r,ltr,x]=v21_model_s_taylor4(c,P,Tend,dt)
%V21_MODEL_S_TAYLOR4  Inline 5-state secant solver: Taylor-4 mechanical + analytic Md mean.
if nargin<3||isempty(Tend), Tend=P.M.Np*P.M.Ts; end
if nargin<4||isempty(dt), dt=0.02; end
V=P.vehicle; v=max(c.v,.5); tau=max(P.M.tau_d,1e-4); delta=c.delta; Mdcmd=c.zeta(10);
cd=cos(delta); Csf=c.Csf; Csr=c.Csr;
A=[(Csf*cd+Csr)/(V.m*v),(Csf*V.lf*cd-Csr*V.lr)/(V.m*v)-v,0,0; ...
   (V.lf*Csf*cd-V.lr*Csr)/(V.Iz*v),(V.lf^2*Csf*cd+V.lr^2*Csr)/(V.Iz*v),0,0; ...
   0,0,0,1; ...
   V.ms*V.h_S2R*(Csf*cd+Csr)/(V.m*V.Ix*v),V.ms*V.h_S2R*(Csf*V.lf*cd-Csr*V.lr)/(V.m*V.Ix*v), ...
   (V.ms*V.g*V.h_S2R-V.Kt)/V.Ix,0];
B=[-Csf*cd/V.m;-V.lf*Csf*cd/V.Iz;0;-V.ms*V.h_S2R*Csf*cd/(V.m*V.Ix)];
N=ceil(Tend/dt); t=0:dt:N*dt; x=zeros(4,numel(t)); x(:,1)=c.zeta(1:4);
Md=c.zeta(7); md=zeros(1,numel(t)); md(1)=Md; emd=exp(-dt/tau);
for k=2:numel(t)
 Mdnext=emd*Md+(1-emd)*Mdcmd;
 Mdmid=Mdcmd+(Md-Mdcmd)*(1-emd)/(dt/tau);
 f=A*x(:,k-1)+B*delta+[0;0;0;-Mdmid/V.Ix];
 dx=dt*f; term=f;
 for q=2:4, term=A*term; dx=dx+(dt^q/factorial(q))*term; end
 x(:,k)=x(:,k-1)+dx; Md=Mdnext; md(k)=Md;
end
[Hr,Or]=ltr_rows(c,V); ltr=Hr*[x;md]+Or*delta;
af=(x(1,:)+V.lf*x(2,:))/v-delta; ar=(x(1,:)-V.lr*x(2,:))/v; r=x(2,:); x=[x;md];
end
function [Hr,Or]=ltr_rows(c,V)
k=2/(V.m*V.g*V.tf); kg=V.m*V.h_TL-V.ms*V.h_S2R; v=max(c.v,.5); cd=cos(c.delta);
ay=[(c.Csf*cd+c.Csr)/(V.m*v),(c.Csf*V.lf*cd-c.Csr*V.lr)/(V.m*v),0,0];
Hr=k*(kg*[ay 0]+[0 0 V.Kt 0 1]); Or=k*kg*(-c.Csf*cd/V.m);
end
