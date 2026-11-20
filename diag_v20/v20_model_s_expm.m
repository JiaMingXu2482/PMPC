function [t,af,ar,r,ltr,x]=v20_model_s_expm(c,P,Tend,dt)
%V20_MODEL_S_EXPM  Secant 5-state chassis, 6x6 augmented expm.
if nargin<3||isempty(Tend), Tend=P.M.Np*P.M.Ts; end
if nargin<4||isempty(dt), dt=0.02; end
V=P.vehicle; v=max(c.v,.5); tau=max(P.M.tau_d,1e-4);
A=[(c.Csf+c.Csr)/(V.m*v), (c.Csf*V.lf-c.Csr*V.lr)/(V.m*v),0,0,0; ...
   (V.lf*c.Csf-V.lr*c.Csr)/(V.Iz*v), (V.lf^2*c.Csf+V.lr^2*c.Csr)/(V.Iz*v),0,0,0; ...
   0,0,0,1,0; ...
   V.ms*V.h_S2R*(c.Csf+c.Csr)/(V.m*V.Ix*v), V.ms*V.h_S2R*(c.Csf*V.lf-c.Csr*V.lr)/(V.m*V.Ix*v), ...
   (V.ms*V.g*V.h_S2R-V.Kt)/V.Ix,0,-1/V.Ix; ...
   0,0,0,0,-1/tau];
B=[-c.Csf/V.m,0; -V.lf*c.Csf/V.Iz,0; 0,0; ...
   -V.ms*V.h_S2R*c.Csf/(V.m*V.Ix),0; 0,1/tau];
u=[c.delta;c.zeta(10)]; cvec=B*u;
Aa=[A cvec; zeros(1,6)]; E=expm(Aa*dt);
N=ceil(Tend/dt); t=0:dt:N*dt;
x=zeros(5,numel(t)); x(:,1)=[c.zeta(1:4);c.zeta(7)];
for k=2:numel(t)
    z=E*[x(:,k-1);1]; x(:,k)=z(1:5);
end
[HrS,OrS]=v20_secant_ltr(c,V);
ltr=HrS*x + OrS*c.delta;
af=(x(1,:)+V.lf*x(2,:))/v-c.delta;
ar=(x(1,:)-V.lr*x(2,:))/v;
r=x(2,:);
end
function [Hr,Or]=v20_secant_ltr(c,V)
k=2/(V.m*V.g*V.tf); kg=V.m*V.h_TL-V.ms*V.h_S2R; v=max(c.v,.5);
ay=[(c.Csf+c.Csr)/(V.m*v),(c.Csf*V.lf-c.Csr*V.lr)/(V.m*v),0,0];
Hr=k*(kg*[ay 0]+[0 0 V.Kt 0 1]);
Or=k*kg*(-c.Csf/V.m);
end
