function [t,af,ar,r,ltr,x]=v21_model_s_expm(c,P,Tend,dt)
%V21_MODEL_S_EXPM  Secant 5-state chassis with centripetal -v*r and cos(delta); 6x6 expm.
if nargin<3||isempty(Tend), Tend=P.M.Np*P.M.Ts; end
if nargin<4||isempty(dt), dt=0.02; end
V=P.vehicle; v=max(c.v,.5); tau=max(P.M.tau_d,1e-4); cd=cos(c.delta); Csf=c.Csf; Csr=c.Csr;
A=[(Csf*cd+Csr)/(V.m*v), (Csf*V.lf*cd-Csr*V.lr)/(V.m*v)-v,0,0,0; ...
   (V.lf*Csf*cd-V.lr*Csr)/(V.Iz*v), (V.lf^2*Csf*cd+V.lr^2*Csr)/(V.Iz*v),0,0,0; ...
   0,0,0,1,0; ...
   V.ms*V.h_S2R*(Csf*cd+Csr)/(V.m*V.Ix*v), V.ms*V.h_S2R*(Csf*V.lf*cd-Csr*V.lr)/(V.m*V.Ix*v), ...
   (V.ms*V.g*V.h_S2R-V.Kt)/V.Ix,0,-1/V.Ix; ...
   0,0,0,0,-1/tau];
B=[-Csf*cd/V.m,0; -V.lf*Csf*cd/V.Iz,0; 0,0; ...
   -V.ms*V.h_S2R*Csf*cd/(V.m*V.Ix),0; 0,1/tau];
u=[c.delta;c.zeta(10)]; cvec=B*u; Aa=[A cvec; zeros(1,6)]; E=expm(Aa*dt);
N=ceil(Tend/dt); t=0:dt:N*dt; x=zeros(5,numel(t)); x(:,1)=[c.zeta(1:4);c.zeta(7)];
for k=2:numel(t), z=E*[x(:,k-1);1]; x(:,k)=z(1:5); end
[HrS,OrS]=ltr_rows(c,V); ltr=HrS*x+OrS*c.delta;
af=(x(1,:)+V.lf*x(2,:))/v-c.delta; ar=(x(1,:)-V.lr*x(2,:))/v; r=x(2,:);
end
function [Hr,Or]=ltr_rows(c,V)
k=2/(V.m*V.g*V.tf); kg=V.m*V.h_TL-V.ms*V.h_S2R; v=max(c.v,.5); cd=cos(c.delta);
ay=[(c.Csf*cd+c.Csr)/(V.m*v),(c.Csf*V.lf*cd-c.Csr*V.lr)/(V.m*v),0,0];
Hr=k*(kg*[ay 0]+[0 0 V.Kt 0 1]); Or=k*kg*(-c.Csf*cd/V.m);
end
