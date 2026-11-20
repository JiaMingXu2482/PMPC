function [t,af,ar,r,ltr,x]=v19_grid2(c,P,Tend,dt)
%V19_GRID2  Same continuous matrices, explicit ZOH at dt (no DYC, kap=0).
if nargin<3||isempty(Tend), Tend=P.M.Np*P.M.Ts; end
if nargin<4||isempty(dt), dt=0.02; end
[A,B,D]=v19_cont(c,P);
Ad=expm(A*dt); Bd=expm([A,B;zeros(3,10)]*dt); Bd=Bd(1:7,8:10);
Dd=expm([A,D;zeros(3,10)]*dt); Dd=Dd(1:7,8:10);
u=[c.zeta(8);0;c.zeta(10)]; dist=[0;c.offset];
N=ceil(Tend/dt); t=0:dt:N*dt;
x=zeros(7,numel(t)); x(:,1)=c.zeta(1:7);
for k=2:numel(t)
    x(:,k)=Ad*x(:,k-1)+Bd*u+Dd*dist;
end
[Hr,Or,off]=v19_ltr(c,P.vehicle);
ltr=Hr(1,:)*x + Or*u + off;
af=(x(1,:)+P.vehicle.lf*x(2,:))./max(c.v,0.5)-c.delta;
ar=(x(1,:)-P.vehicle.lr*x(2,:))./max(c.v,0.5)-c.delta;
r=x(2,:);
end
