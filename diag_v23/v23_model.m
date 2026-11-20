function [t,ay,ar,ltr,x]=v23_model(c,P,Tend)
%V23_MODEL  Secant 5-state free response and force-based lateral acceleration.
if nargin<3||isempty(Tend), Tend=.4; end
[t,~,ar,~,ltr,x]=v21_model_s_expm(c,P,Tend,.02);
af=(x(1,:)+P.vehicle.lf*x(2,:))./max(c.v,.5)-c.delta;
ay=(c.Csf*cos(c.delta)*af + c.Csr*ar)/P.vehicle.m;
end
