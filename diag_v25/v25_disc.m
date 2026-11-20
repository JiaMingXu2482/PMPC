function [T,E,rho]=v25_disc(P,v,delta)
c=v25_point_c(P,.08,delta,80/3.6); [T,~,~,E,~,rho]=tti_eval(atan(c.zeta(1)/c.v),c.zeta(2),c.zeta(3),c.zeta(4),c.v,c.delta,P.vehicle.mu,c.zeta(7),P,c,1.0);
end
