function test_v17()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root); addpath(fullfile(root,'pmpc_core'),'-begin');
w=which('pmpc_step'); expect=fullfile(root,'pmpc_core','pmpc_step.m');
assert(strcmpi(w,expect),'PATH_ASSERT_FAIL pmpc_step=%s',w);
P=pmpc_init(4,1,struct('Ts',0.05,'Np',12,'Nc',6));
V=P.vehicle; mu=0.9; Vx=80/3.6; H=1.0;

% Normal driving: no event within 1 s.
[T0,Ty0,Tr0,e0]=tti_eval(0.01,0,0,0,Vx,0.01,mu,0,P,H);
fprintf('V17_NORMAL T=%.2f Ty=%.2f Tr=%.2f eta=%.2f\n',T0,Ty0,Tr0,e0);
assert(abs(T0-H)<1e-9 && e0==0,'NORMAL_EVENT');

% Event 3: physical inner-wheel lift via high roll state.
[T3,Ty3,Tr3,e3]=tti_eval(0.03,0.02,0.20,0,0.9*Vx,0.08,mu,0,P,H);
fprintf('V17_ROLL T=%.2f Ty=%.2f Tr=%.2f eta=%.2f\n',T3,Ty3,Tr3,e3);
assert(Tr3<H && Ty3>=H-1e-9,'ROLL_EVENT_CHANNEL');

% Yaw event (stability/controllability): high sideslip with steering.
[Tyaw,Tyy,Try,eyaw]=tti_eval(0.08,0,0,0,Vx,0.10,mu,0,P,H);
fprintf('V17_YAW T=%.2f Tyaw=%.2f Tr=%.2f eta=%.2f\n',Tyaw,Tyy,Try,eyaw);
assert(Tyaw<0.5 && eyaw>=0.5,'YAW_EVENT');

% Controllability event: extreme front steering saturates the front axle.
[Tc,Tyc,~,ec]=tti_eval(0.0,0,0,0,Vx,0.50,mu,0,P,H);
fprintf('V17_CTRL T=%.2f Ty=%.2f eta=%.2f\n',Tc,Tyc,ec);
assert(Tyc<0.5 && ec>=0.5,'CTRL_EVENT');

% Event-1 math check on synthetic low-front/high-rear stiffness.
Cf=1.00*abs(V.CafHat); Cr=0.20*abs(V.CarHat);
ok=local_yaw_stable(Cf,Cr,V,Vx);
fprintf('V17_EVENT1_MATH stable=%d Cf=%.1f Cr=%.1f\n',ok,Cf,Cr);
assert(~ok,'EVENT1_MATH_NOT_TRIGGERED');

% C6 polarity: stable beta=0/LTR=0 -> f4=.1,f5=1,f6=1;
% unstable/high LTR -> f4=1,f5=.1,f6=.1.
fl=0.1;
[f4s,f5s,f6s]=c6_factors(0.0,0.0,mu,fl);
[f4u,f5u,f6u]=c6_factors(0.75,0.95,mu,fl);
fprintf('V17_C6 stable=[%.2f %.2f %.2f] unstable=[%.2f %.2f %.2f]\n', ...
    f4s,f5s,f6s,f4u,f5u,f6u);
assert(abs(f4s-0.1)<1e-9 && abs(f5s-1)<1e-9 && abs(f6s-1)<1e-9,'C6_STABLE_POLARITY');
assert(abs(f4u-1)<1e-6 && abs(f5u-0.1)<1e-9 && abs(f6u-0.1)<1e-9,'C6_UNSTABLE_POLARITY');

% Real-time benchmark: 40-step worst-case (no early event), 10,000 calls.
N=10000; tt=zeros(N,1);
for i=1:N
    tic; tti_eval(0.01,0,0,0,Vx,0.01,mu,0,P,0.40); tt(i)=toc;
end
tt=tt*1e6;
fprintf('V17_BENCH us mean=%.1f p99=%.1f max=%.1f\n',mean(tt),prctile(tt,99),max(tt));
assert(mean(tt)<1000,'BENCH_TOO_SLOW');
fprintf('V17_UNIT_PASS\n');
end

function [f4,f5,f6]=c6_factors(beta,ltr,mu,fl)
bB=0.7426*mu-0.0002; Sb=0.8*max(bB,1e-6);
Si=abs(beta);
if Si<=Sb, kap=1-Si/max(Sb,1e-6); else, kap=(Sb-Si)/max(bB-Sb,1e-6); end
kap=min(max(kap,-2),1);
gam=1/(1+exp(-15*(kap+0.5)));
zet=double(abs(ltr)>0.65);
f4=max(1-gam,fl); f5=max(gam,fl); f6=max(1-zet,fl);
end

function ok=local_yaw_stable(Cf,Cr,V,Vx)
J11=-(Cf+Cr)/(V.m*Vx);
J12=(V.lr*Cr-V.lf*Cf)/(V.m*Vx^2)-1;
J21=(V.lr*Cr-V.lf*Cf)/V.Iz;
J22=-(V.lf^2*Cf+V.lr^2*Cr)/(V.Iz*Vx);
ok=((J11*J22-J12*J21)>0)&&((J11+J22)<0);
end
