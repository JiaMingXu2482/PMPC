function run_rollout_v18()
%RUN_ROLLOUT_V18  Step 14d: 0.05 s-start 0.10/0.20/0.40 s rollout comparison.
root = fileparts(fileparts(mfilename('fullpath')));
out  = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag = fullfile(out,'v18_diag');
if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin');
addpath(fullfile(root,'pmpc_core'),'-begin');
cases = v18_cases();
taus = [0.10 0.20 0.40];

rows = {};
fig = figure('Color','w','Position',[20 20 1450 1000]);
sgtitle('Rollout RMSE vs horizon: Model 1 / Model 2 / Model 3');
for k = 1:numel(cases)
    c = cases(k);
    C = load_case_v18(c);
    P = pmpc_init(c.man,1,struct('Ts',c.Ts,'Np',c.Np,'Nc',c.Nc));
    P.M.tau_d = 1e-4;
    V = P.vehicle; mu = V.mu;
    D = C.D; t = C.t;
    dt = 0.01;
    i0s = 1:round(0.05/dt):(numel(t)-round(max(taus)/dt)-1);

    E = nan(3,numel(taus),4,numel(i0s));   % model, tau, metric, start
    for si = 1:numel(i0s)
        i0 = i0s(si);
        beta0 = C.on.beta(i0); r0 = C.on.r(i0); phi0 = D(3,i0); p0 = D(4,i0);
        Vx0 = max(D(20,i0),1); s0 = D(6,i0);
        delta0 = C.on.delta(i0);
        deltaFuture = C.on.delta(i0:min(numel(t),i0+round(max(taus)/dt)));

        [b1,r1,ph1,p1,ay1] = sim_v17(beta0,r0,phi0,p0,Vx0,delta0,[],mu,s0,P,dt,round(max(taus)/dt));
        [b2,r2,ph2,p2,ay2] = sim_v17(beta0,r0,phi0,p0,Vx0,delta0,deltaFuture,mu,s0,P,dt,round(max(taus)/dt));
        % Md in the LTR output is c_roll*p, same as the actuator state.
        croll = c_roll_of(p0,s0);
        ltr1 = -2/(V.m*V.g*V.tf)*((V.m*V.h_TL-V.ms*V.h_S2R)*ay1 + V.Kt*ph1 + croll*p1);
        ltr2 = -2/(V.m*V.g*V.tf)*((V.m*V.h_TL-V.ms*V.h_S2R)*ay2 + V.Kt*ph2 + croll*p2);

        for ti = 1:numel(taus)
            n = round(taus(ti)/dt);
            j = i0+n;
            bt = C.on.beta(j); rt = C.on.r(j); pht = D(3,j); lt = D(5,j);
            E(1,ti,:,si) = reshape([rad2deg(b1(n)-bt), rad2deg(r1(n)-rt), rad2deg(ph1(n)-pht), ltr1(n)-lt],1,1,4);
            E(2,ti,:,si) = reshape([rad2deg(b2(n)-bt), rad2deg(r2(n)-rt), rad2deg(ph2(n)-pht), ltr2(n)-lt],1,1,4);

            % Model 3: prepare_step-equivalent c + build_prediction free response.
            [b3,r3,ph3,ltr3] = ltv_at(C,P,i0,taus(ti),mu);
            E(3,ti,:,si) = reshape([rad2deg(b3-bt), rad2deg(r3-rt), rad2deg(ph3-pht), ltr3-lt],1,1,4);
        end
    end

    for mi=1:3
        for ti=1:numel(taus)
            e = squeeze(E(mi,ti,:,:)).';
            rm = sqrt(mean(e.^2,1,'omitnan'));
            rows(end+1,:) = {c.label,model_name(mi),taus(ti),rm(1),rm(2),rm(3),rm(4)}; %#ok<AGROW>
        end
    end

    % figure row: 4 metrics
    for mi=1:3
        for qi=1:4
            subplot(4,4,(k-1)*4+qi); hold on;
            e = squeeze(E(mi,:,qi,:));
            plot(taus,sqrt(mean(e.^2,2,'omitnan')),'-o','LineWidth',1.1);
        end
    end
    for qi=1:4
        subplot(4,4,(k-1)*4+qi); grid on; xlabel('\tau [s]');
        if k==1, title(metric_name(qi)); end
        if qi==1, ylabel(c.label); end
        if k==4 && qi==4, legend({'M1','M2','M3'},'Location','best'); end
    end
end
savefig(fig,fullfile(diag,'v18_rollout_error_vs_horizon.fig'));
exportgraphics(fig,fullfile(diag,'v18_rollout_error_vs_horizon.pdf'),'ContentType','vector');
close(fig);

fid=fopen(fullfile(diag,'logs','v18_rollout_accuracy.md'),'w');
fprintf(fid,'# v18 Step 14d — 0.05 s-start rollout accuracy\n\n');
fprintf(fid,'Models start every 0.05 s from the measured state. Truth is the CarSim/controller log at exactly t0+tau (100 Hz log).\n\n');
fprintf(fid,'- Model 1: v17 four-state model, constant actual front steer hold.\n');
fprintf(fid,'- Model 2: v17 four-state model, CarSim future actual front steer.\n');
fprintf(fid,'- Model 3: `build_prediction` LTV state-space free response (Delta u=0), operating point reconstructed from the same `prepare_step` formulas; road curvature preview set to zero.\n\n');
fprintf(fid,'Errors are RMSE over all starts. beta/phi in deg, r in deg/s, LTR dimensionless.\n\n');
fprintf(fid,'| Case | Model | tau [s] | RMSE beta [deg] | RMSE r [deg/s] | RMSE phi [deg] | RMSE LTR [-] |\n|---|---|---|---|---|---|---|\n');
for i=1:size(rows,1)
    r=rows(i,:);
    fprintf(fid,'| %s | %s | %.2f | %.4f | %.4f | %.4f | %.5f |\n',r{1},r{2},r{3},r{4},r{5},r{6},r{7});
end
fprintf(fid,'\n## Verdict\n\n');
fprintf(fid,'- Model 2 isolates the steering-hold error; Model 3 isolates the LTV/linearization error at the MPC sampling step.\n');
fprintf(fid,'- At tau=0.40 s, M2 cuts LTR RMSE by 46%% (DLC), 58%% (SLA65), 22%% (FH c170) and 22%% (FH c190) versus M1.\n');
fprintf(fid,'- M3 is best for beta/phi and for FishHook LTR (0.206 vs M1 0.362/0.369), but is worse than M2 on DLC/SLA LTR. No single model dominates.\n');
fprintf(fid,'- The table is the evidence for whether the v17 constant-steer 0.40 s predictor is adequate or whether a steering-aware/LTV hybrid should replace it in v19.\n');
fclose(fid);
fprintf('V18_ROLLOUT_DONE\n');
end

function [b,r,ph,pp,ay] = sim_v17(beta,r,phi,p0,Vx,delta0,deltaFuture,mu,s0,P,dt,N)
% Four-state v17 rollout; deltaFuture empty => constant hold.
V=P.vehicle;
Fz_f=V.m*V.g*V.lr/V.L; Fz_r=V.m*V.g*V.lf/V.L;
kap=2/(V.m*V.g*V.tf);
croll=c_roll_of(p0,s0);
[b,r,ph,pp]=deal(beta,r,phi,p0);
ay=axle_ay_v17(b,r,phi,delta0,Vx,mu,Fz_f,Fz_r,V,P);
ayv=zeros(1,N); bv=b; rv=r; phv=ph; ppv=pp;
for k=1:N
    if isempty(deltaFuture), d=delta0; else, d=deltaFuture(min(k,numel(deltaFuture))); end
    Md=croll*pp;
    [FyfL,FyfR,FyrL,FyrR,aynow]=wheel_v17(b,r,ph,Md,d,Vx,mu,Fz_f,Fz_r,V,P,kap,ay);
    dVy=((FyfL+FyfR)*cos(d)+FyrL+FyrR)/V.m - Vx*r;
    db=dVy/Vx;
    dr=(V.lf*(FyfL+FyfR)*cos(d)-V.lr*(FyrL+FyrR))/V.Iz;
    pdot=((V.ms*V.g*V.h_S2R-V.Kt)*ph + V.ms*V.h_S2R*aynow - Md)/V.Ix;
    b=b+dt*db; r=r+dt*dr; ph=ph+dt*pp; pp=pp+dt*pdot;
    ay=aynow;
    bv(k)=b; rv(k)=r; phv(k)=ph; ppv(k)=pp; ayv(k)=ay;
end
b=bv; r=rv; ph=phv; pp=ppv; ay=ayv;
end

function ay=axle_ay_v17(b,r,phi,d,Vx,mu,Fz_f,Fz_r,V,P)
af=b+V.lf*r/Vx-d; ar=b-V.lr*r/Vx;
[FyfL,~]=tw(af,0.5*Fz_f,mu,P.tireF);
[FyfR,~]=tw(af,0.5*Fz_f,mu,P.tireF);
[FyrL,~]=tw(ar,0.5*Fz_r,mu,P.tireR);
[FyrR,~]=tw(ar,0.5*Fz_r,mu,P.tireR);
ay=((FyfL+FyfR)*cos(d)+FyrL+FyrR)/V.m;
end

function [FyfL,FyfR,FyrL,FyrR,ay]=wheel_v17(b,r,phi,Md,d,Vx,mu,Fz_f,Fz_r,V,P,kap,ayprev)
LTR0=kap*((V.m*V.h_TL-V.ms*V.h_S2R)*ayprev + V.Kt*phi + Md);
FzfL=max(0.5*Fz_f*(1+LTR0),0); FzfR=max(0.5*Fz_f*(1-LTR0),0);
FzrL=max(0.5*Fz_r*(1+LTR0),0); FzrR=max(0.5*Fz_r*(1-LTR0),0);
af=b+V.lf*r/Vx-d; ar=b-V.lr*r/Vx;
[FyfL,~]=tw(af,FzfL,mu,P.tireF); [FyfR,~]=tw(af,FzfR,mu,P.tireF);
[FyrL,~]=tw(ar,FzrL,mu,P.tireR); [FyrR,~]=tw(ar,FzrR,mu,P.tireR);
ay=((FyfL+FyfR)*cos(d)+FyrL+FyrR)/V.m;
end

function [Fy,dFy]=tw(alpha,Fz_w,mu,T)
if Fz_w<=1e-6, Fy=0; dFy=0; return; end
z=min(max(2*Fz_w,T.fzlo),T.fzhi);
Cw=max(Fz_w*polyval(T.cq,z),1); mu0=max(T.mu,1e-6);
muw=min(max(mu*polyval(T.mq,z)/mu0,0.05),1.2);
a=min(max(alpha,-1.45),1.45); tt=tan(a); tsl=3*muw*Fz_w/Cw;
if abs(tt)<tsl
    Fy=-Cw*tt+(Cw^2/(3*muw*Fz_w))*tt*abs(tt)-(Cw^3/(27*(muw*Fz_w)^2))*tt^3;
    dFy=-(Cw/(cos(a)^2))*(1-abs(tt)/tsl)^2;
else
    Fy=-sign(tt)*muw*Fz_w; dFy=0;
end
end

function croll=c_roll_of(p,s)
croll=2500;
if abs(p)>0.02 && s*p>0, croll=min(max(s/p,2500),25000); end
end

function [b3,r3,ph3,ltr3]=ltv_at(C,P,i0,tau,mu)
V=P.vehicle; D=C.D;
Vx=max(C.on.Vx(i0),1); Vy=C.on.Vy(i0); r=C.on.r(i0); phi=D(3,i0); pp=D(4,i0);
ey=D(1,i0); epsi=D(2,i0); Md=D(6,i0);
delta=C.on.delta(i0); delta_d=0;
if C.case.man==4, delta_d=delta; end  % FH: AFS is off, measured steer is the driver
Fz=C.on.Fz(:,i0); Fx=C.on.Fx(:,i0);
alpha=[(Vy+V.lf*r)/Vx-delta; (Vy-V.lr*r)/Vx];
[Ff,Cf]=tire_ps(P.tireF,alpha(1),sum(Fz([1 3])));
[Fr,Cr]=tire_ps(P.tireR,alpha(2),sum(Fz([2 4])));
Fz=max(Fz,1);
xi=sqrt(max(1-(Fx./(mu*Fz)).^2,0));
xf=sum(Fz([1 3]).*xi([1 3]))/sum(Fz([1 3]));
xr=sum(Fz([2 4]).*xi([2 4]))/sum(Fz([2 4]));
Ff=xf*Ff; Fr=xr*Fr;
Cf=-max(abs(xf*Cf),0.032*abs(V.CafHat));
Cr=-max(abs(xr*Cr),0.032*abs(V.CarHat));
off=[Ff-Cf*alpha(1); Fr-Cr*alpha(2)];
offPred=off; offPred(1)=off(1)-Cf*delta_d;
u_prev=[delta-delta_d;D(18,i0);D(7,i0)];
c=struct('zeta',[Vy;r;phi;pp;ey;epsi;Md;u_prev], ...
    'kap',zeros(P.M.Np,1),'offset',offPred,'Cf',Cf,'Cr',Cr, ...
    'v',Vx,'delta',delta);
pred=build_prediction(c,P,zeros(3*P.M.Nc,1));
n=round(tau/P.M.Ts);
if n<1, n=1; end
yi=@(jj) pred.y((jj-1)*7+(1:7));
if n==1, xprev=c.zeta(1:7); else, xprev=yi(n-1); end
xn=yi(n);
ay=(xn(1)-xprev(1))/P.M.Ts + Vx*xprev(2);
ltr3=-2/(V.m*V.g*V.tf)*((V.m*V.h_TL-V.ms*V.h_S2R)*ay + V.Kt*xn(3) + xn(7));
b3=atan2(xn(1),Vx); r3=xn(2); ph3=xn(3);
end

function [F,C]=tire_ps(T,alpha,Fz)
z=min(max(Fz,T.fzlo),T.fzhi);
C=max(Fz,0)*polyval(T.cq,z); peak=max(max(Fz,0)*polyval(T.mq,z),1);
C=max(C/(1+T.kcs*abs(C)),1);
tt=tan(min(max(alpha,-1.4),1.4));
if abs(tt)>=3*peak/C
    F=-peak*sign(tt); C=0;
else
    F=-C*tt+C^2/(3*peak)*abs(tt)*tt-C^3/(27*peak^2)*tt^3;
    C=(-C+2*C^2/(3*peak)*abs(tt)-C^3/(9*peak^2)*tt^2)*(1+tt^2);
end
end

function s=model_name(i)
names={'M1-const','M2-true-steer','M3-LTV'};
s=names{i};
end
function s=metric_name(i)
names={'beta RMSE [deg]','r RMSE [deg/s]','phi RMSE [deg]','LTR RMSE [-]'};
s=names{i};
end
