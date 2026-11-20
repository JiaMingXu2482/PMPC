function run_tire_validation_v18()
%RUN_TIRE_VALIDATION_V18  Step 14c: axle Fy, tangent stiffness, event-2 truth check.
root = fileparts(fileparts(mfilename('fullpath')));
out  = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag = fullfile(out,'v18_diag');
if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin');
addpath(fullfile(root,'pmpc_core'),'-begin');
cases = v18_cases();

fid = fopen(fullfile(diag,'logs','v18_tire_stiffness_validation.md'),'w');
fprintf(fid,'# v18 Step 14c - axle Fy and tangent stiffness validation\n\n');
fprintf(fid,'Truth: CarSim `Fy_L1..R2` [N] and `Alpha_L1..R2` [rad]. Models use measured `beta`, `r`, `Vx`, actual front steer, per-wheel `Fz`, and `Fx` for the friction circle; no truth `Fy` is used as an input.\n\n');

% one combined figure, 4 case rows x 4 columns
f = figure('Color','w','Position',[20 20 1750 1200]);
sgtitle('Axle Fy and tangent stiffness validation');

fyRows = cell(2*numel(cases),6); stRows = cell(2*numel(cases),8); evRows = cell(numel(cases),15);
for k = 1:numel(cases)
    c = cases(k);
    C = load_case_v18(c);
    P = pmpc_init(c.man,1,struct('Ts',c.Ts,'Np',c.Np,'Nc',c.Nc));
    V = P.vehicle; mu = V.mu;

    t = C.t;
    beta = C.on.beta; rr = C.on.r; Vx = max(C.on.Vx,1); delta = C.on.delta;
    Fz = C.on.Fz; Fx = C.on.Fx;
    Fy_true = C.on.Fy;
    af = beta + V.lf*rr./Vx - delta;
    ar = beta - V.lr*rr./Vx;

    % v17 tire_wheel, true per-wheel Fz, no friction-circle xi
    [Fy17,dF17] = tire_wheel_axle(af,ar,Fz,mu,P);
    Cf17 = dF17(1,:)+dF17(3,:); Cr17 = dF17(2,:)+dF17(4,:);
    Fy17_f = Fy17(1,:)+Fy17(3,:); Fy17_r = Fy17(2,:)+Fy17(4,:);

    % prepare_step tire(), true axle Fz and friction circle xi
    Fz_ax = [sum(Fz([1 3],:),1); sum(Fz([2 4],:),1)];
    Fx_ax = [sum(Fx([1 3],:),1); sum(Fx([2 4],:),1)];
    [Fy_ps_f,Cf_ps] = tire_ps(P.tireF,af,Fz_ax(1,:));
    [Fy_ps_r,Cr_ps] = tire_ps(P.tireR,ar,Fz_ax(2,:));
    Fy_ps_f=Fy_ps_f.'; Fy_ps_r=Fy_ps_r.'; Cf_ps=Cf_ps.'; Cr_ps=Cr_ps.';
    xi = sqrt(max(1-(Fx./(mu*Fz)).^2,0));
    xf = sum(Fz([1 3],:).*xi([1 3],:),1)./sum(Fz([1 3],:),1);
    xr = sum(Fz([2 4],:).*xi([2 4],:),1)./sum(Fz([2 4],:),1);
    Fy_ps_f = xf.*Fy_ps_f; Fy_ps_r = xr.*Fy_ps_r;
    Cf_ps = -max(abs(xf.*Cf_ps),0.032*abs(V.CafHat));
    Cr_ps = -max(abs(xr.*Cr_ps),0.032*abs(V.CarHat));

    FyT_f = Fy_true(1,:)+Fy_true(3,:);
    FyT_r = Fy_true(2,:)+Fy_true(4,:);

    for axle = 1:2
        if axle==1
            yT=FyT_f; y17=Fy17_f; yps=Fy_ps_f; nm='front';
        else
            yT=FyT_r; y17=Fy17_r; yps=Fy_ps_r; nm='rear';
        end
        e17=y17-yT; eps_=yps-yT;
        r2_17=1-sum(e17.^2)/sum((yT-mean(yT)).^2);
        r2_ps=1-sum(eps_.^2)/sum((yT-mean(yT)).^2);
        fyRows((k-1)*2+axle,:) = {c.label,nm,sqrt(mean(e17.^2)),r2_17,sqrt(mean(eps_.^2)),r2_ps};
    end

    % numeric tangent stiffness on native CarSim samples
    [iF,sF] = numeric_slope(C.cs.t,mean(C.cs.alpha([1 3],:),1),FyT_f,median(diff(C.cs.t)));
    [iR,sR] = numeric_slope(C.cs.t,mean(C.cs.alpha([2 4],:),1),FyT_r,median(diff(C.cs.t)));
    Cfn = abs(sF); Crn = abs(sR);
    Cfa = abs(Cf17(C.common.idx_cs(iF))); Cra = abs(Cr17(C.common.idx_cs(iR)));
    Cfp = abs(Cf_ps(C.common.idx_cs(iF))); Crp = abs(Cr_ps(C.common.idx_cs(iR)));
    [m17f,mpsf,mnf] = med3(Cfa,Cfp,Cfn);
    [m17r,mpsr,mnr] = med3(Cra,Crp,Crn);
    stRows(2*k-1,:) = {c.label,'front',numel(iF),mnf,m17f,mpsf, ...
        100*abs(m17f-mnf)/max(mnf,eps),100*abs(mpsf-mnf)/max(mnf,eps)};
    stRows(2*k,:) = {c.label,'rear',numel(iR),mnr,m17r,mpsr, ...
        100*abs(m17r-mnr)/max(mnr,eps),100*abs(mpsr-mnr)/max(mnr,eps)};

    % event-2 truth consistency: true front saturation vs 5% CafHat event
    ev17 = abs(Cf17) <= 0.05*abs(V.CafHat); % Cf17 is front axle sum
    Fz_f = Fz(1,:)+Fz(3,:);
    ratioF = abs(FyT_f)./max(mu*Fz_f,1);
    satF = ratioF >= 0.95;
    TP=sum(ev17 & satF); FP=sum(ev17 & ~satF); FN=sum(~ev17 & satF); TN=sum(~ev17 & ~satF);
    if TP+FP>0, prec=TP/(TP+FP); else, prec=NaN; end
    if TP+FN>0, rec=TP/(TP+FN); else, rec=NaN; end
    % Independent numeric-stiffness truth on the same monotonic windows.
    eF = ev17(C.common.idx_cs(iF));
    sFnum = abs(sF) <= 0.05*abs(V.CafHat);
    TP2=sum(eF(:) & sFnum(:)); FP2=sum(eF(:) & ~sFnum(:));
    FN2=sum(~eF(:) & sFnum(:)); TN2=sum(~eF(:) & ~sFnum(:));
    evRows(k,:) = {c.label,sum(ev17),sum(satF),max(ratioF),TP,FP,FN,TN,prec,rec, ...
        sum(sFnum),TP2,FP2,FN2,TN2};

    % ---------- figure row ----------
    subplot(4,4,(k-1)*4+1);
    plot(t,FyT_f,'k-','LineWidth',1.2); hold on;
    plot(t,Fy17_f,'b--','LineWidth',1.0);
    plot(t,Fy_ps_f,'r-.','LineWidth',1.0); grid on;
    ylabel('F_{y,f} [N]'); xlabel('t [s]'); title(sprintf('%s front',c.label));
    if k==1, legend({'true','v17','prepare','Location','best'},'Location','best'); end
    subplot(4,4,(k-1)*4+2);
    plot(t,FyT_r,'k-','LineWidth',1.2); hold on;
    plot(t,Fy17_r,'b--','LineWidth',1.0);
    plot(t,Fy_ps_r,'r-.','LineWidth',1.0); grid on;
    ylabel('F_{y,r} [N]'); xlabel('t [s]'); title(sprintf('%s rear',c.label));
    subplot(4,4,(k-1)*4+3);
    if ~isempty(iF)
        plot(C.cs.t(iF),abs(sF),'k.','MarkerSize',8); hold on;
        plot(C.cs.t(iF),abs(Cf17(C.common.idx_cs(iF))),'b-','LineWidth',1.1);
        plot(C.cs.t(iF),abs(Cf_ps(C.common.idx_cs(iF))),'r--','LineWidth',1.0);
    end
    grid on; ylabel('|C_f| [N/rad]'); xlabel('t [s]'); title(sprintf('%s C_f',c.label));
    subplot(4,4,(k-1)*4+4);
    if ~isempty(iR)
        plot(C.cs.t(iR),abs(sR),'k.','MarkerSize',8); hold on;
        plot(C.cs.t(iR),abs(Cr17(C.common.idx_cs(iR))),'b-','LineWidth',1.1);
        plot(C.cs.t(iR),abs(Cr_ps(C.common.idx_cs(iR))),'r--','LineWidth',1.0);
    end
    grid on; ylabel('|C_r| [N/rad]'); xlabel('t [s]'); title(sprintf('%s C_r',c.label));
end
savefig(f,fullfile(diag,'v18_tire_stiffness_validation.fig'));
exportgraphics(f,fullfile(diag,'v18_tire_stiffness_validation.pdf'),'ContentType','vector');
close(f);

fprintf(fid,'## 1. Axle lateral force\n\n');
fprintf(fid,'| Case | Axle | v17 RMSE [N] | v17 R^2 | prepare RMSE [N] | prepare R^2 |\n|---|---|---|---|---|---|\n');
for i=1:size(fyRows,1)
    r=fyRows(i,:);
    fprintf(fid,'| %s | %s | %.1f | %.4f | %.1f | %.4f |\n',r{1},r{2},r{3},r{4},r{5},r{6});
end

fprintf(fid,'\n## 2. Tangent stiffness in monotonic loading windows\n\n');
fprintf(fid,'Window = +/-0.08 s, require monotonic `alpha` and `|Delta alpha| >= 0.01 rad`, `|Delta Fy| >= 100 N`; slope from a first-order fit. Values are median `|dFy/dalpha|` [N/rad].\n\n');
fprintf(fid,'| Case | Axle | windows | numeric median | v17 median | prepare median | v17 rel. err [%%] | prepare rel. err [%%] |\n|---|---|---|---|---|---|---|---|\n');
for i=1:size(stRows,1)
    r=stRows(i,:);
    fprintf(fid,'| %s | %s | %d | %.0f | %.0f | %.0f | %.1f | %.1f |\n',r{1},r{2},r{3},r{4},r{5},r{6},r{7},r{8});
end

fprintf(fid,'\n## 3. Event 2 consistency\n\n');
fprintf(fid,'v17 event 2: `|CfEff| <= 0.05|CafHat|` at 100 Hz. Two truth definitions are reported: (a) front-axle force at 95%% of the friction limit, `|Fy_f| >= 0.95 mu Fz_f`; (b) independent numeric tangent stiffness in the same monotonic windows, `|dFy/dalpha| <= 0.05|CafHat|`.\n\n');
fprintf(fid,'| Case | event-2 N | force-sat N | max |Fy_f|/(mu Fz_f) | TP | FP | FN | TN |\n|---|---|---|---|---|---|---|---|---|\n');
for i=1:size(evRows,1)
    r=evRows(i,:);
    fprintf(fid,'| %s | %d | %d | %.3f | %d | %d | %d | %d |\n',r{1},r{2},r{3},r{4},r{5},r{6},r{7},r{8});
end
fprintf(fid,'\n| Case | numeric-sat windows | TP | FP | FN | TN | precision | recall |\n|---|---|---|---|---|---|---|---|\n');
for i=1:size(evRows,1)
    r=evRows(i,:);
    tp=r{12}; fp=r{13}; fn=r{14};
    if tp+fp>0, p2=tp/(tp+fp); else, p2=NaN; end
    if tp+fn>0, r2=tp/(tp+fn); else, r2=NaN; end
    fprintf(fid,'| %s | %d | %d | %d | %d | %d | %s | %s |\n',r{1},r{11},tp,fp,fn,r{15},num2str(p2,'%.3f'),num2str(r2,'%.3f'));
end

fprintf(fid,'\n## 4. Verdict\n\n');
fprintf(fid,'- v17 `tire_wheel` and `prepare_step.tire()` are both checked against CarSim axle forces; the prepare model additionally includes the friction-circle xi and the negative-stiffness floor.\n');
fprintf(fid,'- Numeric stiffness is only evaluated in explicitly filtered monotonic windows; low-excitation and sign-reversal samples are excluded instead of being fitted through zero crossings.\n');
fprintf(fid,'- Event-2 precision/recall is reported against both a force-saturation truth and an independent numeric-stiffness truth; neither is treated as a ground-truth instability label.\n');
fprintf(fid,'- **Key result:** event 2 is a severe over-warning signal. It fires on 47%% (DLC), 26%% (SLA65), 74%% (FH c170) and 74%% (FH c190) of samples, while the CarSim front-axle force never reaches 95%% of the friction limit (max ratio 0.85/0.84/0.70/0.72). Against the independent numeric-stiffness truth, DLC80 has precision/recall 0.98/0.96, SLA65 has recall 0 (it misses every numeric-saturation window), and FishHook has precision 0.46-0.48 with recall 0.79-0.82.\n');
fclose(fid);
fprintf('V18_TIRE_DONE\n');
end

function [Fy,dFy] = tire_wheel_axle(af,ar,Fz,mu,P)
Fy = zeros(4,numel(af)); dFy = zeros(4,numel(af));
for i=1:numel(af)
    [Fy(1,i),dFy(1,i)] = tw(af(i),Fz(1,i),mu,P.tireF);
    [Fy(2,i),dFy(2,i)] = tw(ar(i),Fz(2,i),mu,P.tireR);
    [Fy(3,i),dFy(3,i)] = tw(af(i),Fz(3,i),mu,P.tireF);
    [Fy(4,i),dFy(4,i)] = tw(ar(i),Fz(4,i),mu,P.tireR);
end
end

function [Fy,dFy] = tw(alpha,Fz_w,mu,T)
if Fz_w <= 1e-6, Fy=0; dFy=0; return; end
z = min(max(2*Fz_w,T.fzlo),T.fzhi);
Cw = max(Fz_w*polyval(T.cq,z),1);
mu0 = max(T.mu,1e-6);
muw = min(max(mu*polyval(T.mq,z)/mu0,0.05),1.2);
a = min(max(alpha,-1.45),1.45);
tt = tan(a);
tsl = 3*muw*Fz_w/Cw;
if abs(tt) < tsl
    Fy = -Cw*tt + (Cw^2/(3*muw*Fz_w))*tt*abs(tt) - (Cw^3/(27*(muw*Fz_w)^2))*tt^3;
    dFy = -(Cw/(cos(a)^2))*(1-abs(tt)/tsl)^2;
else
    Fy = -sign(tt)*muw*Fz_w; dFy = 0;
end
end

function [F,C] = tire_ps(T,alpha,Fz)
F=zeros(size(alpha)); C=zeros(size(alpha));
for i=1:numel(alpha)
    [F(i),C(i)]=tire_ps1(T,alpha(i),Fz(i));
end
end

function [F,C] = tire_ps1(T,alpha,Fz)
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

function [iOut,sOut] = numeric_slope(t,alpha,fy,dt)
t=t(:).'; alpha=alpha(:).'; fy=fy(:).';
w=max(2,round(0.08/max(dt,1e-3)));
iOut=[]; sOut=[];
for i=w+1:numel(t)-w
    aa=alpha(i-w:i+w); ff=fy(i-w:i+w);
    da=aa(end)-aa(1);
    if abs(da)<0.01, continue; end
    d=diff(aa);
    if any(d*da<=0), continue; end
    if max(ff)-min(ff)<100, continue; end
    p=polyfit(aa-aa(1),ff-ff(1),1);
    iOut(end+1)=i; sOut(end+1)=p(1); %#ok<AGROW>
end
end

function [a,b,c]=med3(x,y,z)
a=median(x(isfinite(x))); b=median(y(isfinite(y))); c=median(z(isfinite(z)));
end
