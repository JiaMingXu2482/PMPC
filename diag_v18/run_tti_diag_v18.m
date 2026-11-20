function run_tti_diag_v18()
%RUN_TTI_DIAG_V18  Step 14e: clone equivalence, v12 replay, 4 diagnostic figures.
root = fileparts(fileparts(mfilename('fullpath')));
out  = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag = fullfile(out,'v18_diag');
if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin');
addpath(fullfile(root,'pmpc_core'),'-begin');
cases = v18_cases();

fid = fopen(fullfile(diag,'logs','v18_tti_events.md'),'w');
fprintf(fid,'# v18 Step 14e - v17 clone equivalence and v12/v17 event statistics\n\n');
fprintf(fid,'Offline replay uses the measured CarSim/controller state. DLC/Slalom use the online command-side angle `delta = SW/isw + cs_fy*Fyf`; FishHook uses the measured front-wheel angle because AFS is off and `steer_ext=true`. `delta_dot=0` for the v12 reference.\n\n');

stats = cell(numel(cases),1);
maxdT=0; maxdE=0; maxdTy=0; maxdTr=0;
for k = 1:numel(cases)
    c = cases(k);
    C = load_case_v18(c);
    P = pmpc_init(c.man,1,struct('Ts',c.Ts,'Np',c.Np,'Nc',c.Nc));
    V = P.vehicle; mu = V.mu;
    D = C.D; t = C.t;

    beta = C.on.beta(:); rr = C.on.r(:); phi = D(3,:).'; pp = D(4,:).';
    Vx = max(D(20,:).',1); s = D(6,:).';
    if c.man==4
        delta = C.on.delta(:);
    else
        fyf = C.on.Fy(1,:).' + C.on.Fy(3,:).';
        delta = deg2rad(D(19,:).')/V.isw + V.cs_fy*fyf;
    end

    N = numel(t);
    T17=zeros(N,1); T17y=T17; T17r=T17; E17=T17; ID=zeros(N,1);
    T12=zeros(N,1); T12y=T12; T12r=T12; E12=T12;
    for i=1:N
        [T17(i),T17y(i),T17r(i),E17(i),~,~,ID(i)] = ...
            tti_eval_v17_diag(beta(i),rr(i),phi(i),pp(i),Vx(i),delta(i),mu,s(i),P);
        [T12(i),T12y(i),T12r(i),E12(i)] = ...
            tti_eval_v12_ref(beta(i),rr(i),phi(i),pp(i),Vx(i),delta(i),0,mu,s(i),P);
        % root-clone equivalence at every sample
        [t0,y0,r0,e0] = tti_eval(beta(i),rr(i),phi(i),pp(i),Vx(i),delta(i),mu,s(i),P);
        maxdT=max(maxdT,abs(T17(i)-t0)); maxdE=max(maxdE,abs(E17(i)-e0));
        maxdTy=max(maxdTy,abs(T17y(i)-y0)); maxdTr=max(maxdTr,abs(T17r(i)-r0));
        assert(isequaln(T17(i),t0) && isequaln(E17(i),e0) && ...
            isequaln(T17y(i),y0) && isequaln(T17r(i),r0), ...
            'CLONE_MISMATCH at %s i=%d',c.label,i);
    end

    % event truth
    af = max(abs(C.on.alpha([1 3],:)),[],1).';
    ar = max(abs(C.on.alpha([2 4],:)),[],1).';
    Fz_f = C.on.Fz(1,:).' + C.on.Fz(3,:).';
    Fz_r = C.on.Fz(2,:).' + C.on.Fz(4,:).';
    af_sat = atan(3*c.mu*Fz_f/abs(V.CafHat));
    ar_sat = atan(3*c.mu*Fz_r/abs(V.CarHat));
    ltr = abs(D(5,:).');
    rn = abs(D(21,:).') ./ max(c.mu*V.g./Vx,1e-9);

    truthY = rn>=1 | ar>=ar_sat;
    truthC = af>=af_sat;
    truthR = ltr>=1;

    % stats
    cnt = histcounts(ID,-0.5:1:3.5);
    cnt12y = sum(T12y<0.40 & T12y<=T12r);
    cnt12r = sum(T12r<0.40 & T12r<T12y);
    cnt12n = sum(T12>=0.40);
    first = @(m) find(m,1,'first');
    f1=first(ID==1); f2=first(ID==2); f3=first(ID==3);
    ty=first(truthY); tc=first(truthC); tr=first(truthR);
    stats{k}=struct('label',c.label,'cnt',cnt,'n',N, ...
        'cnt12y',cnt12y,'cnt12r',cnt12r,'cnt12n',cnt12n, ...
        'f1',f1,'f2',f2,'f3',f3,'ty',ty,'tc',tc,'tr',tr, ...
        'T1',ternary(isempty(f1),NaN,T17(f1)), ...
        'T2',ternary(isempty(f2),NaN,T17(f2)), ...
        'T3',ternary(isempty(f3),NaN,T17(f3)), ...
        'leadY',lead(t,ty,f1),'leadC',lead(t,tc,f2),'leadR',lead(t,tr,f3));

    % ---------- 4-panel diagnostic figure ----------
    f=figure('Color','w','Position',[20 20 1450 1150]);
    sgtitle(sprintf('%s - v12 vs v17 TTI / eta / R_Mz / event ID',c.label));
    subplot(4,1,1);
    if c.man==4
        yyaxis left; plot(t,rad2deg(abs(phi)),'k-'); ylabel('|\phi| [deg]');
        yyaxis right; plot(t,abs(D(18,:)),'m-'); ylabel('|M_z| [N\cdotm]');
    else
        yyaxis left; plot(t,abs(D(1,:)),'k-'); ylabel('|e_y| [m]');
        yyaxis right; plot(t,abs(D(18,:)),'m-'); ylabel('|M_z| [N\cdotm]');
    end
    grid on; title('performance and |M_z|');

    subplot(4,1,2);
    plot(t,T12,'k-','LineWidth',1.2); hold on;
    plot(t,T17,'b-','LineWidth',1.2);
    plot(t,T17y,'c--','LineWidth',0.9);
    plot(t,T17r,'r--','LineWidth',0.9);
    yline(0.40,'k:'); yline(0.10,'k:');
    grid on; ylabel('TTI [s]'); title('TTI: v12, v17, v17-yaw, v17-roll');
    legend({'v12','v17','v17 yaw','v17 roll'},'Location','best');

    subplot(4,1,3);
    yyaxis left; plot(t,E12,'k-','LineWidth',1.1); hold on; plot(t,E17,'b-','LineWidth',1.1);
    ylabel('\eta'); ylim([0 1]);
    yyaxis right; plot(t,log10(P.M.R_Mz0*10.^(-E12)),'k--','LineWidth',0.9); hold on;
    plot(t,log10(P.M.R_Mz0*10.^(-E17)),'b--','LineWidth',0.9);
    ylabel('log_{10} R_{Mz}');
    grid on; xlabel('t [s]'); title('\eta and log R_{Mz}');

    subplot(4,1,4);
    yyaxis left; stairs(t,ID,'k-','LineWidth',1.0); ylim([-0.2 3.2]); yticks(0:3);
    ylabel('v17 event ID'); hold on;
    plot(t,af,'Color',[0.3 0.3 0.3]); plot(t,ar,'Color',[0.6 0.6 0.6]);
    yyaxis right; plot(t,ltr,'r-','LineWidth',1.0); hold on;
    plot(t,rn,'m-','LineWidth',1.0);
    ylabel('|LTR|, |r|/(\mug/V_x)');
    grid on; xlabel('t [s]'); title('event ID and CarSim truth (alpha on left axis)');
    legend({'ID','|\alpha_f|','|\alpha_r|','|LTR|','|r|/(\mug/V_x)'},'Location','best');

    savefig(f,fullfile(diag,['v18_tti_diag_' c.id '.fig']));
    exportgraphics(f,fullfile(diag,['v18_tti_diag_' c.id '.pdf']),'ContentType','vector');
    close(f);
end

fprintf(fid,'## Event proportions\n\n');
fprintf(fid,'| Case | v17 ID0 %% | ID1 %% | ID2 %% | ID3 %% | v12 yaw %% | v12 roll %% | v12 none %% |\n|---|---|---|---|---|---|---|---|\n');
for k=1:numel(cases)
    s=stats{k};
    fprintf(fid,'| %s | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f |\n', ...
        s.label,100*s.cnt(1)/s.n,100*s.cnt(2)/s.n,100*s.cnt(3)/s.n,100*s.cnt(4)/s.n, ...
        100*s.cnt12y/s.n,100*s.cnt12r/s.n,100*s.cnt12n/s.n);
end

fprintf(fid,'\n## First trigger and lead\n\n');
fprintf(fid,'TTI at first trigger is the predicted lead. `leadY/C/R` = first CarSim truth crossing minus first v17 trigger; positive = early warning, negative = late. Truth: yaw `|r|>=mu*g/Vx` or `|alpha_r|>=alpha_r_sat`; controllability `|alpha_f|>=alpha_f_sat`; roll `|LTR|>=1`.\n\n');
fprintf(fid,'| Case | t(ID1) | TTI1 | leadY | t(ID2) | TTI2 | leadC | t(ID3) | TTI3 | leadR |\n|---|---|---|---|---|---|---|---|---|---|\n');
for k=1:numel(cases)
    s=stats{k};
    fprintf(fid,'| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |\n', ...
        s.label,ft(s.f1),fv(s.T1),fv(s.leadY),ft(s.f2),fv(s.T2),fv(s.leadC), ...
        ft(s.f3),fv(s.T3),fv(s.leadR));
end
fprintf(fid,'\n## Clone equivalence\n\n');
fprintf(fid,'`diag_v18/tti_eval_v17_diag.m` against root `tti_eval.m` on all samples of all four cases: max|Delta TTI| = %.3g, max|Delta eta| = %.3g, max|Delta TTI_yaw| = %.3g, max|Delta TTI_roll| = %.3g (asserted at every sample).\n',maxdT,maxdE,maxdTy,maxdTr);
fclose(fid);
fprintf('V18_TTI_DIAG_DONE\n');
end

function y=lead(t,it,ie)
if isempty(it)||isempty(ie), y=NaN; else, y=t(it)-t(ie); end
end
function s=fv(x)
if isnan(x), s='n/a'; else, s=sprintf('%.3f',x); end
end
function s=ft(i)
if isempty(i), s='n/a'; else, s=sprintf('%.3f',(i-1)*0.01); end
end
function y=ternary(c,a,b)
if c, y=a; else, y=b; end
end
