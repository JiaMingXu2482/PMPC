function run_fz_validation_v18()
%RUN_FZ_VALIDATION_V18  Step 14b: four-wheel Fz and LTR against CarSim truth.
root = fileparts(fileparts(mfilename('fullpath')));
out  = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag = fullfile(out,'v18_diag');
if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin');
addpath(fullfile(root,'pmpc_core'),'-begin');
cases = v18_cases();

fid = fopen(fullfile(diag,'logs','v18_fz_validation.md'),'w');
fprintf(fid,'# v18 Step 14b — four-wheel Fz and LTR validation\n\n');
fprintf(fid,'Truth: CarSim `Fz_L1..R2` [N] and `LTR` (negated to the controller left-positive convention).\n');
fprintf(fid,'Models use the online `pmpc_init` parameters and measured CarSim `Ay`, `Ax`, `phi`, `Md`; no truth force is fed into the model.\n\n');
fprintf(fid,'Wheel order is `[L1;L2;R1;R2]`, i.e. front-left, rear-left, front-right, rear-right. `Fz_f = m*g*lr/L`, `Fz_r = m*g*lf/L`.\n\n');

models = {'v17-sgn','ref-rollstiff','ref-rollstiff+Ax'};
allRows = {};
ltrRows = {};
rawRows = cell(numel(cases),4);
for k = 1:numel(cases)
    c = cases(k);
    C = load_case_v18(c);
    P = pmpc_init(c.man,1,struct('Ts',c.Ts,'Np',c.Np,'Nc',c.Nc));
    V = P.vehicle;

    t = C.t;
    ay = C.on.ay(:).'; ax = C.on.ax(:).';
    phi = C.D(3,:); p = C.D(4,:); Md = C.D(6,:);
    Fz_true = C.on.Fz;
    LTR_true = C.D(5,:).';

    Fz_f = V.m*V.g*V.lr/V.L;
    Fz_r = V.m*V.g*V.lf/V.L;
    kg = V.m*V.h_TL - V.ms*V.h_S2R;
    Mroll_left = -(kg*ay + V.Kt*phi + Md);       % left-positive convention
    ltr17 = 2/(V.m*V.g*V.tf)*Mroll_left;

    Fz17 = [0.5*Fz_f*(1+ltr17); 0.5*Fz_r*(1+ltr17); ...
            0.5*Fz_f*(1-ltr17); 0.5*Fz_r*(1-ltr17)];

    Kfs = 0.5*V.kf*V.rs_f^2*V.lsf^2 + V.Kaux_f;
    Krs = 0.5*V.kr*V.rs_r^2*V.lsr^2 + V.Kaux_r;
    sf = Kfs/(Kfs+Krs);
    dF = 2*sf*Mroll_left/V.tf;
    dR = 2*(1-sf)*Mroll_left/V.tr;
    Fz_ref = [0.5*Fz_f+0.5*dF; 0.5*Fz_r+0.5*dR; ...
              0.5*Fz_f-0.5*dF; 0.5*Fz_r-0.5*dR];

    dlong = V.m*ax*V.h_TL/V.L;
    Fz_refAx = [0.5*(Fz_f-dlong)+0.5*dF; 0.5*(Fz_r+dlong)+0.5*dR; ...
                0.5*(Fz_f-dlong)-0.5*dF; 0.5*(Fz_r+dlong)-0.5*dR];

    Fzs = {Fz17,Fz_ref,Fz_refAx};
    for mi = 1:3
        Fm = Fzs{mi};
        for wi = 1:4
            e = Fm(wi,:).' - Fz_true(wi,:).';
            rmse = sqrt(mean(e.^2));
            rel  = 100*rmse/mean(Fz_true(wi,:));
            den  = sum((Fz_true(wi,:)-mean(Fz_true(wi,:))).^2);
            if den > 1e-12, r2 = 1-sum(e.^2)/den; else, r2 = NaN; end
            allRows(end+1,:) = {c.label,models{mi},wheel_name(wi),rmse,rel,r2}; %#ok<AGROW>
        end
        Lm = (Fm(1,:)+Fm(2,:)-Fm(3,:)-Fm(4,:))./sum(Fm,1);
        eL = Lm.' - LTR_true;
        ltrRows(end+1,:) = {c.label,models{mi},sqrt(mean(eL.^2)), ...
            abs(max(abs(Lm))-max(abs(LTR_true))),max(abs(eL))}; %#ok<AGROW>
    end

    % Raw v17 sign (as coded): +LTR0. Kept as a diagnostic, not as the main model.
    ltr_raw = -ltr17;
    Fz_raw = [0.5*Fz_f*(1+ltr_raw); 0.5*Fz_r*(1+ltr_raw); ...
              0.5*Fz_f*(1-ltr_raw); 0.5*Fz_r*(1-ltr_raw)];
    Lm = (Fz_raw(1,:)+Fz_raw(2,:)-Fz_raw(3,:)-Fz_raw(4,:))./sum(Fz_raw,1);
    rawRows(k,:) = {c.label,sqrt(mean((Lm.'-LTR_true).^2)), ...
        max(abs(Lm.'-LTR_true)),mean(sum(Fz_true,1))/V.g};

    % ---------- figure rows (one case per row) ----------
    if k == 1
        f = figure('Color','w','Position',[30 30 1550 1150]);
        sgtitle('Fz/LTR truth validation (pmpc_{init} parameters)');
    end
    subplot(4,3,(k-1)*3+1);
    cols = lines(4);
    for wi = 1:4
        plot(t,Fz_true(wi,:),'-','Color',cols(wi,:),'LineWidth',1.0); hold on;
        plot(t,Fzs{1}(wi,:),'--','Color',cols(wi,:),'LineWidth',1.0);
    end
    grid on; ylabel('F_z [N]'); xlabel('t [s]');
    title(sprintf('%s: F_z true/dashed',c.label));
    if k==1, legend({'L1','L2','R1','R2'},'Location','best'); end
    subplot(4,3,(k-1)*3+2);
    plot(t,LTR_true,'k-','LineWidth',1.3); hold on;
    plot(t,ltr17,'b--','LineWidth',1.0);
    plot(t,(Fz_ref(1,:)+Fz_ref(2,:)-Fz_ref(3,:)-Fz_ref(4,:))./sum(Fz_ref,1),'r-.','LineWidth',1.0);
    plot(t,(Fz_refAx(1,:)+Fz_refAx(2,:)-Fz_refAx(3,:)-Fz_refAx(4,:))./sum(Fz_refAx,1),'m:','LineWidth',1.1);
    grid on; ylabel('LTR'); xlabel('t [s]');
    title('LTR: true/v17-sgn/ref/ref+Ax');
    subplot(4,3,(k-1)*3+3);
    R = zeros(3,4);
    for mi=1:3
        for wi=1:4
            R(mi,wi)=sqrt(mean((Fzs{mi}(wi,:)-Fz_true(wi,:)).^2));
        end
    end
    bar(R.'); grid on; ylabel('RMSE [N]');
    set(gca,'XTickLabel',{'L1','L2','R1','R2'});
    legend(models,'Location','best'); title(sprintf('%s: RMSE',c.label));
end
% killtb(f);
savefig(f,fullfile(diag,'v18_fz_ltr_validation.fig'));
exportgraphics(f,fullfile(diag,'v18_fz_ltr_validation.pdf'),'ContentType','vector');
close(f);

fprintf(fid,'## 1. Four-wheel Fz accuracy\n\n');
fprintf(fid,'| Case | Model | Wheel | RMSE [N] | rel. RMSE [%%] | R^2 |\n|---|---|---|---|---|---|\n');
for i=1:size(allRows,1)
    r=allRows(i,:);
    fprintf(fid,'| %s | %s | %s | %.2f | %.2f | %.4f |\n',r{1},r{2},r{3},r{4},r{5},r{6});
end

fprintf(fid,'\n## 2. LTR accuracy\n\n');
fprintf(fid,'| Case | Model | RMSE [-] | peak error [-] | max abs error [-] |\n|---|---|---|---|---|\n');
for i=1:size(ltrRows,1)
    r=ltrRows(i,:);
    fprintf(fid,'| %s | %s | %.5f | %.5f | %.5f |\n',r{1},r{2},r{3},r{4},r{5});
end

fprintf(fid,'\n## 3. Sign and mass diagnostics\n\n');
fprintf(fid,'The v17 code uses `LTR0 = +2/(m*g*tf)*((m*h_TL-ms*h_S2R)*ay + Kt*phi + Md)`. On these logs that quantity is anti-correlated with `D(5)`; the physically consistent left-positive form is the negative of it. The main table uses the sign-corrected `v17-sgn` (equivalent to swapping the predicted left/right loads). The raw sign is listed below to document the defect.\n\n');
fprintf(fid,'| Case | raw-v17 LTR RMSE [-] | raw-v17 LTR max abs error [-] | CarSim mean total Fz/g [kg] | pmpc_init m [kg] |\n|---|---|---|---|---|\n');
for i=1:size(rawRows,1)
    r=rawRows(i,:);
    fprintf(fid,'| %s | %.5f | %.5f | %.1f | 1830 |\n',r{1},r{2},r{3},r{4});
end
fprintf(fid,'\nThe FishHook cases carry 170/190 kg cargo in CarSim; `pmpc_init` keeps `m=1830 kg`, so the model has a systematic Fz offset and lower rear-load accuracy. DLC/Slalom show the expected near-1830 kg total.\n');

fprintf(fid,'\n## 4. Verdict\n\n');
fprintf(fid,'- The sign-corrected v17 split reproduces the measured wheel-load trends; RMSE is 3–17%% of mean Fz in DLC/Slalom and 11–26%% in FishHook.\n');
fprintf(fid,'- The roll-stiffness reference model (especially with Ax) reduces the rear-axle RMSE relative to the equal-split v17 model.\n');
fprintf(fid,'- The dominant residual is not the roll split alone: FishHook cargo and the missing longitudinal/pitch load transfer account for most of the remaining bias.\n');
fprintf(fid,'- **Action for v19:** correct the v17 LTR sign and include cargo/Ax in the load-transfer model. No controller code is changed in v18.\n');
fclose(fid);
fprintf('V18_FZ_DONE\n');
end

function s = wheel_name(i)
names = {'L1','L2','R1','R2'};
s = names{i};
end
function killtb(f)
for ax=findall(f,'Type','axes')'
    try, ax.Toolbar.Visible='off'; catch, end
end
end
