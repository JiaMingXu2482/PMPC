function make_v12_figs()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
outdir=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
V12=fullfile(outdir,'v12_matrix');

% --- DLC cross-speed / cross-mu summary bars ---
names={'DLC60','DLC70','DLC80-mu04','DLC80-mu06','DLC100-mu085'};
base={fullfile(V12,'v12_dlc60_mu04_base.mat'),fullfile(V12,'v12_dlc70_mu04_base.mat'), ...
      fullfile(outdir,'s1_base_dlc80.mat'),fullfile(V12,'v12_dlc80_mu06_base.mat'), ...
      fullfile(V12,'v12_dlc100_mu085_base.mat')};
tti={fullfile(V12,'v12_dlc60_mu04_tti.mat'),fullfile(V12,'v12_dlc70_mu04_tti.mat'), ...
     fullfile(outdir,'s5_tti_k1_dlc80.mat'),fullfile(V12,'v12_dlc80_mu06_tti.mat'), ...
     fullfile(V12,'v12_dlc100_mu085_tti.mat')};
eyr=zeros(numel(names),2); eyx=eyr; mzm=eyr;
for k=1:numel(names)
    [Db,tb]=ld(base{k}); [Dt,tt]=ld(tti{k});
    eB=Db(1,:); eT=Dt(1,:); mB=Db(18,:); mT=Dt(18,:);
    eyr(k,:)=[sqrt(mean(eB.^2)) sqrt(mean(eT.^2))];
    eyx(k,:)=[max(abs(eB)) max(abs(eT))];
    mzm(k,:)=[mean(abs(mB)) mean(abs(mT))];
end
f=figure('Color','w','Position',[80 80 1100 700]);
subplot(3,1,1); bar(eyr); set(gca,'XTickLabel',names); ylabel('ey RMS [m]'); grid on;
legend({'Base','TTI'},'Location','best'); title('DLC cross-speed / cross-\mu: Base vs TTI');
subplot(3,1,2); bar(eyx); set(gca,'XTickLabel',names); ylabel('ey max [m]'); grid on;
subplot(3,1,3); bar(mzm); set(gca,'XTickLabel',names); ylabel('Mz mean [N\cdotm]'); grid on;
exportgraphics(f,fullfile(outdir,'s7_dlc_summary.pdf'),'ContentType','vector');
savefig(f,fullfile(outdir,'s7_dlc_summary.fig'));

% --- Slalom 65/80 Base vs TTI ---
f=figure('Color','w','Position',[60 60 1400 800]);
sets={ {'SLA65 Base',fullfile(V12,'v12_sla65_mu085_base.mat')}, ...
       {'SLA65 TTI',fullfile(V12,'v12_sla65_mu085_tti.mat')}, ...
       {'SLA80 Base',fullfile(V12,'v12_sla80_mu085_base.mat')}, ...
       {'SLA80 TTI',fullfile(V12,'v12_sla80_mu085_tti.mat')} };
for k=1:4
    [D,t]=ld(sets{k}{2});
    subplot(2,4,k); plot(t,D(1,:)); grid on; xlabel('t [s]'); ylabel('ey [m]'); title(sets{k}{1});
    subplot(2,4,4+k); plot(t,D(5,:)); grid on; xlabel('t [s]'); ylabel('LTR'); title(sets{k}{1});
end
exportgraphics(f,fullfile(outdir,'s7_slalom_compare_ey_ltr.pdf'),'ContentType','vector');
savefig(f,fullfile(outdir,'s7_slalom_compare_ey_ltr.fig'));

f=figure('Color','w','Position',[60 60 1400 800]);
for k=1:4
    [D,t]=ld(sets{k}{2});
    subplot(2,4,k); plot(t,rad2deg(D(21,:))); grid on; xlabel('t [s]'); ylabel('r [deg/s]'); title(sets{k}{1});
    subplot(2,4,4+k); plot(t,D(18,:)); grid on; xlabel('t [s]'); ylabel('Mz [N\cdotm]'); title(sets{k}{1});
end
exportgraphics(f,fullfile(outdir,'s7_slalom_compare_r_mz.pdf'),'ContentType','vector');
savefig(f,fullfile(outdir,'s7_slalom_compare_r_mz.fig'));

% --- FH payload 170/190 Base vs TTI ---
f=figure('Color','w','Position',[60 60 1400 850]);
fh={ {'c170 Base',fullfile(outdir,'s1_base_fh80.mat')}, ...
     {'c170 TTI',fullfile(outdir,'s5_tti_k1_fh80.mat')}, ...
     {'c190 Base',fullfile(V12,'v12_fh80_c190_base.mat')}, ...
     {'c190 TTI',fullfile(V12,'v12_fh80_c190_tti.mat')} };
for k=1:4
    [D,t]=ld(fh{k}{2});
    subplot(3,4,k); plot(t,D(5,:),'LineWidth',1.2); grid on; ylabel('LTR'); title(fh{k}{1});
    subplot(3,4,4+k); plot(t,rad2deg(D(3,:)),'LineWidth',1.2); grid on; ylabel('\phi [deg]');
    subplot(3,4,8+k); plot(t,D(18,:),'LineWidth',1.2); grid on; ylabel('Mz [N\cdotm]'); xlabel('t [s]');
end
exportgraphics(f,fullfile(outdir,'s7_fh_payload_compare.pdf'),'ContentType','vector');
savefig(f,fullfile(outdir,'s7_fh_payload_compare.fig'));
fprintf('V12_FIGS_DONE\n');
end

function [D,t]=ld(f)
S=load(f); D=S.D; t=S.t(:).'; if size(D,1)>size(D,2), D=D.'; end
end
