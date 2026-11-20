function make_v17_figs()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
V17=fullfile(out,'v17_coupled'); V16=fullfile(out,'v16_fourway');
C1=@(f) fullfile(out,f); N=@(f) fullfile(V17,f); N16=@(f) fullfile(V16,f);
V12=@(f) fullfile(out,'v12_matrix',f);

dlc80={ {'C1',C1('s1_base_dlc80.mat')},{'C2',N16('v16_c2_dlc80.mat')}, ...
        {'C6fix',N('v17_c6fix_dlc80.mat')},{'TTI-v17',N('v17_tti_dlc80.mat')} };
f=figure('Color','w','Position',[30 30 1700 850]);
for k=1:4
 [D,t]=ld(dlc80{k}{2});
 subplot(3,4,k); hold on; plot(t,D(1,:),'LineWidth',1.2); grid on; ylabel('e_y [m]'); title(dlc80{k}{1});
 subplot(3,4,4+k); hold on; plot(t,rad2deg(D(21,:)),'LineWidth',1.2); grid on; ylabel('r [deg/s]'); title(dlc80{k}{1});
 subplot(3,4,8+k); hold on; plot(t,D(18,:),'LineWidth',1.0); grid on; xlabel('t [s]'); ylabel('M_z [N\cdotm]'); title(dlc80{k}{1});
end
killtb(f);
exportgraphics(f,fullfile(out,'v17_dlc80_fourway.pdf'),'ContentType','vector');
savefig(f,fullfile(out,'v17_dlc80_fourway.fig')); close(f);

names={'DLC60','DLC70','DLC80-\mu04','DLC80-\mu06','DLC100'};
sets={ {V12('v12_dlc60_mu04_base.mat'),V12('v12_dlc70_mu04_base.mat'),C1('s1_base_dlc80.mat'),V12('v12_dlc80_mu06_base.mat'),V12('v12_dlc100_mu085_base.mat')}, ...
       {N16('v16_c2_dlc60.mat'),N16('v16_c2_dlc70.mat'),N16('v16_c2_dlc80.mat'),N16('v16_c2_dlc80mu06.mat'),N16('v16_c2_dlc100.mat')}, ...
       {N('v17_c6fix_dlc60.mat'),N('v17_c6fix_dlc70.mat'),N('v17_c6fix_dlc80.mat'),N('v17_c6fix_dlc80mu06.mat'),N('v17_c6fix_dlc100.mat')}, ...
       {N('v17_tti_dlc60.mat'),N('v17_tti_dlc70.mat'),N('v17_tti_dlc80.mat'),N('v17_tti_dlc80mu06.mat'),N('v17_tti_dlc100.mat')} };
eyr=zeros(5,4); mzm=eyr;
for k=1:5
 for m=1:4
  [D,~]=ld(sets{m}{k}); e=D(1,:); e=e(isfinite(e));
  eyr(k,m)=sqrt(mean(e.^2)); mzm(k,m)=mean(abs(D(18,:)));
 end
end
f=figure('Color','w','Position',[60 60 1200 720]);
subplot(2,1,1); bar(eyr); set(gca,'XTickLabel',names); ylabel('e_y RMS [m]'); grid on;
legend({'C1','C2','C6fix','TTI-v17'},'Location','northwest'); title('DLC matrix: ey RMS');
subplot(2,1,2); bar(mzm); set(gca,'XTickLabel',names); ylabel('|M_z| mean [N\cdotm]'); grid on;
title('DLC matrix: Mz mean');
killtb(f);
exportgraphics(f,fullfile(out,'v17_dlc_matrix_fourway.pdf'),'ContentType','vector');
savefig(f,fullfile(out,'v17_dlc_matrix_fourway.fig')); close(f);

names={'SLA65','SLA80'};
sets={ {V12('v12_sla65_mu085_base.mat'),V12('v12_sla80_mu085_base.mat')}, ...
       {N16('v16_c2_sla65.mat'),N16('v16_c2_sla80.mat')}, ...
       {N('v17_c6fix_sla65.mat'),N('v17_c6fix_sla80.mat')}, ...
       {N('v17_tti_sla65.mat'),N('v17_tti_sla80.mat')} };
eyr=zeros(2,4); ltr=eyr;
for k=1:2
 for m=1:4
  [D,~]=ld(sets{m}{k}); e=D(1,:); e=e(isfinite(e));
  eyr(k,m)=sqrt(mean(e.^2)); ltr(k,m)=max(abs(D(5,:)));
 end
end
f=figure('Color','w','Position',[60 60 1100 620]);
subplot(2,1,1); bar(eyr); set(gca,'XTickLabel',names); ylabel('e_y RMS [m]'); grid on; ylim([0 1.05]);
legend({'C1','C2','C6fix','TTI-v17'},'Location','northwest'); title('Slalom: ey RMS');
subplot(2,1,2); bar(ltr); set(gca,'XTickLabel',names); ylabel('LTR peak'); grid on; title('Slalom: LTR');
killtb(f);
exportgraphics(f,fullfile(out,'v17_slalom_fourway.pdf'),'ContentType','vector');
savefig(f,fullfile(out,'v17_slalom_fourway.fig')); close(f);

fh={ {'C1',C1('s1_base_fh80.mat')},{'C2',N16('v16_c2_fh80.mat')}, ...
     {'C6fix',N('v17_c6fix_fh80.mat')},{'TTI-v17',N('v17_tti_fh80.mat')} };
f=figure('Color','w','Position',[30 30 1700 1050]);
for k=1:4
 [D,t]=ld(fh{k}{2});
 subplot(4,4,k); hold on; plot(t,D(5,:),'LineWidth',1.2); grid on; ylabel('LTR'); title(fh{k}{1});
 subplot(4,4,4+k); hold on; plot(t,rad2deg(D(3,:)),'LineWidth',1.2); grid on; ylabel('\phi [deg]'); title(fh{k}{1});
 subplot(4,4,8+k); hold on; plot(t,D(18,:),'LineWidth',1.0); grid on; ylabel('M_z [N\cdotm]'); title(fh{k}{1});
end
ltr=zeros(2,4);
for k=1:4, [D,~]=ld(fh{k}{2}); ltr(1,k)=max(abs(D(5,:))); end
c190={N('v17_c1_fh80_c190.mat'),N16('v16_c2_fh80c190.mat'),N('v17_c6fix_fh80c190.mat'),N('v17_tti_fh80c190.mat')};
for k=1:4, [D,~]=ld(c190{k}); ltr(2,k)=max(abs(D(5,:))); end
subplot(4,4,[13:16]); bar(ltr); set(gca,'XTickLabel',{'c170','c190'}); ylabel('LTR peak'); grid on; ylim([0 1.05]);
legend({'C1','C2','C6fix','TTI-v17'},'Location','northwest'); title('FH80 native mu=0.80: LTR');
killtb(f);
exportgraphics(f,fullfile(out,'v17_fh_fourway.pdf'),'ContentType','vector');
savefig(f,fullfile(out,'v17_fh_fourway.fig')); close(f);
fprintf('V17_FIGS_DONE\n');
end
function [D,t]=ld(f)
S=load(f); D=S.D; t=S.t(:).'; if size(D,1)>size(D,2), D=D.'; end
end
function killtb(f)
for ax=findall(f,'Type','axes')'
    try, ax.Toolbar.Visible='off'; catch, end
end
end
