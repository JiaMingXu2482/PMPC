function run_v19_candidates()
%RUN_V19_CANDIDATES  Step 15c: A-1/A-2/A-3 on C1 trajectories.
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag=fullfile(out,'v19_ltv_design'); if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v19'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
cases=v19_cases(); vars=v19_variants(); NC=numel(cases); NV=numel(vars);
etaSum=zeros(NV,NC); etaMax=etaSum; chCnt=zeros(NV,NC,5); nS=zeros(1,NC); firstW=inf(NV,NC); peakT=nan(1,NC);
for k=1:NC
 c=cases(k); C=load_case_v18(c); P=pmpc_init(c.man,1,struct('Ts',c.Ts,'Np',c.Np,'Nc',c.Nc)); P.M.tau_d=1e-4;
 if c.man==4, [~,ip]=max(abs(C.D(5,:))); else, [~,ip]=max(abs(C.D(1,:))); end
 peakT(k)=C.t(ip);
 key=[1 2 3 4 5 20 21]; fin=all(isfinite(C.D(key,:)),1)&(C.D(20,:)>0.1); last=find(fin,1,'last');
 i0s=1:round(0.05/0.01):(last-round(0.40/0.01)-1); nS(k)=numel(i0s);
 for i0=i0s
  cc=v19_make_c(C,P,i0); [t,af,ar,r,ltr]=v19_grid1(cc,P);
  for vi=1:NV
   v=vars(vi); [T,e,ch]=v19_candidate_vx(t,af,ar,r,ltr,cc.v,P,v.kind,v.k,v.Tth,v.eta_mode);
   etaSum(vi,k)=etaSum(vi,k)+e; if e>etaMax(vi,k), etaMax(vi,k)=e; end
   chCnt(vi,k,ch+1)=chCnt(vi,k,ch+1)+1;
   if e>=0.10 && isinf(firstW(vi,k)), firstW(vi,k)=C.t(i0); end
  end
 end
 fprintf('V19_CASE %d/%d %s n=%d\n',k,NC,c.label,nS(k));
end
meanE=etaSum./max(nS,1); rollPct=100*chCnt(:,:,5)./max(nS,1); lead=peakT-firstW;
% gate
core=find([cases.core]); gates=zeros(NV,4); details=cell(NV,1);
for vi=1:NV
 d=zeros(1,4);
 d(1)=meanE(vi,core(2))<=0.10;
 d(2)=etaMax(vi,core(1))>=0.70 && lead(vi,core(1))>0;
 d(3)=rollPct(vi,core(3))>0 && etaMax(vi,core(3))>=0.70 && lead(vi,core(3))>0;
 d(4)=rollPct(vi,core(4))>0 && etaMax(vi,core(4))>=0.70 && lead(vi,core(4))>0;
 gates(vi,:)=d; details{vi}=d;
end
npmax=max(sum(gates,2)); best=find(sum(gates,2)==npmax);
% rank: most gate passes, then min core max eta, then lowest SLA mean
score=zeros(numel(best),1); for j=1:numel(best), vi=best(j); score(j)=min(etaMax(vi,core))-0.01*meanE(vi,core(2)); end
[~,jj]=max(score); sel=best(jj);
if npmax<4
  % No full gate pass. Use the named A-1 baseline as the main diagnostic
  % candidate: it is the only 3/4 variant with a valid radial discriminant
  % event. This is not a validated selection.
  sel=find(strcmp({vars.name},'A1-r+ar_sl+LTR'),1);
end
fid=fopen(fullfile(diag,'logs','v19_candidate_matrix.md'),'w');
fprintf(fid,'# v19 Step 15c - candidate matrix\n\n');
fprintf(fid,'Uses Grid 1 on all inventoried C1 trajectories, starts every 0.05 s, 0.40 s horizon. `lead` = peak time of `|ey|` (DLC/SLA) or `|LTR|` (FH) minus first `eta>=0.10`; positive means warning before the peak. `roll_pct` is the fraction of samples where the LTR channel is the earliest TTI channel.\n\n');
fprintf(fid,'## Full matrix\n\n| Variant | Case | mean eta | max eta | none%% | r%% | ar%% | af%% | LTR%% | lead [s] |\n|---|---|---|---|---|---|---|---|---|---|\n');
for vi=1:NV
 for k=1:NC
  fprintf(fid,'| %s | %s | %.4f | %.4f | %.1f | %.1f | %.1f | %.1f | %.1f | %s |\n', ...
   vars(vi).name,cases(k).label,meanE(vi,k),etaMax(vi,k),100*chCnt(vi,k,1)/nS(k), ...
   100*chCnt(vi,k,2)/nS(k),100*chCnt(vi,k,3)/nS(k),100*chCnt(vi,k,4)/nS(k),100*chCnt(vi,k,5)/nS(k),num2str(lead(vi,k),'%.3f'));
 end
end
fprintf(fid,'\n## Core gate\n\n| Variant | SLA65 mean<=0.10 | DLC80 max>=0.70 & lead>0 | FH170 roll>0,max>=0.70,lead>0 | FH190 same | passes | selected |\n|---|---|---|---|---|---|---|\n');
for vi=1:NV
 fprintf(fid,'| %s | %d | %d | %d | %d | %d | %s |\n',vars(vi).name,gates(vi,1),gates(vi,2),gates(vi,3),gates(vi,4),sum(gates(vi,:)),tern(vi==sel,'MAIN/SEL',''));
end
fprintf(fid,'\n## Selection\n\n');
if npmax==4
 fprintf(fid,'**Gate PASS:** `%s` satisfies all four core criteria.\n',vars(sel).name);
else
 fprintf(fid,'**No candidate satisfies all four core gates.** Best frontier has %d/4 passes; main candidate for Step 15d: `%s` (not a validated selection, only the least-bad frontier point).\n',npmax,vars(sel).name);
end
fclose(fid);
save(fullfile(diag,'v19_selection.mat'),'vars','sel','gates','meanE','etaMax','rollPct','lead','cases');
% tradeoff figure
f=figure('Color','w','Position',[40 40 1250 900]); sgtitle('v19 candidate tradeoff (all C1 cases)');
for k=1:4
 subplot(2,2,k); cc=core(k);
 scatter(meanE(:,cc),etaMax(:,cc),45,lead(:,cc),'filled'); hold on;
 plot(meanE(sel,cc),etaMax(sel,cc),'kp','MarkerSize',16,'LineWidth',1.5);
 yline(0.70,'k:'); if cc==core(2), xline(0.10,'r:'); end
 grid on; xlabel('mean \eta'); ylabel('max \eta'); title(cases(cc).label);
 colorbar; caxis([min(lead(:,cc)) max(lead(:,cc))]);
end
savefig(f,fullfile(diag,'v19_candidate_tradeoff.fig'));
exportgraphics(f,fullfile(diag,'v19_candidate_tradeoff.pdf'),'ContentType','vector'); close(f);
fprintf('V19_CAND_DONE sel=%d npmax=%d\n',sel,npmax);
end
function s=tern(c,a,b), if c, s=a; else, s=b; end, end
