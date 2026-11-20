function run_v21_candidates()
%RUN_V21_CANDIDATES  Step 17c: B1/B2/B3 on 14 C1 trajectories, T vs S.
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag=fullfile(out,'v21_ltv_secant_fix'); if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
cases=v21_cases(); vars=v21_variants(); NC=numel(cases); NV=numel(vars);
etaSum=zeros(2,NV,NC); etaMax=etaSum; chCnt=zeros(2,NV,NC,5); rollN=zeros(2,NV,NC); nS=zeros(1,NC); firstW=inf(2,NV,NC); peakT=nan(1,NC);
for k=1:NC
 cS=cases(k); C=load_case_v18(cS); P=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); P.M.tau_d=1e-4;
 if cS.man==4, [~,ip]=max(abs(C.D(5,:))); else, [~,ip]=max(abs(C.D(1,:))); end
 peakT(k)=C.t(ip); key=[1 2 3 4 5 20 21]; fin=all(isfinite(C.D(key,:)),1)&(C.D(20,:)>0.1); last=find(fin,1,'last');
 i0s=1:round(.05/.01):(last-round(.4/.01)-1); nS(k)=numel(i0s);
 for i0=i0s
  [cc,~]=v21_make_c(C,P,i0);
  [tT,afT,arT,rT,lT]=v21_model_t(cc,P); jT=find(tT<=.4001); tT=tT(jT); afT=afT(jT); arT=arT(jT); rT=rT(jT); lT=lT(jT);
  [tS,afS,arS,rS,lS]=v21_model_s_taylor4(cc,P,.4,.02);
  for vi=1:NV
   v=vars(vi);
   [T1,e1,c1,tr1]=v21_candidate(tT,afT,arT,rT,lT,cc,P,v.kind,v.k,v.Tth,v.Tmin,v.eta_mode);
   [T2,e2,c2,tr2]=v21_candidate(tS,afS,arS,rS,lS,cc,P,v.kind,v.k,v.Tth,v.Tmin,v.eta_mode);
   etaSum(1,vi,k)=etaSum(1,vi,k)+e1; etaSum(2,vi,k)=etaSum(2,vi,k)+e2;
   etaMax(1,vi,k)=max(etaMax(1,vi,k),e1); etaMax(2,vi,k)=max(etaMax(2,vi,k),e2);
   chCnt(1,vi,k,c1+1)=chCnt(1,vi,k,c1+1)+1; chCnt(2,vi,k,c2+1)=chCnt(2,vi,k,c2+1)+1;
   rollN(1,vi,k)=rollN(1,vi,k)+double(tr1<v.Tth); rollN(2,vi,k)=rollN(2,vi,k)+double(tr2<v.Tth);
   if e1>=.1 && isinf(firstW(1,vi,k)), firstW(1,vi,k)=C.t(i0); end
   if e2>=.1 && isinf(firstW(2,vi,k)), firstW(2,vi,k)=C.t(i0); end
  end
 end
 fprintf('V21_CASE %d/%d %s n=%d\n',k,NC,cS.label,nS(k));
end
nS=max(nS,1); meanE=etaSum./reshape(nS,1,1,[]); chPct=100*chCnt./reshape(nS,1,1,[],1); rollPct=100*rollN./reshape(nS,1,1,[]); lead=reshape(peakT,1,1,[])-firstW;
core=find([cases.core]); gates=zeros(2,NV,4);
for m=1:2
 for vi=1:NV
  gates(m,vi,1)=meanE(m,vi,core(2))<=.10;
  gates(m,vi,2)=etaMax(m,vi,core(1))>=.70 && lead(m,vi,core(1))>0;
  gates(m,vi,3)=rollPct(m,vi,core(3))>0 && etaMax(m,vi,core(3))>=.70 && lead(m,vi,core(3))>0;
  gates(m,vi,4)=rollPct(m,vi,core(4))>0 && etaMax(m,vi,core(4))>=.70 && lead(m,vi,core(4))>0;
 end
end
npass=squeeze(sum(gates,3)); sel=zeros(1,2);
for m=1:2
 best=find(npass(m,:)==max(npass(m,:))); sc=min(etaMax(m,best,core),[],3).'-0.01*meanE(m,best,core(2)).';
 [~,j]=max(sc); sel(m)=best(j);
end
fid=fopen(fullfile(diag,'logs','v21_candidate_matrix.md'),'w');
fprintf(fid,'# v21 Step 17c - B1/B2/B3 matrix\n\n');
fprintf(fid,'14 C1 trajectories, Grid 1 for T, 6x6 expm for S, starts every 0.05 s, 0.40 s horizon. `earliest_ch%` are the first-channel shares; `roll_active%` is the independent `TTI_roll<T_th` fraction. `lead` = peak |ey| (DLC/SLA) or |LTR| (FH) minus first eta>=0.10.\n\n');
fprintf(fid,'## Full matrix\n\n| Model | Variant | Case | mean eta | max eta | none%% | r%% | ar%% | af%% | LTR%% | roll_active%% | lead |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n');
for m=1:2
 for vi=1:NV
  for k=1:NC
   fprintf(fid,'| %s | %s | %s | %.4f | %.4f | %.1f | %.1f | %.1f | %.1f | %.1f | %.1f | %.3f |\n', ...
    tern(m==1,'T','S'),vars(vi).name,cases(k).label,meanE(m,vi,k),etaMax(m,vi,k),chPct(m,vi,k,1),chPct(m,vi,k,2),chPct(m,vi,k,3),chPct(m,vi,k,4),chPct(m,vi,k,5),rollPct(m,vi,k),lead(m,vi,k));
  end
 end
end
fprintf(fid,'\n## Core gate\n\n| Model | Variant | SLA mean<=.10 | DLC max>=.70,lead>0 | FH170 roll>0,max,lead | FH190 | passes | selected |\n|---|---|---|---|---|---|---|---|\n');
for m=1:2
 for vi=1:NV
  fprintf(fid,'| %s | %s | %d | %d | %d | %d | %d | %s |\n',tern(m==1,'T','S'),vars(vi).name,gates(m,vi,1),gates(m,vi,2),gates(m,vi,3),gates(m,vi,4),npass(m,vi),tern(vi==sel(m),'MAIN',''));
 end
end
fprintf(fid,'\n## Selection\n\n');
for m=1:2
 fprintf(fid,'- Model %s: max passes=%d; main representative `%s`%s.\n',tern(m==1,'T','S'),max(npass(m,:)),vars(sel(m)).name,tern(max(npass(m,:))==4,' (4/4 PASS)',' (no 4/4; frontier representative)'));
end
fclose(fid);
save(fullfile(diag,'v21_selection.mat'),'vars','sel','gates','meanE','etaMax','rollPct','lead','cases');
f=figure('Color','w','Position',[30 30 1500 760]); sgtitle('v21 candidate tradeoff: T (top) / S (bottom)');
for m=1:2
 for j=1:4
  subplot(2,4,(m-1)*4+j); cc=core(j);
  L=lead(m,:,cc); L(~isfinite(L))=NaN; scatter(meanE(m,:,cc),etaMax(m,:,cc),40,L,'filled'); hold on;
  plot(meanE(m,sel(m),cc),etaMax(m,sel(m),cc),'kp','MarkerSize',15,'LineWidth',1.5);
  yline(.70,'k:'); if j==2, xline(.10,'r:'); end; grid on;
  xlabel('mean \eta'); ylabel('max \eta'); title(sprintf('%s %s',tern(m==1,'T','S'),cases(cc).label));
  colorbar; lo=min(L); hi=max(L); if ~isfinite(lo)||~isfinite(hi)||hi<=lo, lo=0; hi=1; end; caxis([lo hi]);
 end
end
savefig(f,fullfile(diag,'v21_candidate_tradeoff.fig')); exportgraphics(f,fullfile(diag,'v21_candidate_tradeoff.pdf'),'ContentType','vector'); close(f);
fprintf('V21_CAND_DONE\n');
end
function s=tern(c,a,b), if c,s=a;else,s=b;end,end
