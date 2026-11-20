function run_v21_rollout()
%RUN_V21_ROLLOUT  Step 17b: Model T vs secant S at 0.10/0.20/0.40 s.
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag=fullfile(out,'v21_ltv_secant_fix'); if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
cases=v21_cases(); taus=[.1 .2 .4]; E=nan(2,numel(cases),numel(taus),4); ns=zeros(1,numel(cases));
f=figure('Color','w','Position',[30 30 1450 1000]); sgtitle('Model T vs secant Model S rollout RMSE');
for k=1:numel(cases)
 cS=cases(k); if ~cS.core, continue; end
 C=load_case_v18(cS); P=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); P.M.tau_d=1e-4;
 key=[1 2 3 4 5 20 21]; fin=all(isfinite(C.D(key,:)),1)&(C.D(20,:)>0.1); last=find(fin,1,'last');
 i0s=1:round(.05/.01):(last-round(.4/.01)-1); ns(k)=numel(i0s); allE=nan(2,numel(i0s),numel(taus),4);
 for si=1:numel(i0s)
  i0=i0s(si); [cc,~]=v21_make_c(C,P,i0);
  [tT,~,~,rT,lT,xT]=v21_model_t(cc,P);
  [tS,~,~,rS,lS,xS]=v21_model_s_taylor4(cc,P,.4,.02);
  for ti=1:numel(taus)
   n=round(taus(ti)/.01); j=i0+n; nT=round(taus(ti)/P.M.Ts); nS=round(taus(ti)/.02);
   bt=C.on.beta(j); rt=C.on.r(j); pht=C.D(3,j); lt=-C.D(5,j);
   allE(1,si,ti,:)=reshape([rad2deg(atan2(xT(1,nT+1),cc.v)-bt),rad2deg(rT(nT+1)-rt),rad2deg(xT(3,nT+1)-pht),lT(nT+1)-lt],1,1,4);
   allE(2,si,ti,:)=reshape([rad2deg(atan2(xS(1,nS+1),cc.v)-bt),rad2deg(rS(nS+1)-rt),rad2deg(xS(3,nS+1)-pht),lS(nS+1)-lt],1,1,4);
  end
 end
 for m=1:2, for ti=1:numel(taus), e=squeeze(allE(m,:,ti,:)); E(m,k,ti,:)=reshape(sqrt(mean(e.^2,1)),1,1,1,4); end, end
 for m=1:2
  for q=1:4
   subplot(4,4,(k-1)*4+q); hold on; e=squeeze(allE(m,:,:,q)); plot(taus,sqrt(mean(e.^2,1)),'-o','LineWidth',1.1);
  end
 end
 for q=1:4, subplot(4,4,(k-1)*4+q); grid on; xlabel('\tau [s]'); if k==1,title(qname(q));end; if q==1,ylabel(cS.label);end; if k==4&&q==4,legend({'T','S'},'Location','best');end; end
end
savefig(f,fullfile(diag,'v21_rollout_tan_vs_sec.fig')); exportgraphics(f,fullfile(diag,'v21_rollout_tan_vs_sec.pdf'),'ContentType','vector'); close(f);
fid=fopen(fullfile(diag,'logs','v21_rollout_compare.md'),'w');
fprintf(fid,'# v21 Step 17b - Model T vs secant Model S\n\n');
fprintf(fid,'Starts every 0.05 s; truth = CarSim/controller log at t0+tau; RMSE over all starts. beta/phi in deg, r in deg/s, LTR dimensionless and right-positive (negative D5).\n\n');
fprintf(fid,'| Case | Model | tau | RMSE beta | RMSE r | RMSE phi | RMSE LTR |\n|---|---|---|---|---|---|---|\n');
for k=1:numel(cases)
 if ~cases(k).core, continue; end
 for m=1:2
  for ti=1:numel(taus)
   r=squeeze(E(m,k,ti,:));
   fprintf(fid,'| %s | %s | %.2f | %.4f | %.4f | %.4f | %.5f |\n',cases(k).label,tern(m==1,'T','S'),taus(ti),r(1),r(2),r(3),r(4));
  end
 end
end
fprintf(fid,'\n## Verdict\n\n');
fprintf(fid,'The table directly tests whether secant force removes the v19 tangential/β error without destroying the T baseline. Any sign or saturation regression is visible per horizon.\n');
fclose(fid); fprintf('V21_ROLLOUT_DONE\n');
end
function s=qname(q), n={'beta','r','phi','LTR'}; s=n{q}; end
function s=tern(c,a,b), if c,s=a;else,s=b;end,end
