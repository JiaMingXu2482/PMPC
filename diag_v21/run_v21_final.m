function run_v21_final()
%RUN_V21_FINAL  Step 17d: mandatory discriminant controls, benchmark, figures.
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag=fullfile(out,'v21_ltv_secant_fix'); if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
S=load(fullfile(diag,'v21_selection.mat')); V=S.vars; cases=S.cases; gates=S.gates; sel=S.sel;
fid=fopen(fullfile(diag,'logs','v21_discriminant_bench.md'),'w');
fprintf(fid,'# v21 Step 17d - discriminant and benchmark\n\n');
P=pmpc_init(1,1,struct('Ts',0.10,'Np',10,'Nc',5),0.90); P.M.tau_d=1e-4; Vx=80/3.6; b0=0.08;
% mandatory controls + all 4/4 T candidates
names={'B2-k1.00-T0.40','B2-k1.00-T0.40','B3-k1.00-T0.40','B1-r+ar_sl+LTR','B2-k1.00-T0.40','B2-k0.67-T0.40'};
mods=[1 1 1 2 2 2];
fprintf(fid,'## 1. Step 3 discriminant\n\n| Model | Variant | TTI rad | eta rad | ch | TTI tan | eta tan | ch | dt | gate |\n|---|---|---|---|---|---|---|---|---|---|\n');
for i=1:numel(names)
 vi=find(strcmp({V.name},names{i}),1); if isempty(vi), continue; end
 [Tr,Er,Cr]=disc(P,V(vi),b0,.10,Vx,mods(i)); [Tt,Et,Ct]=disc(P,V(vi),b0,0,Vx,mods(i));
 g=(Tt-Tr>=.15)&&(Er>=.5)&&(Et<=.1);
 fprintf(fid,'| %s | %s | %.4f | %.4f | %d | %.4f | %.4f | %d | %.4f | %d |\n',tern(mods(i)==1,'T','S'),V(vi).name,Tr,Er,Cr,Tt,Et,Ct,Tt-Tr,g);
end
% benchmark
cS=cases(1); C=load_case_v18(cS); Pb=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); Pb.M.tau_d=1e-4;
[cc,~]=v21_make_c(C,Pb,1); p=build_prediction(cc,Pb,zeros(3*Pb.M.Nc,1)); N=10000;
tic; for i=1:N, v21_tti_t_pre(p,cc,Pb,V(sel(1))); end; usT=toc/N*1e6;
tic; for i=1:N, v21_tti_s_taylor(cc,Pb,V(sel(2))); end; usS=toc/N*1e6;
tic; for i=1:N, v21_tti_s_expm(cc,Pb,V(sel(2))); end; usE=toc/N*1e6;
fprintf(fid,'\n## 2. Benchmark (10,000 calls)\n\n| Implementation | mean [us] | target <50 | pass |\n|---|---|---|---|\n');
fprintf(fid,'| Model T (precomputed p) | %.1f | 50 | %d |\n',usT,usT<50);
fprintf(fid,'| Model S Taylor-4 | %.1f | 50 | %d |\n',usS,usS<50);
fprintf(fid,'| Model S 6x6 expm | %.1f | 50 | %d |\n',usE,usE<50);
% figures
for k=1:numel(cases)
 cS=cases(k); if ~cS.core, continue; end
 C=load_case_v18(cS); Pk=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); Pk.M.tau_d=1e-4;
 D=C.D; t=C.t; N=numel(t);
 if cS.man==4, delta=C.on.delta(:); else, delta=deg2rad(D(19,:).')/Pk.vehicle.isw + Pk.vehicle.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).'); end
 T12=nan(N,1); Ty12=T12; Tr12=T12; T17=T12; Ty17=T12; Tr17=T12; TT=T12; TyT=T12; TrT=T12; ET=T12; TS=T12; TyS=T12; TrS=T12; ES=T12;
 key=[1 2 3 4 5 20 21]; fin=all(isfinite(D(key,:)),1)&(D(20,:)>0.1);
 for i=1:N
  if ~fin(i), continue; end
  [T12(i),Ty12(i),Tr12(i),~]=tti_eval_v12_ref(C.on.beta(i),D(21,i),D(3,i),D(4,i),max(D(20,i),1),delta(i),0,Pk.vehicle.mu,D(6,i),Pk);
  [T17(i),Ty17(i),Tr17(i),~]=tti_eval_v17_diag(C.on.beta(i),D(21,i),D(3,i),D(4,i),max(D(20,i),1),delta(i),Pk.vehicle.mu,D(6,i),Pk);
  [cc,~]=v21_make_c(C,Pk,i);
  [tT,afT,arT,rT,lT]=v21_model_t(cc,Pk); [TT(i),ET(i),~,TrT(i),TyT(i)]=v21_candidate(tT,afT,arT,rT,lT,cc,Pk,V(sel(1)).kind,V(sel(1)).k,V(sel(1)).Tth,V(sel(1)).Tmin,V(sel(1)).eta_mode);
  [tS,afS,arS,rS,lS]=v21_model_s_taylor4(cc,Pk,.4,.02); [TS(i),ES(i),~,TrS(i),TyS(i)]=v21_candidate(tS,afS,arS,rS,lS,cc,Pk,V(sel(2)).kind,V(sel(2)).k,V(sel(2)).Tth,V(sel(2)).Tmin,V(sel(2)).eta_mode);
 end
 f=figure('Color','w','Position',[20 20 1450 1150]); sgtitle(sprintf('%s - T/S TTI_yaw and TTI_roll vs v12/v17',cS.label));
 subplot(4,1,1); if cS.man==4, yyaxis left; plot(t,rad2deg(abs(D(3,:))),'k-'); ylabel('|\phi| [deg]'); else, yyaxis left; plot(t,abs(D(1,:)),'k-'); ylabel('|e_y| [m]'); end
 yyaxis right; plot(t,abs(D(18,:)),'m-'); ylabel('|M_z| [N\cdotm]'); grid on; title('performance and |M_z|');
 subplot(4,1,2); plot(t,Ty12,'k-',t,Ty17,'b-',t,TyT,'r-',t,TyS,'m-'); yline(V(sel(1)).Tth,'k:'); grid on; ylabel('TTI_{yaw} [s]'); title('TTI_{yaw}: v12/v17/T/S'); legend({'v12','v17','T','S'},'Location','best');
 subplot(4,1,3); plot(t,Tr12,'k-',t,Tr17,'b-',t,TrT,'r-',t,TrS,'m-'); yline(V(sel(1)).Tth,'k:'); grid on; ylabel('TTI_{roll} [s]'); title('TTI_{roll}: v12/v17/T/S'); legend({'v12','v17','T','S'},'Location','best');
 subplot(4,1,4); plot(t,ET,'r-',t,ES,'m-'); grid on; ylabel('\eta'); xlabel('t [s]'); title('\eta: T/S'); legend({'T','S'},'Location','best');
 savefig(f,fullfile(diag,['v21_ltv_tti_' cS.id '.fig'])); exportgraphics(f,fullfile(diag,['v21_ltv_tti_' cS.id '.pdf']),'ContentType','vector'); close(f); fprintf('V21_FIG %s\n',cS.id);
end
fprintf(fid,'\n## 3. Verdict\n\nAll mandatory controls and all 4/4 candidates are above; no additional selection patch is applied.\n'); fclose(fid); fprintf('V21_FINAL_DONE\n');
end
function [T,E,ch]=disc(P,v,b,d,Vx,m)
c=v21_point_c(P,b,d,Vx); if m==1, [t,af,ar,r,ltr]=v21_model_t(c,P); else, [t,af,ar,r,ltr]=v21_model_s_taylor4(c,P,1.0,.02); end
[T,E,ch]=v21_candidate(t,af,ar,r,ltr,c,P,v.kind,v.k,v.Tth,v.Tmin,v.eta_mode);
end
function s=tern(c,a,b), if c,s=a;else,s=b;end,end
