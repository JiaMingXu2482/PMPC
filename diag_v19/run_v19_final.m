function run_v19_final()
%RUN_V19_FINAL  Step 15d: discriminant, benchmark, 4 comparison figures.
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag=fullfile(out,'v19_ltv_design'); if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v19'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
S=load(fullfile(diag,'v19_selection.mat')); var=S.vars(S.sel);
fid=fopen(fullfile(diag,'logs','v19_discriminant_bench.md'),'w');
fprintf(fid,'# v19 Step 15d - discriminant and benchmark\n\n');
fprintf(fid,'Main candidate (no full gate pass): `%s`\n\n',var.name);

% ---- Step 3 discriminant ----
P=pmpc_init(1,1,struct('Ts',0.10,'Np',10,'Nc',5),0.90); P.M.tau_d=1e-4;
Vx=80/3.6; beta0=0.08;
[Tr,Er,Cr]=disc_case(P,var,beta0,0.10,Vx);
[Tt,Et,Ct]=disc_case(P,var,beta0,0.00,Vx);
dT=Tt-Tr;
gate=(dT>=0.15)&&(Er>=0.50)&&(Et<=0.10);
fprintf(fid,'## 1. Step 3 discriminant\n\n');
fprintf(fid,'mu=0.90, V=80 km/h, beta0=0.08 rad, T=1.0 s.\n\n');
fprintf(fid,'| Case | delta | TTI [s] | eta | channel |\n|---|---|---|---|---|\n');
fprintf(fid,'| radial | 0.10 | %.4f | %.4f | %d |\n',Tr,Er,Cr);
fprintf(fid,'| tangential | 0.00 | %.4f | %.4f | %d |\n',Tt,Et,Ct);
fprintf(fid,'\n- dt=%.4f (>=0.15), eta_rad=%.4f (>=0.50), eta_tan=%.4f (<=0.10)\n',dT,Er,Et);
if gate, fprintf(fid,'- **Step 3 gate: PASS**\n\n'); else, fprintf(fid,'- **Step 3 gate: FAIL**\n\n'); end

% ---- benchmark ----
C=load_case_v18(S.cases(1)); Pb=pmpc_init(S.cases(1).man,1,struct('Ts',S.cases(1).Ts,'Np',S.cases(1).Np,'Nc',S.cases(1).Nc)); Pb.M.tau_d=1e-4;
c=v19_make_c(C,Pb,1); p=build_prediction(c,Pb,zeros(3*Pb.M.Nc,1));
N=10000; tic; for i=1:N, v19_tti_grid1_pre(p,c,Pb,var); end; us1=toc/N*1e6;
tic; for i=1:N, v19_tti_grid2_all(c,Pb,var); end; us2=toc/N*1e6;
fprintf(fid,'## 2. Online benchmark (10,000 calls)\n\n');
fprintf(fid,'| Grid | mean [us] | target | pass |\n|---|---|---|---|\n');
fprintf(fid,'| Grid 1 (precomputed p) | %.1f | <50 | %d |\n',us1,us1<50);
fprintf(fid,'| Grid 2 (0.02 s, expm per call) | %.1f | <100 | %d |\n',us2,us2<100);
fprintf(fid,'\nThe benchmark includes the candidate event scan but excludes the upstream MPC QP. Grid 1 assumes `p.y/p.Y` are already available from the current MPC step, which is the route-A premise.\n\n');

% ---- 4 comparison figures ----
for k=1:numel(S.cases)
 cS=S.cases(k); if ~cS.core, continue; end
 C=load_case_v18(cS); P=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc)); P.M.tau_d=1e-4;
 V=P.vehicle; D=C.D; t=C.t; N=numel(t);
 if cS.man==4
   delta=C.on.delta(:);
 else
   delta=deg2rad(D(19,:).')/V.isw + V.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).');
 end
 T19=nan(N,1); E19=T19; ID19=zeros(N,1); T12=T19; E12=T19; T17=T19; E17=T19;
 key=[1 2 3 4 5 20 21]; fin=all(isfinite(D(key,:)),1)&(D(20,:)>0.1);
 for i=1:N
   if ~fin(i), continue; end
   [T12(i),~,~,E12(i)]=tti_eval_v12_ref(C.on.beta(i),D(21,i),D(3,i),D(4,i),max(D(20,i),1),delta(i),0,V.mu,D(6,i),P);
   [T17(i),~,~,E17(i)]=tti_eval_v17_diag(C.on.beta(i),D(21,i),D(3,i),D(4,i),max(D(20,i),1),delta(i),V.mu,D(6,i),P);
   cc=v19_make_c(C,P,i); [tt,af,ar,rr,ll]=v19_grid1(cc,P);
   [T19(i),E19(i),ID19(i)]=v19_candidate_vx(tt,af,ar,rr,ll,cc.v,P,var.kind,var.k,var.Tth,var.eta_mode);
 end
 f=figure('Color','w','Position',[20 20 1450 1150]);
 sgtitle(sprintf('%s - v12 / v17 / v19 LTV TTI',cS.label));
 subplot(4,1,1);
 if cS.man==4, yyaxis left; plot(t,rad2deg(abs(D(3,:))),'k-'); ylabel('|\phi| [deg]');
 else, yyaxis left; plot(t,abs(D(1,:)),'k-'); ylabel('|e_y| [m]'); end
 yyaxis right; plot(t,abs(D(18,:)),'m-'); ylabel('|M_z| [N\cdotm]'); grid on; title('performance and |M_z|');
 subplot(4,1,2);
 plot(t,T12,'k-','LineWidth',1.1); hold on; plot(t,T17,'b-','LineWidth',1.1); plot(t,T19,'m-','LineWidth',1.1);
 yline(var.Tth,'k:'); yline(0.10,'k:'); grid on; ylabel('TTI [s]'); title('TTI: v12 / v17 / v19');
 legend({'v12','v17','v19','T_{th}','T_{min}'},'Location','best');
 subplot(4,1,3);
 yyaxis left; plot(t,E12,'k-','LineWidth',1.0); hold on; plot(t,E17,'b-','LineWidth',1.0); plot(t,E19,'m-','LineWidth',1.2); ylabel('\eta'); ylim([0 1]);
 yyaxis right; plot(t,log10(P.M.R_Mz0*10.^(-E12)),'k--'); hold on; plot(t,log10(P.M.R_Mz0*10.^(-E17)),'b--'); plot(t,log10(P.M.R_Mz0*10.^(-E19)),'m--'); ylabel('log_{10} R_{Mz}'); grid on; xlabel('t [s]'); title('\eta and log R_{Mz}');
 subplot(4,1,4);
 af=max(abs(C.on.alpha([1 3],:)),[],1).'; ar=max(abs(C.on.alpha([2 4],:)),[],1).'; ltr=abs(D(5,:).');
 rn=abs(D(21,:).') ./ max(cS.mu_road*V.g./max(D(20,:).',1),1e-9);
 yyaxis left; stairs(t,ID19,'k-','LineWidth',1.0); ylim([-0.2 4.2]); yticks(0:4); ylabel('v19 event ID'); hold on;
 plot(t,af,'Color',[0.3 0.3 0.3]); plot(t,ar,'Color',[0.6 0.6 0.6]);
 yyaxis right; plot(t,ltr,'r-','LineWidth',1.0); hold on; plot(t,rn,'m-','LineWidth',1.0);
 ylabel('|LTR|, |r|/(\mug/V_x)'); grid on; xlabel('t [s]'); title('v19 event ID and CarSim truth (alpha left axis)');
 legend({'ID','|\alpha_f|','|\alpha_r|','|LTR|','|r|/(\mug/V_x)'},'Location','best');
 savefig(f,fullfile(diag,['v19_ltv_tti_' cS.id '.fig']));
 exportgraphics(f,fullfile(diag,['v19_ltv_tti_' cS.id '.pdf']),'ContentType','vector'); close(f);
 fprintf('V19_FIG %s\n',cS.id);
end
fprintf(fid,'## 3. Figures\n\nFour C1 trajectories with v12/v17/v19 TTI, eta, log R_Mz and v19 event ID.\n');
fprintf(fid,'\n## 4. Verdict\n\n');
fprintf(fid,'- No candidate satisfies all four core gates; the SLA65 mean-eta gate is the binding failure for every variant.\n');
fprintf(fid,'- The main candidate is run for discriminant/benchmark only; it is not a validated controller selection.\n');
fclose(fid); fprintf('V19_FINAL_DONE\n');
end
function [T,E,ch]=disc_case(P,var,beta,delta,Vx)
c=v19_point_c(P,beta,delta,Vx); [t,af,ar,r,ltr]=v19_grid2(c,P,1.0,0.02);
[T,E,ch]=v19_candidate_vx(t,af,ar,r,ltr,c.v,P,var.kind,var.k,var.Tth,var.eta_mode);
end
