function run_v25_unit()
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI'); diag=fullfile(out,'v25_secant_vs_static');
if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'diag_v23'),'-begin'); addpath(fullfile(root,'diag_v25'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
cases=v21_cases(); d=zeros(1,7);
for k=1:4
 cS=cases(k); C=load_case_v18(cS); P=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); P.M.tau_d=1e-4;
 for i=1:round(.05/.01):numel(C.t)
  c1=v25_make_c(C,P,i); C2=C; C2.on.Fx=0.8*P.vehicle.mu*C.on.Fz; c2=v25_make_c(C2,P,i);
  beta=atan2(c1.zeta(1),c1.v);
  [T1,Ty1,Tr1,E1,Ey1,R1]=tti_eval(beta,c1.zeta(2),c1.zeta(3),c1.zeta(4),c1.v,c1.delta,P.vehicle.mu,c1.zeta(7),P,c1,[]);
  [T2,Ty2,Tr2,E2,Ey2,R2]=tti_eval(beta,c2.zeta(2),c2.zeta(3),c2.zeta(4),c2.v,c2.delta,P.vehicle.mu,c2.zeta(7),P,c2,[]);
  d=max(d,[abs(c1.Csf-c2.Csf),abs(c1.Csr-c2.Csr),abs(c1.tsl_r-c2.tsl_r),abs(T1-T2),abs(E1-E2),abs(Ey1-Ey2),abs(R1-R2)]);
 end
end
assert(all(d==0),'FX_FAIL');
% c.kap invariance
P=pmpc_init(1,1,struct('Ts',.1,'Np',10,'Nc',5),.4); C=load_case_v18(cases(1)); c=v25_make_c(C,P,50); beta=atan2(c.zeta(1),c.v);
[T1,Ty1,Tr1,E1,Ey1,R1]=tti_eval(beta,c.zeta(2),c.zeta(3),c.zeta(4),c.v,c.delta,P.vehicle.mu,c.zeta(7),P,c,[]); c2=c; c2.kap=randn(P.M.Np,1);
[T2,Ty2,Tr2,E2,Ey2,R2]=tti_eval(beta,c2.zeta(2),c2.zeta(3),c2.zeta(4),c2.v,c2.delta,P.vehicle.mu,c2.zeta(7),P,c2,[]);
assert(max(abs([T1-T2 Ty1-Ty2 Tr1-Tr2 E1-E2 Ey1-Ey2 R1-R2]))==0,'KAP_FAIL');
% Step3
P9=pmpc_init(1,1,struct('Ts',.1,'Np',10,'Nc',5),.9); P9.M.tau_d=1e-4;
[Tr,Er,Rr]=v25_disc(P9,1,.10); [Tt,Et,Rt]=v25_disc(P9,1,0); esr=min(max((Rr-.7)/.3,0),1); est=min(max((Rt-.7)/.3,0),1);
gate=(Tt-Tr>=.15)&&(Er>=.5)&&(Et<=.1);
fid=fopen(fullfile(diag,'logs','v25_unit_step3.md'),'w');
fprintf(fid,'# v25 Step 21a - unit and Step 3\n\n- Fx invariance max diffs: %s\n- c.kap invariance: PASS\n\n| Case | TTI | eta | rho0 | eta_static |\n|---|---|---|---|---|\n| radial | %.4f | %.4f | %.4f | %.4f |\n| tangential | %.4f | %.4f | %.4f | %.4f |\n\n- Proposed gate (dt>=.15, eta_rad>=.5, eta_tan<=.1): **%s**\n- C2-Static delta eta: %.3g (must be 0)\n',mat2str(d,4),Tr,Er,Rr,esr,Tt,Et,Rt,est,tern(gate,'PASS','FAIL'),abs(esr-est));
fclose(fid);
% Step3 figure
f=figure('Color','w','Position',[60 60 1000 650]);
subplot(1,2,1); bar([Tr Er;Tt Et]); set(gca,'XTickLabel',{'radial','tangential'}); ylabel('TTI [s] / eta'); legend({'TTI','eta'},'Location','best'); grid on; title('Proposed dynamic TTI');
subplot(1,2,2); bar([Rr esr;Rt est]); set(gca,'XTickLabel',{'radial','tangential'}); ylabel('rho0 / eta_{static}'); legend({'rho0','eta_{static}'},'Location','best'); grid on; title('C2-Static envelope');
savefig(f,fullfile(diag,'v25_step3_discriminant.fig')); exportgraphics(f,fullfile(diag,'v25_step3_discriminant.pdf'),'ContentType','vector'); close(f);
assert(gate,'STEP3_FAIL');
fprintf('V25_UNIT_PASS\n');
end
function s=tern(c,a,b), if c,s=a;else,s=b;end,end
