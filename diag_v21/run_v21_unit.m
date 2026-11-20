function run_v21_unit()
%RUN_V21_UNIT  Step 17a: six hard assertions for the corrected Model S.
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag=fullfile(out,'v21_ltv_secant_fix'); if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
fid=fopen(fullfile(diag,'logs','v21_unit_checks.md'),'w');
fprintf(fid,'# v21 Step 17a - six hard unit assertions\n\n');
% 1 alpha
P=pmpc_init(1,1,struct('Ts',0.10,'Np',10,'Nc',5),0.40); P.M.tau_d=1e-4;
c=v21_point_dyn(P,0,0,0,0,0.10,0,0,20);
[tT,afT,arT]=v21_model_t(c,P); [~,afS,arS]=v21_model_s_expm(c,P,.4,.02);
fprintf(fid,'## 1. Alpha sign\n\nT: af=%.12f ar=%.12f; S: af=%.12f ar=%.12f\n\n',afT(1),arT(1),afS(1),arS(1));
assert(abs(afT(1)+.10)<1e-12&&abs(arT(1))<1e-12&&abs(afS(1)+.10)<1e-12&&abs(arS(1))<1e-12,'ALPHA_FAIL');
% 2 mu
cases=v21_cases(); dm=0; for k=1:numel(cases), cS=cases(k); Pk=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); dm=max(dm,abs(Pk.vehicle.mu-cS.mu)); end
fprintf(fid,'## 2. Friction\n\nmax|P.mu-c.mu| over 14 cases = %.3g\n\n',dm); assert(dm<1e-9,'MU_FAIL');
% 3 t0 consistency / zero alpha / kap
fprintf(fid,'## 3. t=0 secant consistency\n\n| Case | tsl_f | tsl_r | dFy | dLTR |\n|---|---|---|---|---|\n');
for k=1:4
 cS=cases(k); Pk=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); Pk.M.tau_d=1e-4;
 C=load_case_v18(cS); [cc,aux]=v21_make_c(C,Pk,1);
 [HrT,OrT,offT,HrS,OrS]=v21_ltrs(cc,Pk.vehicle);
 ltrT=HrT*cc.zeta(1:7)+OrT*cc.zeta(8:10)+offT; x5=[cc.zeta(1:4);cc.zeta(7)]; ltrS=HrS*x5+OrS*cc.delta;
 FyS=[cc.Csf*aux.alpha(1);cc.Csr*aux.alpha(2)]; FyP=[aux.Fyf;aux.Fyr];
 dFy=max(abs(FyS-FyP)); dL=max(abs(ltrS-ltrT));
 fprintf(fid,'| %s | %.6f | %.6f | %.3g | %.3g |\n',cS.label,cc.tsl_f,cc.tsl_r,dFy,dL);
 assert(dFy<1e-6&&dL<1e-6,'T0_FAIL');
 cc2=cc; cc2.kap=randn(Pk.M.Np,1); [~,~,~,~,l1]=v21_model_s_expm(cc,Pk,.2,.02); [~,~,~,~,l2]=v21_model_s_expm(cc2,Pk,.2,.02);
 assert(max(abs(l1-l2))<1e-12,'KAP_FAIL');
end
[f0,~,~,~]=v21_tire_axle(P.tireF,0,10000,1); assert(abs(f0)<1e-12,'ZERO_FAIL');
% 4 solver cross-check
fprintf(fid,'## 4. Solver cross-check (dynamic state)\n\n');
for tau=[1e-4 0.02]
 Pk=P; Pk.M.tau_d=tau; c=v21_point_dyn(Pk,1.0,0.30,0.05,0.10,0.08,500,800,20);
 [~,~,~,~,lE,xE]=v21_model_s_expm(c,Pk,.4,.02); [~,~,~,~,lR,xR]=v21_model_s_rk4(c,Pk,.4,.02); [~,~,~,~,lT,xT]=v21_model_s_taylor4(c,Pk,.4,.02);
 eER=max(abs(xE-xR),[],2); eET=max(abs(xE-xT),[],2); eRT=max(abs(xR-xT),[],2);
 dL=[max(abs(lE-lR)),max(abs(lE-lT)),max(abs(lR-lT))];
 fprintf(fid,'- tau=%.4g: expm-RK4=[%.2g %.2g %.2g %.2g %.2g], expm-T4=[%.2g %.2g %.2g %.2g %.2g], LTR=[%.2g %.2g %.2g]\n', ...
  tau,eER(1),eER(2),eER(3),eER(4),eER(5),eET(1),eET(2),eET(3),eET(4),eET(5),dL(1),dL(2),dL(3));
 assert(all(eER(1:4)<[1e-3;1e-3;1e-4;1e-3])&&all(eET(1:4)<[1e-3;1e-3;1e-4;1e-3]),'SOLVER_FAIL');
 assert(max(dL)<1e-3,'SOLVER_LTR_FAIL');
end
% 5 linear small-angle S == T
fprintf(fid,'## 5. Small-angle T/S equivalence\n\n');
c=v21_point_dyn(P,0,0,0,0,0.001,0,0,20);
[tT,~,~,~,lT,xT]=v21_model_t(c,P); [tS,~,~,~,lS,xS]=v21_model_s_taylor4(c,P,.4,.02);
dX=0; dL=0;
for tt=[.1 .2 .4]
 iT=find(abs(tT-tt)<1e-9,1); iS=find(abs(tS-tt)<1e-9,1);
 dX=max(dX,max(abs(xT(:,iT)-xS(:,iS)))); dL=max(dL,abs(lT(iT)-lS(iS)));
end
fprintf(fid,'delta=0.001: max|dx|=%.3g, max|dLTR|=%.3g\n\n',dX,dL);
assert(dX<1e-4&&dL<1e-4,'LINEAR_FAIL');
% 6 tsl scaling
[~,~,~,tsl1]=v21_tire_axle(P.tireF,0.05,10000,1); [~,~,~,tslh]=v21_tire_axle(P.tireF,0.05,10000,.5);
fprintf(fid,'## 6. tsl xi scaling\n\ntsl(1)=%.12f, tsl(0.5)=%.12f, diff=%.3g\n\n',tsl1,tslh,abs(tslh-.5*tsl1));
assert(abs(tslh-.5*tsl1)<1e-12,'TSL_SCALE_FAIL');
fprintf(fid,'All six assertions pass; `V21_UNIT_PASS`\n'); fclose(fid); fprintf('V21_UNIT_PASS\n');
end
