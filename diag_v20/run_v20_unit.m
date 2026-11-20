function run_v20_unit()
%RUN_V20_UNIT  Step 16a: three fixed defects + secant t=0 consistency.
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag=fullfile(out,'v20_ltv_secant'); if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v20'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
fid=fopen(fullfile(diag,'logs','v20_unit_checks.md'),'w');
fprintf(fid,'# v20 Step 16a - unit checks\n\n');
% 1) alpha signs
P=pmpc_init(1,1,struct('Ts',0.10,'Np',10,'Nc',5),0.40); P.M.tau_d=1e-4;
c=v20_point_c(P,0,0.10,80/3.6);
[tT,afT,arT]=v20_model_t(c,P); [tS,afS,arS]=v20_model_s_expm(c,P,0.40,0.02);
fprintf(fid,'## 1. Slip-angle sign\n\n');
fprintf(fid,'Vy=0, r=0, delta=0.10: Model T af0=%.12f ar0=%.12f; Model S af0=%.12f ar0=%.12f\n',afT(1),arT(1),afS(1),arS(1));
assert(abs(afT(1)+0.10)<1e-12 && abs(arT(1))<1e-12,'T_ALPHA_FAIL');
assert(abs(afS(1)+0.10)<1e-12 && abs(arS(1))<1e-12,'S_ALPHA_FAIL');

% 2) all 14 C1 P.mu
cases=v20_cases(); dm=0;
for k=1:numel(cases)
 cS=cases(k); Pk=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu);
 dm=max(dm,abs(Pk.vehicle.mu-cS.mu));
end
fprintf(fid,'\n## 2. Friction consistency\n\n');
fprintf(fid,'max|P.vehicle.mu - c.mu| over 14 cases = %.3g\n',dm);
assert(dm<1e-9,'MU_FAIL');

% 3) tsl from Fz/xi + secant t=0 consistency + no kap + zero alpha
fprintf(fid,'\n## 3. tsl, secant force/LTR, zero-alpha, c.kap\n\n');
fprintf(fid,'| Case | tsl_f | tsl_r | xf | xr | dFy | dLTR |\n|---|---|---|---|---|---|---|\n');
for k=1:4
 cS=cases(k); Pk=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); Pk.M.tau_d=1e-4;
 C=load_case_v18(cS); [cc,aux]=v20_make_c(C,Pk,1);
 [HrT,OrT,offT,HrS,OrS]=v20_ltrs(cc,Pk.vehicle);
 x5=[cc.zeta(1:4);cc.zeta(7)]; u=cc.zeta(8:10);
 ltrT=HrT*cc.zeta(1:7)+OrT*u+offT;
 ltrS=HrS*x5+OrS*cc.delta;
 FyS=[cc.Csf*aux.alpha(1);cc.Csr*aux.alpha(2)];
 FyP=[aux.Fyf;aux.Fyr];
 dFy=max(abs(FyS-FyP)); dL=max(abs(ltrS-ltrT));
 fprintf(fid,'| %s | %.6f | %.6f | %.4f | %.4f | %.3g | %.3g |\n',cS.label,cc.tsl_f,cc.tsl_r,aux.xf,aux.xr,dFy,dL);
 assert(dFy<1e-6 && dL<1e-6,'SECANT_T0_FAIL');
 % alpha=0 zero force
 [f0,~,~,~]=v20_tire_axle(Pk.tireF,0,10000,1); assert(abs(f0)<1e-12,'ZERO_ALPHA_FAIL');
 % c.kap ignored by Model S
 cc2=cc; cc2.kap=randn(Pk.M.Np,1);
 [~,~,~,~,l1]=v20_model_s_expm(cc,Pk,0.20,0.02); [~,~,~,~,l2]=v20_model_s_expm(cc2,Pk,0.20,0.02);
 assert(max(abs(l1-l2))<1e-12,'KAP_FAIL');
 % xf->0 finite tsl/secant
 [~,~,~,t0]=v20_tire_axle(Pk.tireF,0.05,10000,0); assert(isfinite(t0)&&t0>0,'XF_FLOOR_FAIL');
end
% xf=0 secant force is zero at nonzero alpha; threshold remains finite
[~,~,Cs0,t0]=v20_tire_axle(P.tireF,0.05,10000,0);
assert(abs(Cs0)<1e-12 && isfinite(t0) && t0>0,'XF_ZERO_FAIL');
fprintf(fid,'\nAll three fixed defects pass; `V20_UNIT_PASS`\n');
fclose(fid); fprintf('V20_UNIT_PASS\n');
end
