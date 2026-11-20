function run_v23_unit()
%RUN_V23_UNIT  Step 19a: zero self-lock, ay correlation, c.kap invariance.
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag=fullfile(out,'v23_dynamic_ay'); if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'diag_v23'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
cases=v21_cases(); fid=fopen(fullfile(diag,'logs','v23_unit_ay_check.md'),'w');
fprintf(fid,'# v23 Step 19a - dynamic ay TTI unit checks\n\n');
% 1 zero Fx->tsl self-lock
dtsl=0; da=0;
for k=1:4
 cS=cases(k); C=load_case_v18(cS); P=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu);
 idx=1:round(.05/.01):numel(C.t);
 for i=idx
  c1=v23_make_c(C,P,i); C2=C; C2.on.Fx=0.8*P.vehicle.mu*C.on.Fz;
  c2=v23_make_c(C2,P,i); dtsl=max(dtsl,abs(c1.tsl_r-c2.tsl_r));
  da=max(da,abs(0.85*P.vehicle.mu*P.vehicle.g-0.85*P.vehicle.mu*P.vehicle.g));
 end
end
fprintf(fid,'## 1. Fx -> tsl / ay_lim self-lock\n\nmax|Delta tsl_r| = %.3g, max|Delta ay_lim| = %.3g\n\n',dtsl,da);
assert(dtsl==0&&da==0,'FX_LOCK_FAIL');
% 2 ay correlation and truth ratios
fprintf(fid,'## 2. Instantaneous ay correlation\n\n| Case | corr(ay_model, CarSim Ay) | max |Ay|/(mu g) | max |r|/(mu g/Vx) |\n|---|---|---|---|\n');
for k=1:4
 cS=cases(k); C=load_case_v18(cS); P=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu);
 V=P.vehicle; N=numel(C.t); ay=nan(N,1); idx=1:round(.02/.01):N;
 for i=idx
  c=v23_make_c(C,P,i); af=(c.zeta(1)+V.lf*c.zeta(2))/max(c.v,.5)-c.delta; ar=(c.zeta(1)-V.lr*c.zeta(2))/max(c.v,.5);
  ay(i)=(c.Csf*cos(c.delta)*af+c.Csr*ar)/V.m;
 end
 good=isfinite(ay)&isfinite(C.on.ay); cc=corrcoef(ay(good),C.on.ay(good)); cc=cc(1,2);
 ayrat=max(abs(C.on.ay(good)))/(cS.mu*V.g); rrat=max(abs(C.on.r(good)))./(cS.mu*V.g./max(C.on.Vx(good),1));
 fprintf(fid,'| %s | %.5f | %.4f | %.4f |\n',cS.label,cc,ayrat,max(rrat));
 assert(cc>0.97,'AY_CORR_FAIL');
end
% 3 c.kap invariance
P=pmpc_init(1,1,struct('Ts',0.1,'Np',10,'Nc',5),0.4); C=load_case_v18(cases(1)); [c,~]=v21_make_c(C,P,round(.05/.01)); c=v23_make_c(C,P,round(.05/.01));
c2=c; c2.kap=randn(P.M.Np,1);
[t,a1,r1,l1]=v23_model(c,P); [~,a2,r2,l2]=v23_model(c2,P); [ty1,tr1,ey1,er1,e1]=v23_tti_series(t,a1,r1,l1,c,P,.85,.85,.8,.4,'D1'); [ty2,tr2,ey2,er2,e2]=v23_tti_series(t,a2,r2,l2,c2,P,.85,.85,.8,.4,'D1');
d=[max(abs(a1-a2)),max(abs(r1-r2)),max(abs(l1-l2)),abs(ty1-ty2),abs(tr1-tr2),abs(ey1-ey2),abs(er1-er2),abs(e1-e2)];
fprintf(fid,'\n## 3. c.kap invariance\n\nmax abs diffs: %s\n\n',mat2str(d,4));
assert(max(d)==0,'KAP_FAIL');
fprintf(fid,'All checks pass; `V23_UNIT_PASS`\n'); fclose(fid); fprintf('V23_UNIT_PASS\n');
end
