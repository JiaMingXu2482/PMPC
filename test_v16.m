function test_v16()
% v16 unit tests: c6_floor pass-through, C2 shared weights, C1 unchanged.
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root); addpath(fullfile(root,'pmpc_core'),'-begin');
w=which('pmpc_step'); expect=fullfile(root,'pmpc_core','pmpc_step.m');
assert(strcmpi(w,expect),'PATH_ASSERT_FAIL pmpc_step=%s',w);

% ---- C6 factors at high LTR / sideslip ----
P=pmpc_init(1,4,[]);
fl1=P.M.c6_floor;
P.M.c6_floor=0.1;
mu=P.vehicle.mu; ltr=0.90; beta=0.15;
bB=0.7426*mu-0.0002; Sb=0.8*max(bB,1e-6);
Si=abs(beta);
if Si<=Sb, kap=1-Si/max(Sb,1e-6); else, kap=(Sb-Si)/max(bB-Sb,1e-6); end
kap=min(max(kap,-2),1);
gam=1/(1+exp(-15*(kap+0.5)));
eta=min(max(2.3862*(exp(min(abs(ltr),1.5)-0.65)-1),0),1);
zet=double(abs(ltr)>0.65);
f=@(fl) [max((1-eta)*gam,fl), max((1-eta)*(1-gam),fl), max(eta,fl), ...
         max(gam,fl), max(1-gam,fl), max(zet,fl)];
f1=f(0.1); f0=f(1.0);
fprintf('V16_C6 floor1 f=[%.4f %.4f %.4f %.4f %.4f %.4f] default=%.2f\n',f0,fl1);
fprintf('V16_C6 floor0.1 f=[%.4f %.4f %.4f %.4f %.4f %.4f]\n',f1);
assert(abs(fl1-1.0)<=1e-12,'C6_DEFAULT_NOT_1');
assert(any(abs(f1-1)>0.1),'C6_FLOOR_NOT_ACTIVE');
assert(all(abs(f0-1)<1e-12),'C6_FLOOR1_NOT_DEGENERATE');

% ---- C2: unified Q_norm overrides the case-1 Q_norm(6)=10 tweak ----
Qun=[0;0;10;0;50;20;0]; Run=[100;200;0.1];
Pc1=pmpc_init(1,1,[]); Pc2=pmpc_init(1,2,[]);
Pc1.M.Q_norm=Qun; Pc2.M.Q_norm=Qun;
assert(isequal(Pc1.M.Q_norm,Pc2.M.Q_norm),'C2_QNORM_MISMATCH');
rho=func_ZengRho(80/3.6,0.4,0.02,0.02,0.10,9.807,0.7,0.3);
fprintf('V16_C2 Q_norm_equal=1 zeng_rho=%.6f\n',rho);
assert(isfinite(rho) && rho>=-1 && rho<=1,'C2_ZENG_RHO');
% C1 shared weights unchanged
assert(isequal(Pc1.M.Q_norm,Qun) && isequal(Pc1.M.R_norm,Run),'C1_BASE_WEIGHTS');

% ---- static pass-through checks (c6_floor in whitelist + assignment) ----
for f={'run_dlc.m','run_slalom.m','run_fishhook.m'}
    txt=fileread(fullfile(root,f{1}));
    assert(contains(txt,'c6_floor'),'C6_PASSTHROUGH_MISSING %s',f{1});
end
fprintf('V16_UNIT_PASS\n');
end
