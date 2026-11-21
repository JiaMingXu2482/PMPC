function v30_unit()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI'; addpath(fullfile(root,'pmpc_core'),'-begin');
P=pmpc_init(1,1,[],.85); P.M.mu_split_x=120; P.M.mu_after=.50;
meas.X=119.9; Q=apply_mu_split(P,meas);
assert(abs(Q.road.mu-.85)<1e-12 && abs(Q.vehicle.mu-.85)<1e-12 && abs(Q.tireF.mu-.85)<1e-12);
meas.X=120.0; R=apply_mu_split(P,meas);
assert(abs(R.road.mu-.50)<1e-12 && abs(R.vehicle.mu-.50)<1e-12 && abs(R.tireF.mu-.50)<1e-12 && abs(R.tireR.mu-.50)<1e-12);
assert(max(abs(R.tireF.mq/P.tireF.mq-.50/.85))<1e-12);
S=apply_mu_split(R,meas); assert(max(abs(S.tireF.mq-R.tireF.mq))<1e-12);
P.M.mu_after=.40; R2=apply_mu_split(P,meas);
assert(abs(R2.road.mu-.40)<1e-12 && max(abs(R2.tireR.mq/P.tireR.mq-.40/.85))<1e-12);
fprintf('V30_UNIT_PASS\n');
end
