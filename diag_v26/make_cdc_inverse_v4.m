function make_cdc_inverse_v4()
%MAKE_CDC_INVERSE_V4  Verified 10 ms recursive inverse on ST_r2, Fig. 6 window.
root = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(root, '-begin');
addpath(fullfile(root, 'pmpc_core'), '-begin');
addpath(fullfile(root, 'nlcsnn'), '-begin');

net = fwd_weights_m();
assert(abs(net.head_b(1) - (-0.05798601359128952)) < 1e-9, 'V23_WEIGHTS_NOT_ACTIVE');
X_ref = net.norm.x_ref;
DAMP_SCALE = 3.0;

stFile = ['D:/OneDrive - mail.scut.edu.cn/Thesis/Code/TVT_TTI_GitHub_Release/' ...
    '01_CDC_Damper_SSNN/data/Parsed_v19_F42_I42/5_Step_Current_Triangle/' ...
    'ST_10mm_Vel0.13_step5_0_1.6A_r2.csv'];
assert(isfile(stFile), 'MISSING_ST_FILE');
T = readtable(stFile);
t_raw = double(T.time(:)); rod_mm = double(T.rod_length(:));
vel_mms = double(T.velocity(:)); I_meas = min(max(double(T.current(:)),0),1.6);
Temp_C = double(T.temp(:)); N = numel(t_raw);
t = t_raw - t_raw(1);
cmpD = X_ref - rod_mm; cmpRD = -vel_mms;

%% forward reference at measured current
clear fwd_mf_impl;
F_fwd_cs = zeros(N,1);
for k = 1:N
    F_fwd_cs(k) = fwd_mf_impl(t(k), Temp_C(k), cmpD(k), cmpRD(k), I_meas(k), 1);
end
F_fwd_ref = -F_fwd_cs / DAMP_SCALE;

%% direct inverse -> forward round trip (no coil lag)
clear force_bounds_impl_10ms inv_current_impl_10ms fwd_mf_impl;
I_dir = zeros(N,1); F_dir_cs = zeros(N,1); I_hist = I_meas(1);
for k = 1:N
    [~,~,F0,F16] = force_bounds_impl_10ms(t(k),Temp_C(k),cmpD(k),cmpRD(k),I_hist,1);
    I_cmd = inv_current_impl_10ms(F_fwd_cs(k),t(k),Temp_C(k),cmpD(k),cmpRD(k),1,F0,F16);
    I_dir(k) = I_cmd;
    F_dir_cs(k) = fwd_mf_impl(t(k),Temp_C(k),cmpD(k),cmpRD(k),I_cmd,1);
    I_hist = I_cmd;
end
F_recons_dir = -F_dir_cs / DAMP_SCALE;

%% end-to-end recursive inverse with 10/19 ms coil lag
clear force_bounds_impl_10ms inv_current_impl_10ms fwd_mf_impl curr_dyn_impl;
I_inv = zeros(N,1); I_act = zeros(N,1); F_rec_cs = zeros(N,1);
I_hist = I_meas(1);
for k = 1:N
    [~,~,F0,F16] = force_bounds_impl_10ms(t(k),Temp_C(k),cmpD(k),cmpRD(k),I_hist,1);
    I_cmd = inv_current_impl_10ms(F_fwd_cs(k),t(k),Temp_C(k),cmpD(k),cmpRD(k),1,F0,F16);
    I_a = curr_dyn_impl(t(k),I_cmd,1);
    I_inv(k) = I_cmd; I_act(k) = I_a;
    F_rec_cs(k) = fwd_mf_impl(t(k),Temp_C(k),cmpD(k),cmpRD(k),I_a,1);
    I_hist = I_a;
end
F_recons = -F_rec_cs / DAMP_SCALE;
err_dir = F_recons_dir(4801:6800) - F_fwd_ref(4801:6800);
R2_dir = 1 - sum(err_dir.^2)/sum((F_fwd_ref(4801:6800)-mean(F_fwd_ref(4801:6800))).^2);
fprintf('AUDIT inverse direct R2=%.5f RMSE=%.2f N\n',R2_dir,sqrt(mean(err_dir.^2)));
mFull = t >= 1.0;
ef = F_recons_dir(mFull) - F_fwd_ref(mFull);
R2_full = 1 - sum(ef.^2)/sum((F_fwd_ref(mFull)-mean(F_fwd_ref(mFull))).^2);
fprintf('AUDIT inverse full-run R2=%.5f RMSE=%.2f N n=%d\n',R2_full,sqrt(mean(ef.^2)),nnz(mFull));

%% Fig. 6 Row-1 window: samples 4801..6800 (0-based 4800..6799, 2.0 s)
idx = (4801:6800).';
tw = t(idx) - t(4801);
fd = F_fwd_ref(idx); fr = F_recons_dir(idx);
err = fr - fd;
R2 = 1 - sum(err.^2)/sum((fd-mean(fd)).^2);
rmseV = sqrt(mean(err.^2));
fprintf('AUDIT inverse window n=%d t=%.3f..%.3f R2=%.5f RMSE=%.2f N\n', ...
    numel(tw),tw(1),tw(end),R2,rmseV);
assert(R2_full > 0.99, 'INVERSE_FULL_R2_BELOW_0.99');
assert(R2 > 0.995, 'INVERSE_WINDOW_R2_BELOW_0.995');

out = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI/diag_v26/v23_cdc_inv_v4.mat';
save(out,'tw','fd','fr','R2','rmseV','F_fwd_ref','F_recons','F_recons_dir','I_inv','I_dir','I_act','t');
fprintf('SAVED %s\nCDC_INV_V4_DONE\n',out);
end
