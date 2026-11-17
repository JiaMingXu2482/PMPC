function run_matrix()
% 96 次矩阵：6 车速 × 4 (预测/控制视界) × 4 离散步长
root = fileparts(mfilename('fullpath')); cd(root);
worker_boot(root);
speeds = [50 60 70 80 90 100];
hz = [0.6 0.3; 0.8 0.4; 1.0 0.5; 0.4 0.2];
steps = [0.1 0.05 0.02 0.01];
if ~isfolder(fullfile(root,'results')), mkdir(fullfile(root,'results')); end
logf = fullfile(root,'matrix_progress.csv');
fid = fopen(logf,'w'); fprintf(fid,'tag,speed,pred,ctrl,Ts,Np,Nc,LTR,roll,ey_peak,ey_rms,Md_peak,Vx_min,QP,status\n'); fclose(fid);
n = 0; tot = numel(speeds)*size(hz,1)*numel(steps);
for s = speeds
  for h = 1:size(hz,1)
    for ts = steps
      n = n + 1;
      Np = round(hz(h,1)/ts); Nc = round(hz(h,2)/ts);
      tag = sprintf('M_v%03d_p%02d_c%02d_ts%03d', s, round(hz(h,1)*100), round(hz(h,2)*100), round(ts*1000));
      fprintf('[%3d/%3d] %s  Ts=%.3f Np=%d Nc=%d\n', n, tot, tag, ts, Np, Nc);
      t0 = tic; st = 'OK'; LTR=NaN; roll=NaN; eyp=NaN; eyr=NaN; Md=NaN; Vxm=NaN; QP=NaN;
      try
        run_fix_fh('nocomp',3,struct('stopTime',8,'cargo',170, ...
            'vtarget',s,'vxs',s,'cdc_mode',1, ...
            'horizon',struct('Ts',ts,'Np',Np,'Nc',Nc), ...
            'tau_d_mode',1,'tau_d',1e-4, ...
            'outdir',fullfile(root,'results'),'prefix',tag));
        S = load(fullfile(root,'results',[tag '.mat']));
        D = S.D; t = S.t; k = t>=1;
        LTR = max(abs(D(5,k))); roll = max(abs(rad2deg(D(3,k))));
        eyp = max(abs(D(1,k))); eyr = sqrt(mean(D(1,k).^2));
        Md = max(abs(D(6,k))); Vxm = 3.6*min(D(20,k)); QP = 100*mean(D(24,k));
      catch ME
        st = ['ERR:' strrep(ME.message(1:min(60,end)),',',';')];
        fprintf('    FAIL: %s\n', st);
        try, close_system('pmpc_mil_fix',0); catch, end
      end
      el = toc(t0);
      fid = fopen(logf,'a');
      fprintf(fid,'%s,%g,%.2f,%.2f,%.3f,%d,%d,%.4f,%.4f,%.4f,%.4f,%.1f,%.2f,%.1f,%s\n', ...
        tag,s,hz(h,1),hz(h,2),ts,Np,Nc,LTR,roll,eyp,eyr,Md,Vxm,QP,st);
      fclose(fid);
      fprintf('    LTR=%.4f roll=%.2f QP=%.1f%% (%.0f s)\n', LTR, roll, QP, el);
    end
  end
end
fprintf('MATRIX DONE\n');
end
