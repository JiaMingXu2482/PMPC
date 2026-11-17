function run_mh()
root=fileparts(mfilename('fullpath')); cd(root); worker_boot(root);
sp=[50 60 70 80 90 100];
fid=fopen(fullfile(root,'mh_matrix.csv'),'w');
fprintf(fid,'speed,LTR,roll,ey_peak,ey_rms,Md_peak,Vx_min,QP,status\n'); fclose(fid);
for s=sp
  tag=sprintf('MH_v%03d',s);
  st='OK'; LTR=NaN;roll=NaN;eyp=NaN;eyr=NaN;Md=NaN;Vx=NaN;QP=NaN;
  try
    run_fix_fh('nocomp',3,struct('stopTime',8,'cargo',170,'vtarget',s,'vxs',s, ...
      'cdc_mode',1,'horizon',struct('Ts',0.01,'Np',31,'Nc',20), ...
      'Ts1',0.01,'Ts2',0.05,'Np1',15,'Nc_md',10,'md_far_decay',0.0, ...
      'tau_d_mode',1,'tau_d',1e-4,'outdir',fullfile(root,'results'),'prefix',tag));
    S=load(fullfile(root,'results',[tag '.mat'])); D=S.D; t=S.t; k=t>=1;
    LTR=max(abs(D(5,k))); roll=max(abs(rad2deg(D(3,k))));
    eyp=max(abs(D(1,k))); eyr=sqrt(mean(D(1,k).^2));
    Md=max(abs(D(6,k))); Vx=3.6*min(D(20,k)); QP=100*mean(D(24,k));
  catch ME
    st=['ERR:' strrep(ME.message(1:min(50,end)),',',';')];
    try, close_system('pmpc_mil_fix',0); catch, end
  end
  fprintf('v=%3d  LTR=%.3f roll=%.2f ey=%.2f Md=%.0f QP=%.0f%%\n',s,LTR,roll,eyp,Md,QP);
  fid=fopen(fullfile(root,'mh_matrix.csv'),'a');
  fprintf(fid,'%g,%.4f,%.4f,%.4f,%.4f,%.0f,%.2f,%.1f,%s\n',s,LTR,roll,eyp,eyr,Md,Vx,QP,st);
  fclose(fid);
end
fprintf('MH DONE\n');
end
