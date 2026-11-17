function run_adapt()
root=fileparts(mfilename('fullpath')); cd(root); worker_boot(root);
fid=fopen(fullfile(root,'adapt_matrix.csv'),'w');
fprintf(fid,'speed,mode,Ts2_v50,Ts2_v100,LTR,roll,ey,Md,Vx_min,QP,status\n'); fclose(fid);
for s=[70 80 90 100]
  for mode=1:2
    if mode==1, a=0; b=0;   % 固定 Ts2=0.05
    else,        a=0.05; b=0.02; end
    tag=sprintf('AD_v%03d_%s',s,char('A'+mode-1));
    st='OK'; LTR=NaN;roll=NaN;eyp=NaN;Md=NaN;Vx=NaN;QP=NaN;
    try
      run_fix_fh('nocomp',3,struct('stopTime',8,'cargo',170,'vtarget',s,'vxs',s, ...
        'cdc_mode',1,'horizon',struct('Ts',0.01,'Np',32,'Nc',20), ...
        'Ts1',0.01,'Ts2',0.05,'Ts2_v50',a,'Ts2_v100',b,'Np1',15,'Nc_md',10, ...
        'md_far_decay',0.3,'tau_d_mode',1,'tau_d',1e-4, ...
        'outdir',fullfile(root,'results'),'prefix',tag));
      S=load(fullfile(root,'results',[tag '.mat'])); D=S.D; t=S.t; k=t>=1;
      LTR=max(abs(D(5,k))); roll=max(abs(rad2deg(D(3,k))));
      eyp=max(abs(D(1,k))); Md=max(abs(D(6,k))); Vx=3.6*min(D(20,k)); QP=100*mean(D(24,k));
    catch ME
      st=['ERR:' strrep(ME.message(1:min(40,end)),',',';')];
      try, close_system('pmpc_mil_fix',0); catch, end
    end
    fprintf('v=%3d %s  LTR=%.3f roll=%.2f Md=%.0f QP=%.0f%%\n',s,char('A'+mode-1),LTR,roll,Md,QP);
    fid=fopen(fullfile(root,'adapt_matrix.csv'),'a');
    fprintf(fid,'%g,%s,%g,%g,%.4f,%.4f,%.4f,%.0f,%.2f,%.1f,%s\n',s,char('A'+mode-1),a,b,LTR,roll,eyp,Md,Vx,QP,st);
    fclose(fid);
  end
end
fprintf('ADAPT DONE\n');
end
