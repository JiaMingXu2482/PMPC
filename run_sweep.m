function run_sweep()
root=fileparts(mfilename('fullpath')); cd(root); worker_boot(root);
cfg={'C1',1;'C2',2;'C3',3};
scen={'fh',60;'fh',70;'dlc',85;'dlc',95};
fid=fopen(fullfile(root,'sweep.csv'),'w');
fprintf(fid,'scen,speed,cfg,LTR,roll,ey,eyr,Md,Mz,Vx,QP,status\n'); fclose(fid);
for s=1:size(scen,1)
  for i=1:size(cfg,1)
    tag=sprintf('%s%d_%s',scen{s,1},scen{s,2},cfg{i,1});
    st='OK'; LTR=NaN;roll=NaN;eyp=NaN;eyr=NaN;Md=NaN;Mz=NaN;Vx=NaN;QP=NaN;
    try
      if strcmp(scen{s,1},'fh')
        run_fix_fh('nocomp',cfg{i,2},struct('stopTime',8,'cargo',170,'vxs',scen{s,2}, ...
          'vtarget',scen{s,2},'cdc_mode',1,'preview_alpha',0, ...
          'outdir',fullfile(root,'results'),'prefix',tag));
      else
        run_fix_dlc(cfg{i,2},scen{s,2},struct('stopTime',10,'cdc_mode',1, ...
          'preview_alpha',0,'outdir',fullfile(root,'results'),'prefix',tag));
      end
      S=load(fullfile(root,'results',[tag '.mat'])); D=S.D; t=reshape(S.t,1,[]); k=t>=1;
      LTR=max(abs(D(5,k))); roll=max(abs(rad2deg(D(3,k))));
      eyp=max(abs(D(1,k))); eyr=sqrt(mean(D(1,k).^2));
      Md=max(abs(D(6,k))); Mz=max(abs(D(18,k))); Vx=3.6*min(D(20,k)); QP=100*mean(D(24,k));
    catch ME
      st=['ERR:' strrep(ME.message(1:min(36,end)),',',';')];
      try, close_system('pmpc_mil',0); catch, end
    end
    fprintf('%-10s LTR=%.3f roll=%.2f ey=%.3f Md=%.0f Mz=%.0f Vx=%.1f QP=%.0f%%\n', ...
      tag,LTR,roll,eyp,Md,Mz,Vx,QP);
    fid=fopen(fullfile(root,'sweep.csv'),'a');
    fprintf(fid,'%s,%d,%s,%.4f,%.3f,%.3f,%.3f,%.0f,%.0f,%.2f,%.1f,%s\n', ...
      scen{s,1},scen{s,2},cfg{i,1},LTR,roll,eyp,eyr,Md,Mz,Vx,QP,st);
    fclose(fid);
  end
end
fprintf('SWEEP DONE\n');
end
