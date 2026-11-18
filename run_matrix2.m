function run_matrix2()
root=fileparts(mfilename('fullpath')); cd(root); worker_boot(root);
cfgs = { 'C1', 1, 0, 0;   % 传统固定权重 MPC
         'C2', 2, 0, 0;   % ZENG 变权重
         'C3', 3, 0, 0;   % 静态字典序 PMPC(无演化包络)
         'C4', 3, 1, 0;   % 仅演化能力集
         'C5', 3, 1, 1 }; % 完整 CED-PMPC
scen = {'sla',80; 'dlc',75};
fid=fopen(fullfile(root,'ced_matrix.csv'),'w');
fprintf(fid,'cfg,scen,LTR,roll,ey,eyr,Md,Mz,Vx,QP,status\n'); fclose(fid);
for s=1:size(scen,1)
  for i=1:size(cfgs,1)
    tag=sprintf('%s_%s',cfgs{i,1},scen{s,1});
    st='OK'; LTR=NaN;roll=NaN;eyp=NaN;eyr=NaN;Md=NaN;Mz=NaN;Vx=NaN;QP=NaN;
    try
      o=struct('stopTime',8,'cdc_mode',1,'preview_alpha',cfgs{i,3}, ...
               'ced_m2',cfgs{i,4},'outdir',fullfile(root,'results'),'prefix',tag);
      if strcmp(scen{s,1},'sla'), run_fix_sla(cfgs{i,2},scen{s,2},o);
      else, run_fix_dlc(cfgs{i,2},scen{s,2},o); end
      S=load(fullfile(root,'results',[tag '.mat'])); D=S.D; t=reshape(S.t,1,[]); k=t>=1;
      LTR=max(abs(D(5,k))); roll=max(abs(rad2deg(D(3,k))));
      eyp=max(abs(D(1,k))); eyr=sqrt(mean(D(1,k).^2));
      Md=max(abs(D(6,k))); Mz=max(abs(D(18,k))); Vx=3.6*min(D(20,k)); QP=100*mean(D(24,k));
    catch ME
      st=['ERR:' strrep(ME.message(1:min(40,end)),',',';')];
      try, close_system('pmpc_mil',0); catch, end
    end
    fprintf('%-8s LTR=%.3f roll=%.2f Md=%.0f Mz=%.0f Vx=%.1f QP=%.0f%%\n', tag,LTR,roll,Md,Mz,Vx,QP);
    fid=fopen(fullfile(root,'ced_matrix.csv'),'a');
    fprintf(fid,'%s,%s,%.4f,%.3f,%.3f,%.3f,%.0f,%.0f,%.2f,%.1f,%s\n', ...
      cfgs{i,1},scen{s,1},LTR,roll,eyp,eyr,Md,Mz,Vx,QP,st);
    fclose(fid);
  end
end
fprintf('MATRIX DONE\n');
end
