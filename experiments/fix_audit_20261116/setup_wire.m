function setup_wire()
root='D:\OneDrive - mail.scut.edu.cn\Thesis\Code\Controller\MAIN\experiments\fix_audit_20261116';
mr='D:\OneDrive - mail.scut.edu.cn\Thesis\Code\Controller\MAIN';
fid=fopen(fullfile(root,'paths_fix.m'),'w');
fprintf(fid,'addpath(fullfile(root,''pmpc_core''),''-begin'');\naddpath(fullfile(''%s'',''nlcsnn''),''-begin'');\n',mr);
fclose(fid);
mdl='pmpc_mil_fix'; load_system(mdl);
set_param(mdl,'PreLoadFcn',sprintf('root=''%s''; run(fullfile(root,''paths_fix.m''));',root));
set_param(mdl,'InitFcn',sprintf(['root=''%s''; run(fullfile(root,''init_valve2.m''));\n' ...
  'Iref_init=0.8;\nD_init_avg=3*Iref_init/24;\nD_init=(Iref_init>0)*(3*Iref_init+0.7)/(24+0.7);'],root));
% chart 加 2 输入
chartPath=[mdl '/MPC_Controller（100Hz）/MATLAB Function'];
rt=sfroot; ch=rt.find('-isa','Stateflow.EMChart','-and','Path',chartPath); assert(numel(ch)==1);
fprintf('chart in=%d out=%d\n',numel(ch.Inputs),numel(ch.Outputs));
for nm={'Fat0','Fat16'}
  d=Stateflow.Data(ch); d.Name=nm{1}; d.Scope='Input'; d.DataType='double';
  % 尺寸留给推断（显式 [4 1] 会把错误推到边界模型）
end
s=ch.Script;
s=regexprep(s,'fcn\([^)]*\)','fcn(meas,delta_d, Flo,Fhi,prediction,state,Fat0,Fat16, Reftraj, params)');
s=strrep(s,'pmpc_step(meas,Reftraj,params,Flo,Fhi,state,prediction,delta_d)','pmpc_step(meas,Reftraj,params,Flo,Fhi,state,prediction,delta_d,Fat0,Fat16)');
ch.Script=s; fprintf('after in=%d out=%d\n',numel(ch.Inputs),numel(ch.Outputs));
% 子系统 inport + 内部连线
sub=[mdl '/MPC_Controller（100Hz）'];
for k=1:2
  p=5+k; nm=sprintf('%s/In%d',sub,p);
  if isempty(find_system(sub,'SearchDepth',1,'BlockType','Inport','Port',num2str(p)))
    add_block('simulink/Sources/In1',nm,'Port',num2str(p));
  end
  add_line(sub,sprintf('In%d/1',p),sprintf('MATLAB Function/%d',p+1),'autorouting','on');
end
% 根层分支
for k=1:2
  add_line(mdl,sprintf('边界模型（100Hz）/%d',2+k),sprintf('MPC_Controller（100Hz）/%d',5+k),'autorouting','on');
end
save_system(mdl); close_system(mdl,0); disp('SETUP+WIRE OK');
end
