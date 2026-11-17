function wire()
mdl='pmpc_mil_fix';
load_system(mdl);
chartPath=[mdl '/MPC_Controller（100Hz）/MATLAB Function'];
rt=sfroot; ch=rt.find('-isa','Stateflow.EMChart','-and','Path',chartPath);
assert(numel(ch)==1,'chart not found');
fprintf('BEFORE chart in=%d out=%d\n',numel(ch.Inputs),numel(ch.Outputs));
% 1) 加两个 Input 数据对象
for nm={'Fat0','Fat16'}
  n=nm{1};
  if isempty(ch.find('-isa','Stateflow.Data','-and','Name',n))
    d=Stateflow.Data(ch); d.Name=n; d.Scope='Input'; d.DataType='double';
    try, d.Props.Array.Size='[4 1]'; catch e, fprintf('size set fail %s: %s\n',n,e.message); end
    fprintf('added data %s\n',n);
  end
end
% 2) 改签名
s=ch.Script; old=s;
s=regexprep(s,'function \[([^\]]*)\]\s*=\s*\.\.\.\s*\n\s*fcn\(([^)]*)\)', ...
  'function [$1] = ...\n    fcn(meas,delta_d, Flo,Fhi,prediction,state,Fat0,Fat16, Reftraj, params)');
s=strrep(s,'pmpc_step(meas,Reftraj,params,Flo,Fhi,state,prediction,delta_d)','pmpc_step(meas,Reftraj,params,Flo,Fhi,state,prediction,delta_d,Fat0,Fat16)');
ch.Script=s;
fprintf('AFTER chart in=%d out=%d\n',numel(ch.Inputs),numel(ch.Outputs));
disp('--- script ---'); disp(ch.Script);
save_system(mdl); close_system(mdl,0);
end
