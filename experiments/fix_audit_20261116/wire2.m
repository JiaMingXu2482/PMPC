function wire2()
mdl='pmpc_mil_fix'; load_system(mdl);
sub=[mdl '/MPC_Controller（100Hz）'];
% 1) 子系统加 2 个 Inport
ins=find_system(sub,'SearchDepth',1,'BlockType','Inport');
fprintf('子系统现有 inport %d 个\n',numel(ins));
for k=1:2
  p=numel(ins)+k;
  nm=sprintf('%s/In%d',sub,p);
  if isempty(find_system(sub,'SearchDepth',1,'BlockType','Inport','Port',num2str(p)))
    add_block('simulink/Sources/In1',nm,'Port',num2str(p));
    set_param(nm,'Position',[20 40+60*p 50 60+60*p]);
    fprintf('added In%d\n',p);
  end
end
% 2) 把子系统内 In6/In7 连到 chart 的第 7、8 输入口
blk=[sub '/MATLAB Function']; ph=get_param(blk,'PortHandles');
for k=1:2
  add_line(sub,sprintf('In%d/1',5+k),sprintf('MATLAB Function/%d',6+k),'autorouting','on');
  fprintf('子系统内 In%d -> chart 输入 %d\n',5+k,6+k);
end
save_system(mdl);
% 3) 根层：从 边界模型 out3/out4 拉分支到新 inport
bnd=[mdl '/边界模型（100Hz）']; pb=get_param(bnd,'PortHandles');
for k=1:2
  l=get_param(pb.Outport(2+k),'Line');
  dst=get_param(l,'DstPortHandle');
  fprintf('out%d 原有 %d 条连线\n',2+k,numel(dst));
end
% 用 add_line 带分支：先连到 MPC_Controller 的 6/7 口
ph2=get_param(sub,'PortHandles');
for k=1:2
  add_line(mdl,sprintf('边界模型（100Hz）/%d',2+k),sprintf('MPC_Controller（100Hz）/%d',5+k),'autorouting','on');
  fprintf('根层 边界模型 out%d -> MPC_Controller in%d\n',2+k,5+k);
end
save_system(mdl); close_system(mdl,0); disp('WIRED');
end
