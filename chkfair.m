function chkfair()
root=fileparts(mfilename('fullpath')); cd(root); worker_boot(root);
fprintf('%-6s %-4s %-10s %-8s %-6s %-7s\n','man','ctrl','slack_w','Q_norm(3)','Wb','rho_I0');
for man=[1 4]            % 1=DLC, 4=FishHook
  for ctrl=[1 2 3]
    [P,~,~,~]=pmpc_init(man,ctrl,[]);
    fprintf('%-6d %-4d %-10s %-8g %-6g %-7g\n', man, ctrl, ...
      mat2str(P.M.slack_w'), P.M.Q_norm(3), P.M.Wb, P.M.rho_I0);
  end
end
end
