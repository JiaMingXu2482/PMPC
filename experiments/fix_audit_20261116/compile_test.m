function compile_test(tag)
  root = fileparts(mfilename('fullpath'));
  cd(root);
  addpath(fullfile(root,tag),'-begin');
  fprintf('TEST %s -> pmpc_step = %s\n', tag, which('pmpc_step'));
  try
    load_system('pmpc_mil_fix');
    set_param('pmpc_mil_fix','SimulationCommand','update');
    fprintf('RESULT %s COMPILE_OK\n', tag);
  catch ME
    fprintf('RESULT %s FAIL: %s\n', tag, ME.message);
    r = getReport(ME,'extended','hyperlinks','off');
    fprintf('%s\n', r);
  end
  close_system('pmpc_mil_fix',0);
end
