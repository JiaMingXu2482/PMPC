function ced_setup()
root = fileparts(mfilename('fullpath'));
fid = fopen(fullfile(root,'paths_ced.m'),'w');
fprintf(fid,'addpath(fullfile(root,''pmpc_core''),''-begin'');\n');
fprintf(fid,'addpath(fullfile(root,''nlcsnn''),''-begin'');\n');
fclose(fid);
load_system('pmpc_mil');
set_param('pmpc_mil','PreLoadFcn', ...
    sprintf('root=''%s''; run(fullfile(root,''paths_ced.m''));', root));
set_param('pmpc_mil','InitFcn', ...
    sprintf(['root=''%s''; run(fullfile(root,''init_valve2.m'')); ' ...
             'Iref_init=0.8; D_init_avg=3*Iref_init/24; ' ...
             'D_init=(Iref_init>0)*(3*Iref_init+0.7)/(24+0.7);'], root));
save_system('pmpc_mil'); close_system('pmpc_mil',0);
disp('MODEL_CB_OK');
end
