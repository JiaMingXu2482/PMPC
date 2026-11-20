function run_v25_all()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI'; logs=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','v25_secant_vs_static','logs'); if ~isfolder(logs), mkdir(logs); end
back=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','logs','carsim_par_s0_backup','CED_JT');
P=struct(); P.dlc=struct('b',fullfile(back,'Run_4d669775-9558-4a06-a4ef-d6a3994def34','Run_all.par'),'t','D:/Program Files/CarSim2019.0/CarSim2019.0_Data/Results/Run_4d669775-9558-4a06-a4ef-d6a3994def34/Run_all.par');
P.fh=struct('b',fullfile(back,'Run_81631180-fa65-4272-a318-93dc477b6e33','Run_all.par'),'t','D:/Program Files/CarSim2019.0/CarSim2019.0_Data/Results/Run_81631180-fa65-4272-a318-93dc477b6e33/Run_all.par');
C={ 'v25_c1_dlc80','dlc',80,.40,170,'c1'; 'v25_c1_dlc100','dlc',100,.85,170,'c1'; 'v25_c1_fh80','fh',80,NaN,170,'c1'; ...
 'v25_c2_dlc80','dlc',80,.40,170,'c2s'; 'v25_c2_dlc100','dlc',100,.85,170,'c2s'; 'v25_c2_fh80','fh',80,NaN,170,'c2s'; ...
 'v25_p_dlc80','dlc',80,.40,170,'prop'; 'v25_p_dlc100','dlc',100,.85,170,'prop'; 'v25_p_fh80','fh',80,NaN,170,'prop'};
for k=1:size(C,1)
 q=P.(C{k,2}); copyfile(q.b,q.t,'f'); fprintf('V25_PAR_BEFORE %s\n',C{k,1});
 run_v25_case(C{k,1},C{k,2},C{k,3},C{k,4},C{k,5},C{k,6}); copyfile(q.b,q.t,'f'); fprintf('V25_PAR_AFTER %s\n',C{k,1});
end
fprintf('V25_ALL_DONE\n');
end
