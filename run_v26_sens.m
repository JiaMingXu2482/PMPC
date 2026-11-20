function run_v26_sens()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI'; logs=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','v26_smooth_tti','logs');
back=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','logs','carsim_par_s0_backup','CED_JT');
P=struct(); P.dlc=struct('b',fullfile(back,'Run_4d669775-9558-4a06-a4ef-d6a3994def34','Run_all.par'),'t','D:/Program Files/CarSim2019.0/CarSim2019.0_Data/Results/Run_4d669775-9558-4a06-a4ef-d6a3994def34/Run_all.par');
P.fh=struct('b',fullfile(back,'Run_81631180-fa65-4272-a318-93dc477b6e33','Run_all.par'),'t','D:/Program Files/CarSim2019.0/CarSim2019.0_Data/Results/Run_81631180-fa65-4272-a318-93dc477b6e33/Run_all.par');
C={'v26_a15_dlc80','dlc',80,.40,170,'a15';'v26_a15_fh80','fh',80,NaN,170,'a15';'v26_a25_dlc80','dlc',80,.40,170,'a25';'v26_a25_fh80','fh',80,NaN,170,'a25'};
for k=1:size(C,1)
 q=P.(C{k,2}); copyfile(q.b,q.t,'f'); fprintf('V26_SENS_BEFORE %s\n',C{k,1}); run_v26_case(C{k,1},C{k,2},C{k,3},C{k,4},C{k,5},C{k,6}); copyfile(q.b,q.t,'f'); fprintf('V26_SENS_AFTER %s\n',C{k,1});
end
fprintf('V26_SENS_DONE\n');
end
