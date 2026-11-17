for c={'P1_uni_hold','P2_uni_exp'}
  S=load(['results/' c{1} '.mat']); D=S.D;
  fprintf('%-13s logVec6(Md_act)峰%6.0f  logVec7(Md_cmd)峰%6.0f\n', c{1}, max(abs(D(6,:))), max(abs(D(7,:))));
end
