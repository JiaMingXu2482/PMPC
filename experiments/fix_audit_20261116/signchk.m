for c={'P1_uni_hold','P2_uni_exp','Q1_hold','Q2_uni_exp'}
  S=load(['results/' c{1} '.mat']); D=S.D; t=reshape(S.t,1,[]); k=t>=1;
  md=D(7,k); act=md(abs(md)>200);
  fprintf('%-13s Md_cmd: 正占比%5.1f%% 负占比%5.1f%% | 活跃帧(|Md|>200)中 正%5.1f%% | 均值%7.0f\n', ...
    c{1}, 100*mean(md>0), 100*mean(md<0), 100*mean(act>0), mean(md));
end
