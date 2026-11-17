for c={'Q1_hold','Q2_uni_exp','S3_uni_rel','Q3_nu_exp'}
  f=['results/' c{1} '.mat'];
  if ~isfile(f), fprintf('%-12s 缺文件\n',c{1}); continue; end
  S=load(f); D=S.D; t=S.t; k=t>=1;
  wl=D(27,k); wr=D(26,k); ltr=D(5,k);
  fprintf('%-12s wl: 中位%8.1f 均值%8.1f 最小%6.1f 最大%8.1f | wl<10 占比 %4.1f%% | LTR峰值 %.3f 超0.8占比 %4.1f%%\n', ...
    c{1}, median(wl), mean(wl), min(wl), max(wl), 100*mean(wl<10), max(abs(ltr)), 100*mean(abs(ltr)>0.8));
end
