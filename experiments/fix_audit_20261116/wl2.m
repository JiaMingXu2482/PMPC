for c={'P1_uni_hold','P2_uni_exp','P5_nu32_Rraw','Q1_hold','Q2_uni_exp','S3_uni_rel'}
  f=['results/' c{1} '.mat'];
  if ~isfile(f), continue; end
  S=load(f); D=S.D; t=S.t; k=t>=1;
  fprintf('%-14s wl中位%6.1f 最小%6.1f | LTR峰%.3f | Md峰%6.0f | Mz峰%6.0f | 贴界%%%5.1f\n', ...
    c{1}, median(D(27,k)), min(D(27,k)), max(abs(D(5,k))), ...
    max(abs(D(6,k))), max(abs(D(18,k))), 100*mean( (D(7,k)-D(8,k))./max(D(9,k)-D(8,k),eps) < 0.05 ));
end
