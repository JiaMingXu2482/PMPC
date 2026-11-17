for c={'fh_nc','ctau_nc'}
  a=load(['results/' c{1} '.mat']); D=a.D; t=a.t; k=t>=1;
  dMd=D(22,k); lim=D(23,k);
  r=abs(dMd)./max(abs(lim),eps);
  fprintf('%-9s  速率用满度 r=|dMz|/duMax: 中位 %.3f  均值 %.3f  r>0.9: %4.1f%%  r>0.99: %4.1f%%\n', ...
     c{1}, median(r), mean(r), 100*mean(r>0.9), 100*mean(r>0.99));
  fprintf('           duMax 中位 %.3g, |dMz| 中位 %.3g, |dMz| 峰值 %.3g\n', median(abs(lim)), median(abs(dMd)), max(abs(dMd)));
  % Md 命令的逐拍变化
  mdc=D(7,k); dm=abs(diff(mdc));
  fprintf('          |dMd_cmd| 中位 %.1f N·m, >1000: %4.1f%%\n', median(dm), 100*mean(dm>1000));
end
