for c={'fh_nc','fh_tau50','fh70_nc','ctau_nc'}
  try, a=load(['results/' c{1} '.mat']); catch, continue; end
  D=a.D; t=a.t; k=t>=1;
  mdc=D(7,k); mhi=D(9,k); mlo=D(8,k);
  pos=(mdc-mlo)./max(mhi-mlo,eps);
  fprintf('%-10s  n=%3d  pos中位=%.2f  >0.95:%4.1f%%  <0.05:%4.1f%%  贴界合计:%4.1f%%  wl中位=%.3g\n', ...
     c{1}, sum(k), median(pos), 100*mean(pos>0.95), 100*mean(pos<0.05), ...
     100*mean(pos>0.95|pos<0.05), median(D(27,k)));
end
