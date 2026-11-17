a=load('results/fh_nc.mat'); D=a.D; t=a.t; k=t>=1;
mdc=D(7,k); mhi=D(9,k); mlo=D(8,k); mact=D(6,k);
rng=max(mhi-mlo);
fprintf('窗口 t>=1s, n=%d\n',sum(k));
fprintf('Md_cmd 相对力界的位置 (0=下界 1=上界):\n');
pos=(mdc-mlo)./max(mhi-mlo,eps);
fprintf('  pos 中位数 %.3f, 均值 %.3f\n',median(pos),mean(pos));
fprintf('  pos>0.95 (贴上界): %.1f%%\n',100*mean(pos>0.95));
fprintf('  pos<0.05 (贴下界): %.1f%%\n',100*mean(pos<0.05));
fprintf('  力界宽度 中位数 %.1f N·m (峰值 %.1f)\n',median(rng),max(rng));
fprintf('Md_actual/Md_cmd 跟踪: RMS err %.1f N·m (%.1f%% of peak)\n', ...
   sqrt(mean((mact-mdc).^2)), 100*sqrt(mean((mact-mdc).^2))/max(abs(mdc)));
% 力界宽度是否经常很窄（=无控制余量）
fprintf('力界宽度 / Md_cmd 峰值: 中位数 %.3f\n', median(rng)/max(abs(mdc)));
