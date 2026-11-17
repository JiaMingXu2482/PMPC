for c={'cur0A','cur16A','Q1_hold'}
  f=['results/' c{1} '.mat'];
  if ~isfile(f), fprintf('%-8s 缺\n',c{1}); continue; end
  S=load(f); D=S.D; t=reshape(S.t,1,[]); k=t>=1;
  p=D(4,k); md=D(6,k);      % p [rad/s], Md_actual [N·m]
  sel = abs(p)>0.05;        % 只在侧倾速度明显时估计，避免除小
  if ~any(sel), fprintf('%-8s 无有效样本\n',c{1}); continue; end
  cp = -md(sel)./p(sel);    % 注意符号：A(4,7)<0，故 Md_pass = +C*p
  cp2 = -md(sel)./p(sel);
  % 用最小二乘 Md = Kcp * p 更稳
  K = (p(sel)*md(sel)')/(p(sel)*p(sel)');
  r2 = 1 - sum((md(sel)-K*p(sel)).^2)/sum((md(sel)-mean(md(sel))).^2);
  fprintf('%-8s n=%3d  K(LSQ)=%9.0f N·m·s/rad  中位比=%9.0f  R2=%.3f  |p|max=%.3f\n', ...
     c{1}, sum(sel), K, median(cp2), r2, max(abs(p)));
end
