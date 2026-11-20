% v17 Step 3 discriminant: same (beta,r) point, radial vs tangential steering.
% Four-state coupled TTI, offline horizon T_horizon=1.0 s.
addpath('pmpc_core','-begin');
root=fileparts(mfilename('fullpath'));
outdir=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
if ~isfolder(outdir), mkdir(outdir); end

P=pmpc_init(4,1,struct('Ts',0.05,'Np',12,'Nc',6));
V=P.vehicle; mu=0.9; Vx=80/3.6;
beta0=0.08; r0=0; phi0=0; p0=0; s0=0; H=1.0;
delta_rad=0.10; delta_tan=0.00;
[Tr,Tyr,Trr,er,eyr,rhor]=tti_eval(beta0,r0,phi0,p0,Vx,delta_rad,mu,s0,P,H);
[Tt,Tyt,Trt,et,eyt,rhot]=tti_eval(beta0,r0,phi0,p0,Vx,delta_tan,mu,s0,P,H);
dt= Tt-Tr;
gate = (dt>=0.15) && (er>=0.50) && (et<=0.10) && (Tr<=0.50) && (Tt>=0.90);
fprintf('S3V17_CASE mu=%.2f V=%.3f beta0=%.4f rad r0=%.3f T_h=%.2f\n', ...
    mu,Vx*3.6,beta0,r0,H);
fprintf('S3V17_RADIAL d=%.2f TTI=%.3f Tyaw=%.3f Troll=%.3f eta=%.3f\n', ...
    delta_rad,Tr,Tyr,Trr,er);
fprintf('S3V17_TANGENT d=%.2f TTI=%.3f Tyaw=%.3f Troll=%.3f eta=%.3f\n', ...
    delta_tan,Tt,Tyt,Trt,et);
fprintf('S3V17_GATE dt=%.3f eta_r=%.3f eta_t=%.3f gate=%d\n',dt,er,et,gate);
if gate, fprintf('S3V17_GATE_PASS\n'); else, fprintf('S3V17_GATE_FAIL\n'); end

% Steering sweep at the same operating point.
dg=linspace(-0.12,0.12,25); Tg=zeros(size(dg)); Eg=Tg;
for i=1:numel(dg)
    [Tg(i),~,~,Eg(i)]=tti_eval(beta0,r0,phi0,p0,Vx,dg(i),mu,s0,P,H);
end

f=figure('Color','w','Position',[80 80 1100 650]);
subplot(1,2,1);
bar([Tr er; Tt et]);
set(gca,'XTickLabel',{'TTI [s]','eta'});
ylabel('value'); grid on;
legend({'radial','tangential'},'Location','best');
title('direction discriminant');
subplot(1,2,2);
plot(rad2deg(dg),Tg,'o-','LineWidth',1.2); grid on;
xlabel('\delta [deg]'); ylabel('TTI [s]'); title('TTI vs held steering');
exportgraphics(f,fullfile(outdir,'s3_discriminant_v17.pdf'),'ContentType','vector');
savefig(f,fullfile(outdir,'s3_discriminant_v17.fig'));

fid=fopen(fullfile(outdir,'logs','v17_discriminant.md'),'w');
fprintf(fid,'# v17 Step 3 discriminant\n\n');
fprintf(fid,'- mu=%.2f, V=%.3f km/h, beta0=%.6f rad, r0=%.3f, T_horizon=%.2f s\n\n',mu,Vx*3.6,beta0,r0,H);
fprintf(fid,'| case | delta | TTI | TTI_yaw | TTI_roll | eta | rho0 |\n|---|---|---|---|---|---|---|\n');
fprintf(fid,'| radial | %.3f | %.4f | %.4f | %.4f | %.4f | %.4f |\n',delta_rad,Tr,Tyr,Trr,er,rhor);
fprintf(fid,'| tangential | %.3f | %.4f | %.4f | %.4f | %.4f | %.4f |\n',delta_tan,Tt,Tyt,Trt,et,rhot);
fprintf(fid,'\n- dt=%.4f (>=0.15), eta_radial=%.4f (>=0.50), eta_tangential=%.4f (<=0.10)\n',dt,er,et);
if gate, st='PASS'; else, st='FAIL'; end
fprintf(fid,'- **Gate: %s**\n',st);
fclose(fid);
if ~gate, error('S3V17_GATE_FAIL'); end
