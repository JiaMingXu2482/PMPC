% Step 3 discriminant gate: same (beta,r) initial point, radial vs tangential.
addpath('pmpc_core','-begin');
root = fileparts(mfilename('fullpath'));
outdir = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
if ~isfolder(outdir), mkdir(outdir); end

P = pmpc_init(4,1,struct('Ts',0.05,'Np',12,'Nc',6));
V = P.vehicle; g = V.g;
mu = 0.9; Vx = 80/3.6;
Fz_r = V.m*g*V.lf/V.L;
a_lim = 0.85*atan(3*mu*Fz_r/abs(V.CarHat));
r_lim = 0.85*mu*g/Vx;
beta0 = 0.4*a_lim;
r0 = 0; phi0 = 0; p0 = 0; s0 = 0;

% Same phase-plane point, different initial steering => different phase velocity.
delta_rad = 0.10;   % pushes beta toward the +boundary
delta_tan = 0.00;   % steering neutral: trajectory stays away from boundary
[Tr,Tyr,Trr,er,eyr,rhor] = tti_eval(beta0,r0,phi0,p0,Vx,delta_rad,0,mu,s0,P);
[Tt,Tyt,Trt,et,eyt,rhot] = tti_eval(beta0,r0,phi0,p0,Vx,delta_tan,0,mu,s0,P);

dt_composite = Tt - Tr;
dt_yaw       = Tyt - Tyr;
drho         = abs(rhor-rhot);
gate_rho  = drho <= 1e-3;
gate_comp = (er >= 0.50) && (et <= 0.10) && (dt_composite >= 0.15);
gate_yaw  = (eyr >= 0.50) && (eyt <= 0.10) && (dt_yaw >= 0.15);
gate = gate_rho && gate_comp && gate_yaw;

fprintf('S3_CASE mu=%.2f V=%.3f km/h beta0=%.6f rad r0=%.3f\n',mu,Vx*3.6,beta0,r0);
fprintf('S3_RADIAL delta=%.3f TTI=%.4f TTI_yaw=%.4f TTI_roll=%.4f eta=%.4f eta_yaw=%.4f rho0=%.6f\n', ...
    delta_rad,Tr,Tyr,Trr,er,eyr,rhor);
fprintf('S3_TANGENT delta=%.3f TTI=%.4f TTI_yaw=%.4f TTI_roll=%.4f eta=%.4f eta_yaw=%.4f rho0=%.6f\n', ...
    delta_tan,Tt,Tyt,Trt,et,eyt,rhot);
fprintf('S3_GATE rho_diff=%.6g comp_dt=%.4f yaw_dt=%.4f rho=%d comp=%d yaw=%d\n', ...
    drho,dt_composite,dt_yaw,gate_rho,gate_comp,gate_yaw);
if gate
    fprintf('S3_GATE_PASS\n');
else
    fprintf('S3_GATE_FAIL\n');
end

% ---- trajectories for the figure (same 2-DOF/Fiala model) ----
[br,rr] = traj_2dof(beta0,r0,delta_rad,0,mu,Vx,V,P);
[bt,rt] = traj_2dof(beta0,r0,delta_tan,0,mu,Vx,V,P);

% envelope rho_static=1 on a beta-r grid
bg = linspace(-12,12,161); rg = linspace(-30,30,161);
RHO = zeros(numel(rg),numel(bg));
for j=1:numel(rg)
    for i=1:numel(bg)
        ar = deg2rad(bg(i)) - V.lr*deg2rad(rg(j))/Vx;
        RHO(j,i) = max(abs(ar)/a_lim, abs(deg2rad(rg(j)))/r_lim);
    end
end

f = figure('Color','w','Position',[80 80 1000 650]);
ax1 = subplot(1,2,1); hold(ax1,'on'); grid(ax1,'on');
contour(ax1,bg,rg,RHO,[1 1],'k-','LineWidth',2);
h1=plot(ax1,rad2deg(br),rad2deg(rr),'r-','LineWidth',2.0,'DisplayName','radial (\delta=0.10)');
h2=plot(ax1,rad2deg(bt),rad2deg(rt),'b--','LineWidth',2.0,'DisplayName','tangential (\delta=0)');
plot(ax1,rad2deg(beta0),rad2deg(r0),'ko','MarkerFaceColor','g','MarkerSize',8,'DisplayName','start');
xlabel(ax1,'\beta [deg]'); ylabel(ax1,'r [deg/s]');
title(ax1,'same (\beta,r), different phase velocity');
legend(ax1,[h1 h2],'Location','best'); xlim(ax1,[-12 12]); ylim(ax1,[-30 30]);

ax2 = subplot(1,2,2); hold(ax2,'on'); grid(ax2,'on');
plot(ax2,1:numel(br),RHO_of(br,rr,Vx,a_lim,r_lim,V),'r-','LineWidth',2.0,'DisplayName','radial');
plot(ax2,1:numel(bt),RHO_of(bt,rt,Vx,a_lim,r_lim,V),'b--','LineWidth',2.0,'DisplayName','tangential');
yline(ax2,1,'k-','LineWidth',1.2,'HandleVisibility','off');
text(ax2,5,1.04,'\rho_{static}=1','FontSize',8);
xlabel(ax2,'step (0.01 s)'); ylabel(ax2,'\rho_{static}');
title(ax2,'static margin along trajectories');
legend(ax2,'Location','best');
exportgraphics(f,fullfile(outdir,'s3_discriminant.pdf'),'ContentType','vector');
savefig(f,fullfile(outdir,'s3_discriminant.fig'));

% ---- markdown report ----
fid = fopen(fullfile(outdir,'logs','s3_discriminant.md'),'w');
fprintf(fid,'# Step 3 discriminant gate\n\n');
fprintf(fid,'- mu = %.2f, V = %.3f km/h, beta0 = %.6f rad (%.3f deg), r0 = %.3f\n',mu,Vx*3.6,beta0,rad2deg(beta0),r0);
fprintf(fid,'- alpha_r_lim = %.6f rad, r_lim = %.6f rad/s\n\n',a_lim,r_lim);
fprintf(fid,'| case | delta | TTI | TTI_yaw | TTI_roll | eta | eta_yaw | rho0 |\n');
fprintf(fid,'|---|---|---|---|---|---|---|---|\n');
fprintf(fid,'| radial | %.3f | %.4f | %.4f | %.4f | %.4f | %.4f | %.6f |\n',delta_rad,Tr,Tyr,Trr,er,eyr,rhor);
fprintf(fid,'| tangential | %.3f | %.4f | %.4f | %.4f | %.4f | %.4f | %.6f |\n',delta_tan,Tt,Tyt,Trt,et,eyt,rhot);
fprintf(fid,'\n- rho_static diff = %.6g (<=1e-3: %d)\n',drho,gate_rho);
fprintf(fid,'- composite: eta_radial=%.4f (>=0.50), eta_tangential=%.4f (<=0.10), dt=%.4f (>=0.15): %d\n',er,et,dt_composite,gate_comp);
fprintf(fid,'- yaw-only : eta_radial=%.4f (>=0.50), eta_tangential=%.4f (<=0.10), dt=%.4f (>=0.15): %d\n',eyr,eyt,dt_yaw,gate_yaw);
if gate
    fprintf(fid,'\n**Gate: PASS**\n');
else
    fprintf(fid,'\n**Gate: FAIL**\n');
end
fclose(fid);

if ~gate
    error('S3_GATE_FAIL: see logs/s3_discriminant.md');
end

function rho = RHO_of(b,r,Vx,a_lim,r_lim,V)
ar = b - V.lr*r/Vx;
rho = max(abs(ar)/a_lim, abs(r)/r_lim);
end

function [b,r] = traj_2dof(b0,r0,delta0,delta_dot,mu,Vx,V,P)
%#ok<INUSD>
DT=0.01; N=100; b=zeros(1,N+1); r=zeros(1,N+1); b(1)=b0; r(1)=r0;
Fz_f=V.m*V.g*V.lr/V.L; Fz_r=V.m*V.g*V.lf/V.L;
for k=1:N
    d=delta0+delta_dot*k*DT;
    af=b(k)+V.lf*r(k)/Vx-d;
    ar=b(k)-V.lr*r(k)/Vx;
    Fyf=fiala(af,abs(V.CafHat),mu,Fz_f);
    Fyr=fiala(ar,abs(V.CarHat),mu,Fz_r);
    dVy=(Fyf*cos(d)+Fyr)/V.m - Vx*r(k);
    b(k+1)=b(k)+DT*dVy/Vx;
    r(k+1)=r(k)+DT*((V.lf*Fyf*cos(d)-V.lr*Fyr)/V.Iz);
end
end

function Fy=fiala(alpha,C,mu,Fz)
a=min(max(alpha,-1.45),1.45); tt=tan(a);
C=max(abs(C),1); Fz=max(Fz,1); mu=max(mu,1e-3);
tsl=3*mu*Fz/C;
if abs(tt)<tsl
    Fy=-C*tt+(C^2/(3*mu*Fz))*tt*abs(tt)-(C^3/(27*(mu*Fz)^2))*tt^3;
else
    Fy=-sign(tt)*mu*Fz;
end
end
