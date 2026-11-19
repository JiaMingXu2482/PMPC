% Step 2 offline prototype: physical beta-r envelope + dual-channel TTI.
% Loads the native Step-1 results, reconstructs beta/delta for plotting,
% evaluates tti_eval on the DLC80/FH80 trajectories, and draws iso-TTI maps.
addpath('pmpc_core','-begin');
addpath('nlcsnn','-begin');
root = fileparts(mfilename('fullpath'));
outdir = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
if ~isfolder(outdir), mkdir(outdir); end

cases = struct( ...
    'name',   {'dlc80','fh80'}, ...
    'mat',    {fullfile(outdir,'s1_base_dlc80.mat'), fullfile(outdir,'s1_base_fh80.mat')}, ...
    'maneuver', {1,4}, ...
    'horizon', {struct('Ts',0.1,'Np',10,'Nc',5), struct('Ts',0.05,'Np',12,'Nc',6)}, ...
    'mu',     {0.4,0.9});

for ic = 1:numel(cases)
    c = cases(ic);
    S = load(c.mat);
    D = S.D; t = S.t(:).';
    if size(D,1) > size(D,2), D = D.'; end

    P = pmpc_init(c.maneuver, 1, c.horizon);
    [beta,delta,delta_dot] = reconstruct_inputs(D,t,c.maneuver,c.mu,P);

    phi = D(3,:); pp = D(4,:); Vx = max(D(20,:),1); rr = D(21,:); s = D(6,:);
    N = numel(t);
    TTIv = nan(1,N); TTIyv = nan(1,N); TTIrv = nan(1,N);
    etav = nan(1,N); etayv = nan(1,N); rho0v = nan(1,N);
    for k = 1:N
        [TTIv(k),TTIyv(k),TTIrv(k),etav(k),etayv(k),rho0v(k)] = tti_eval( ...
            beta(k),rr(k),phi(k),pp(k),Vx(k),delta(k),delta_dot(k),c.mu,s(k),P);
    end

    fprintf('CASE %s: N=%d beta_max=%.3f deg r_max=%.2f deg/s TTI_min=%.3f s eta_max=%.3f rho0_max=%.3f\n', ...
        c.name,N,max(abs(rad2deg(beta))),max(abs(rad2deg(rr))),min(TTIv),max(etav),max(rho0v));

    % iso-TTI map at the critical sample (largest rho_static)
    [~,imax] = max(rho0v);
    beta_deg = rad2deg(beta); r_deg = rad2deg(rr);
    bhalf = max(4, 1.25*max(abs(beta_deg)));
    rhalf = max(10, 1.25*max(abs(r_deg)));
    bg = linspace(-bhalf,bhalf,61);   % beta [deg]
    rg = linspace(-rhalf,rhalf,61);   % r [deg/s]
    Tmap = nan(numel(rg),numel(bg));
    for j = 1:numel(rg)
        for i = 1:numel(bg)
            Tmap(j,i) = tti_eval(deg2rad(bg(i)),deg2rad(rg(j)),phi(imax),pp(imax), ...
                Vx(imax),delta(imax),delta_dot(imax),c.mu,s(imax),P);
        end
    end

    f1 = figure('Color','w','Position',[80 80 900 650]);
    ax = axes(f1); hold(ax,'on'); grid(ax,'on');
    levels = [0 0.1 0.2 0.3 0.4 0.5 0.7 0.9 1.0];
    contourf(ax,bg,rg,Tmap,levels,'LineColor',[0.25 0.25 0.25]);
    colormap(ax,flipud(turbo(numel(levels)-1)));
    cb = colorbar(ax); cb.Label.String = 'TTI [s]';
    clim(ax,[0 1]);
    hTr = plot(ax,beta_deg,r_deg,'k-','LineWidth',2.0,'DisplayName','trajectory');
    hS  = plot(ax,beta_deg(1),r_deg(1),'ko','MarkerFaceColor','g','MarkerSize',7,'DisplayName','start');
    hE  = plot(ax,beta_deg(end),r_deg(end),'ks','MarkerFaceColor','r','MarkerSize',7,'DisplayName','end');
    hC  = plot(ax,beta_deg(imax),r_deg(imax),'rp','MarkerFaceColor','m','MarkerSize',9,'DisplayName','critical');
    xlim(ax,[bg(1) bg(end)]); ylim(ax,[rg(1) rg(end)]);
    xlabel(ax,'\beta [deg]'); ylabel(ax,'r [deg/s]');
    title(ax,sprintf('%s: trajectory + iso-TTI (critical sample t=%.2fs)', ...
        upper(c.name),t(imax)));
    legend(ax,[hTr hS hE hC],'Location','best');
    exportgraphics(f1,fullfile(outdir,['s2_tti_phase_' c.name '.pdf']),'ContentType','vector');
    savefig(f1,fullfile(outdir,['s2_tti_phase_' c.name '.fig']));

    f2 = figure('Color','w','Position',[80 80 900 500]);
    ax = axes(f2); hold(ax,'on'); grid(ax,'on');
    plot(ax,t,etav,'b-','LineWidth',1.5,'DisplayName','\eta (composite)');
    plot(ax,t,etayv,'r--','LineWidth',1.2,'DisplayName','\eta_{yaw}');
    plot(ax,t,min(TTIv,1),'k:','LineWidth',1.0,'DisplayName','TTI [s]');
    xlabel(ax,'t [s]'); ylabel(ax,'\eta / TTI');
    title(ax,[upper(c.name) ': TTI / \eta time history']);
    legend(ax,'Location','best');
    exportgraphics(f2,fullfile(outdir,['s2_tti_time_' c.name '.pdf']),'ContentType','vector');
    savefig(f2,fullfile(outdir,['s2_tti_time_' c.name '.fig']));

    matOut = struct('t',t,'beta',beta,'r',rr,'phi',phi,'p',pp,'Vx',Vx, ...
        'delta',delta,'delta_dot',delta_dot,'s',s,'mu',c.mu, ...
        'TTI',TTIv,'TTI_yaw',TTIyv,'TTI_roll',TTIrv,'eta',etav,'eta_yaw',etayv,'rho0',rho0v);
    save(fullfile(outdir,['s2_tti_diag_' c.name '.mat']),'-struct','matOut');
end
fprintf('S2_TTI_PROTO_DONE\n');

function [beta,delta,delta_dot] = reconstruct_inputs(D,t,maneuver,mu,P)
% Reconstruct beta/delta for the offline prototype.
% beta: measured-r-driven 2-DOF/Fiala sideslip observer
%       dVy/dt = (Fyf(alpha_f)*cos(delta) + Fyr(alpha_r))/m - Vx*r_meas
%       beta = Vy/Vx.  r is the measured yaw rate, so the observer does not
%       integrate a free-running yaw model and does not drift like ay-only
%       integration.
% delta: DLC uses the logged SW command / isw; FH uses the CarSim steer table.
V = P.vehicle;
SW = D(19,:);
Vx = max(D(20,:),1); rr = D(21,:);
Fz_f = V.m*V.g*V.lr/V.L;
Fz_r = V.m*V.g*V.lf/V.L;

if maneuver == 4
    parfile = 'D:/Program Files/CarSim2019.0/CarSim2019.0_Data/Results/Run_81631180-fa65-4272-a318-93dc477b6e33/Run_all.par';
    [tt,ss] = read_steer_table(parfile);
    sw = interp1(tt,ss,min(max(t,tt(1)),tt(end)),'linear');
    delta = deg2rad(sw/V.isw);
else
    delta = deg2rad(SW/V.isw);
end
delta_dot = gradient(delta,t);

N = numel(t);
beta = zeros(1,N);
for k = 1:N
    if k == 1
        b = 0;
    else
        b = beta(k-1);
    end
    af = b + V.lf*rr(k)/Vx(k) - delta(k);
    ar = b - V.lr*rr(k)/Vx(k);
    Fyf = fiala_local(af, abs(V.CafHat), mu, Fz_f);
    Fyr = fiala_local(ar, abs(V.CarHat), mu, Fz_r);
    dVy = (Fyf*cos(delta(k)) + Fyr)/V.m - Vx(k)*rr(k);
    if k == 1
        dtk = t(1);
    else
        dtk = t(k) - t(k-1);
    end
    if dtk <= 0, dtk = 0.01; end
    beta(k) = b + dtk*dVy/Vx(k);
end
end

function Fy = fiala_local(alpha, C, mu, Fz)
a = min(max(alpha, -1.45), 1.45);
tt = tan(a);
C = max(abs(C), 1); Fz = max(Fz, 1); mu = max(mu, 1e-3);
tsl = 3*mu*Fz/C;
if abs(tt) < tsl
    Fy = -C*tt + (C^2/(3*mu*Fz))*tt*abs(tt) - (C^3/(27*(mu*Fz)^2))*tt^3;
else
    Fy = -sign(tt)*mu*Fz;
end
end

function [tt,ss] = read_steer_table(parfile)
txt = fileread(parfile);
lines = regexp(txt,'\r?\n','split');
i0 = find(contains(lines,'STEER_SW_TABLE'),1);
assert(~isempty(i0),'STEER_SW_TABLE not found');
i1 = i0 + find(contains(lines(i0+1:end),'ENDTABLE'),1);
tab = lines(i0+1:i1-1);
tt = nan(numel(tab),1); ss = nan(numel(tab),1);
for k = 1:numel(tab)
    v = sscanf(strrep(tab{k},',',' '),'%f %f');
    if numel(v)==2, tt(k)=v(1); ss(k)=v(2); end
end
ok = isfinite(tt) & isfinite(ss);
tt = tt(ok); ss = ss(ok);
[tt,ia] = unique(tt,'stable'); ss = ss(ia);
end
