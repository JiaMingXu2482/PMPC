function [Qn, Rn, eta_raw, eta_app] = schedule_weights(c, P, do_upd, ~) %#codegen
%SCHEDULE_WEIGHTS  Paper Controller A / B / C state and control weight scheduling (Route II).
%   Controller A (Fixed-Weight Baseline): tti_on=false        -> Rn(1)=R_delta0, Rn(2)=R_Mz0
%   Controller B (Static Envelope)      : tti_on=true, static -> Lin + SymLPF30 (tau_lpf = 0.030 s)
%   Controller C (Coupled TTI)          : tti_on=true, ~static-> Lin + SymLPF30 (tau_lpf = 0.030 s, Md = 0)
%   Controllers B and C share identical linear mapping & symmetric 30 ms 1st-order LPF.

if nargin < 3, do_upd = true; end

Qn = P.M.Q_norm(:);
Rn = P.M.R_norm(:);
eta_raw = 0;
eta_app = 0;

persistent eta_prev
if isempty(eta_prev)
    eta_prev = 0;
end

if isfield(P.M,'tti_on') && P.M.tti_on
    assert(P.M.controller == 1, 'schedule_weights: TTI/static mode requires M.controller == 1');
    kap_tti = 1;
    if isfield(P.M,'kappa') && isfinite(P.M.kappa), kap_tti = P.M.kappa; end
    if isfield(P.M,'tti_static') && P.M.tti_static
        % Controller B: static three-term ratio (Eq. 27), no forward integration.
        rho0_t = rho0_static(c,P);
        rho_i0 = 0.70;
        rho_di = 0.30;
        if isfield(P.M,'tti_rho_I0') && isfinite(P.M.tti_rho_I0), rho_i0 = P.M.tti_rho_I0; end
        if isfield(P.M,'tti_rho_dI') && isfinite(P.M.tti_rho_dI), rho_di = P.M.tti_rho_dI; end
        u_raw = min(max((rho0_t - rho_i0)/rho_di,0),1);
    else
        % Controller C: coupled 4-state nonlinear Fiala TTI forward integration (Md=0 default).
        beta_t = atan2(c.zeta(1), max(c.v,0.5));
        sm_t = 0; if isfield(P.M,'tti_smooth') && isfinite(P.M.tti_smooth), sm_t = double(P.M.tti_smooth); end
        tau_t = 0.20; if isfield(P.M,'tti_tau') && isfinite(P.M.tti_tau), tau_t = P.M.tti_tau; end
        Th_t = 1.0; if isfield(P.M,'tti_horizon') && isfinite(P.M.tti_horizon), Th_t = P.M.tti_horizon; end
        md_mode = 1; if isfield(P.M,'tti_md_mode') && isfinite(P.M.tti_md_mode), md_mode = round(double(P.M.tti_md_mode)); end
        [~,~,~,u_raw] = tti_eval(beta_t,c.zeta(2),c.zeta(3),c.zeta(4), ...
            c.v,c.delta,P.vehicle.mu,c.zeta(7),P,sm_t,tau_t,Th_t,md_mode);
    end

    eta_raw = u_raw;

    tau_lpf = 0.030;
    if isfield(P.M,'tti_lpf_tau') && isfinite(P.M.tti_lpf_tau), tau_lpf = double(P.M.tti_lpf_tau); end
    if tau_lpf > 0
        a_lpf = exp(-P.M.Ts_exec / tau_lpf);
        eta_app = a_lpf * eta_prev + (1 - a_lpf) * eta_raw;
    else
        eta_app = eta_raw;
    end
    eta_app = min(max(eta_app, 0), 1);
    if do_upd
        eta_prev = eta_app;
    end

    Rn(1) = Rn(1) * 10^(+kap_tti*eta_app);
    Rn(2) = Rn(2) * 10^(-kap_tti*eta_app);
end
end
