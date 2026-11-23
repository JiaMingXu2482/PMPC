function [Qn, Rn] = schedule_weights(c, P) %#codegen
%SCHEDULE_WEIGHTS  Paper Controller A / B / C state and control weight scheduling.
%   Controller A (Fixed-Weight Baseline): tti_on=false        -> Rn(2) = R_Mz0
%   Controller B (Static Envelope)      : tti_on=true, static -> Rn(2) = R_Mz0 * 10^(-kappa*eta_B(rho0))
%   Controller C (Coupled TTI)          : tti_on=true, ~static-> Rn(2) = R_Mz0 * 10^(-kappa*eta_C(TTI))

Qn = P.M.Q_norm(:);
Rn = P.M.R_norm(:);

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
        eta_s = min(max((rho0_t - rho_i0)/rho_di,0),1);
        Rn(2) = Rn(2) * 10^(-kap_tti*eta_s);
    else
        % Controller C: coupled 4-state nonlinear Fiala TTI forward integration.
        beta_t = atan2(c.zeta(1), max(c.v,0.5));
        sm_t = 0; if isfield(P.M,'tti_smooth') && isfinite(P.M.tti_smooth), sm_t = double(P.M.tti_smooth); end
        tau_t = 0.20; if isfield(P.M,'tti_tau') && isfinite(P.M.tti_tau), tau_t = P.M.tti_tau; end
        Th_t = 1.0; if isfield(P.M,'tti_horizon') && isfinite(P.M.tti_horizon), Th_t = P.M.tti_horizon; end
        [~,~,~,eta_t] = tti_eval(beta_t,c.zeta(2),c.zeta(3),c.zeta(4), ...
            c.v,c.delta,P.vehicle.mu,c.zeta(7),P,sm_t,tau_t,Th_t);
        Rn(2) = Rn(2) * 10^(-kap_tti*eta_t);
    end
end
end
