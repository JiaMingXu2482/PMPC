function [ctrl, opts] = paper_controller_cfg(controller_id, opts)
%PAPER_CONTROLLER_CFG  Single source of truth for paper Controllers A / B / C.
%   Maps paper controller label ('A' | 'B' | 'C', or legacy aliases
%   'c1'/'base' -> A, 'c2s' -> B, 'a' -> C) onto the shared PMPC core switches.
%   All three controllers use ctrl=1 and differ only in the R_Mz risk schedule.
if nargin < 2 || isempty(opts), opts = struct(); end
ctrl = 1;
switch upper(strtrim(char(controller_id)))
    case {'A','C1','BASE'}
        % Controller A: fixed-weight baseline (eta_A == 0)
        opts.tti_on     = false;
        opts.tti_static = false;
    case {'B','C2','C2S'}
        % Controller B: static three-term envelope adaptive + SymLPF30 (identical mapping/filter to C)
        opts.tti_on      = true;
        opts.tti_static  = true;
        opts.tti_smooth  = 0;
        opts.tti_lpf_tau = 0.030;
        opts.kappa       = 1;
    case {'C','PROP','A_V26'}
        % Controller C: proposed coupled 4-state nonlinear Fiala TTI (Md=0) + Lin + SymLPF30
        opts.tti_on      = true;
        opts.tti_static  = false;
        opts.tti_smooth  = 0;
        opts.tti_lpf_tau = 0.030;
        opts.tti_md_mode = 1;
        opts.tti_tau     = 0.20;
        opts.kappa       = 1;
    otherwise
        error('paper_controller_cfg: unknown controller_id ''%s'' (expected A, B, or C)', char(controller_id));
end
end
