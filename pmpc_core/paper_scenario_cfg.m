function opts = paper_scenario_cfg(scenario, mu, cargo, opts)
%PAPER_SCENARIO_CFG  Single source of truth for paper DLC / FishHook scenario weights.
%   Guarantees Controllers A, B, and C share identical Q_norm, R_norm, slack_w,
%   actuator time constants, and preview settings within each scenario.
if nargin < 4 || isempty(opts), opts = struct(); end
switch lower(strtrim(char(scenario)))
    case 'dlc'
        opts.Q_norm        = [0;0;10;0;50;20;0];
        opts.R_norm        = [100;200;0.1];
        opts.slack_w       = 2000*ones(4,1);
        opts.Wb            = 10;
        opts.tau_d         = 1e-4;
        opts.preview_L     = 0;
        opts.preview_alpha = 0;
        if nargin >= 2 && isfinite(mu)
            opts.mu = mu;
        end
    case 'fh'
        opts.Q_norm        = [0;10;40;0;0;0;0];
        opts.R_norm        = [0.1;500;50];
        opts.slack_w       = [100;100;1e4;1e-3];
        opts.tau_d         = 1e-4;
        opts.preview_L     = 0;
        opts.preview_alpha = 0;
        opts.afs_on        = false;
        if nargin >= 2 && isfinite(mu)
            opts.mu = mu;
        else
            opts.mu = 0.90;
        end
        if nargin >= 3 && isfinite(cargo)
            opts.cargo = cargo;
        end
    otherwise
        error('paper_scenario_cfg: unknown scenario ''%s'' (expected ''dlc'' or ''fh'')', char(scenario));
end
end
