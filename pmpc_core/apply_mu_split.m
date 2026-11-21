function params = apply_mu_split(params,meas) %#codegen
%APPLY_MU_SPLIT  Scale tyre/road friction from mu1 to mu_after at meas.X>=mu_split_x.
%   params.road.mu is the current base (mu1 on the first call).  Dividing the
%   target by the current value makes the operation idempotent: calling it
%   again after the crossing leaves the fields unchanged.
if isfinite(params.M.mu_split_x) && isfinite(params.M.mu_after) && ...
        meas.X >= params.M.mu_split_x
    s = params.M.mu_after / max(params.road.mu,1e-6);
    params.road.mu   = params.road.mu   * s;
    params.vehicle.mu= params.vehicle.mu* s;
    params.tireF.mu  = params.tireF.mu  * s;
    params.tireR.mu  = params.tireR.mu  * s;
    params.tireF.mq  = params.tireF.mq  * s;
    params.tireR.mq  = params.tireR.mq  * s;
end
end
