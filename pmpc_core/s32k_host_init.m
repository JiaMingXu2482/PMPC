function out = s32k_host_init(which_item)
%S32K_HOST_INIT  Compile-time host initializer for coder.const in pmpc_s32k_step.
[Pd,R,~,~] = pmpc_init(1,1,[],0.40);
Pd.M.Q_norm = [0;0;10;0;50;20;0];
Pd.M.R_norm = [100;200;0.1];
Pd.M.slack_w = 2000*ones(4,1);
Pd.M.Wb = 10; Pd.M.tau_d = 1e-4;
switch which_item
    case 'P'
        out = to_single_struct(Pd);
    case 'W'
        out = single(R);
    case 'net'
        out = to_single_struct(fwd_weights_m());
    otherwise
        error('s32k_host_init: unknown item');
end
end

function s = to_single_struct(d)
fn = fieldnames(d); s = struct();
for k = 1:numel(fn)
    v = d.(fn{k});
    if isstruct(v)
        s.(fn{k}) = to_single_struct(v);
    elseif isnumeric(v)
        s.(fn{k}) = single(v);
    else
        s.(fn{k}) = v;
    end
end
end
