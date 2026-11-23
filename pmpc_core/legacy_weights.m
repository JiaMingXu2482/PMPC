function [varargout] = legacy_weights(mode, varargin) %#codegen
%LEGACY_WEIGHTS  Archived/historical controller weight & slack scheduling modes.
%   Separated from pmpc_step.m so the paper Controller A/B/C path stays clean.
%   Modes:
%     'ced_m2_gate' : CED-PMPC M2(b,c) capability-deficit DYC box gate
%     'c6_qr'       : Zhao-2026 (controller==4) two-parameter dynamic Q/R scaling
%     'slack'       : Slack weight scheduling (controller 1/2/3 + margin_mode + ced_m2)

switch mode
    case 'ced_m2_gate'
        c = varargin{1}; p = varargin{2}; P = varargin{3}; state = varargin{4}; Np = varargin{5};
        if isfield(P.M,'ced_m2') && P.M.ced_m2
            Kd = coder.const(numel(state.plan)/3);
            u0 = state.plan;
            u0(2:3:end) = 0;                       % 关掉差动制动
            ddef = -1e3;
            for jj = 1:Np
                rows=(jj-1)*7+(1:7);
                ur=(min(jj,Kd)-1)*3+(1:3);
                l0 = c.Hr(1,:)*(p.y(rows)+p.Y(rows,:)*u0) + ...
                     c.Or(1,:)*(p.Ut(ur)+p.AI(ur,:)*u0);
                ddef = max(ddef, (abs(l0) - P.M.kappa_m*0.8)/0.8);
            end
            sig = 1/(1+exp(-ddef/P.M.delta_s));
            cmn = 0.0;
            if isfield(P.M,'cap_min') && isfinite(P.M.cap_min), cmn = P.M.cap_min; end
            capscale = min(max(cmn + (1-cmn)*sig,0),1);
            c.umax(2) = c.umax(2)*capscale;
            c.umin(2) = c.umin(2)*capscale;
        end
        varargout{1} = c;

    case 'c6_qr'
        c = varargin{1}; P = varargin{2}; Qn = varargin{3}; Rn = varargin{4};
        Fz_ = max(c.Fz(:),0); Fzt = sum(Fz_);
        if Fzt>1e-6, ltr_z = (Fz_(1)+Fz_(2)-Fz_(3)-Fz_(4))/Fzt; else, ltr_z = 0; end
        mu_  = P.vehicle.mu;
        bB   = 0.7426*mu_ - 0.0002;                 % Eq.57 b
        Sb   = 0.8*max(bB,1e-6);                    % 内边界 0.8x
        beta_ = atan2(c.zeta(1), max(c.v,0.5));
        Si_  = abs(beta_);
        S1_  = Sb;  S2_ = max(bB, Sb+1e-6);
        if Si_ <= S1_
            kap = 1 - Si_/max(S1_,1e-6);
        else
            kap = (S1_ - Si_)/max(S2_ - S1_, 1e-6);
        end
        kap  = min(max(kap, -2), 1);
        gam  = 1/(1+exp(-15*(kap+0.5)));            % gamma(kappa)
        eta  = 2.3862*(exp(min(abs(ltr_z),1.5)-0.65) - 1);
        eta  = min(max(eta,0),1);                   % eta(LTR)
        zet  = double(abs(ltr_z) > 0.65);           % zeta(LTR)
        fl = 1.0; if isfield(P.M,'c6_floor') && isfinite(P.M.c6_floor), fl = P.M.c6_floor; end
        f1 = max((1-eta)*gam,     fl);              % Q_Y,phi 组
        f2 = max((1-eta)*(1-gam), fl);              % Q_phidot,beta 组
        f4 = max(1-gam,           fl);              % R_delta
        f5 = max(gam,             fl);              % R_Mz
        f6 = max(1-zet,           fl);              % R_Md
        Qn(3) = f1 * Qn(3);                         % phi
        Qn(5) = f1 * Qn(5);                         % ey
        Qn(6) = f1 * Qn(6);                         % epsi
        Qn(4) = f2 * Qn(4);                         % p
        Qn(1) = f2 * Qn(1);                         % Vy (beta 代理)
        Rn(1) = f4 * Rn(1);                         % delta
        Rn(2) = f5 * Rn(2);                         % Delta Mz
        Rn(3) = f6 * Rn(3);                         % Delta Md
        varargout{1} = Qn;
        varargout{2} = Rn;

    case 'slack'
        c = varargin{1}; P = varargin{2}; residual = varargin{3};
        K = varargin{4}; N = varargin{5}; F = varargin{6}; rho_g = varargin{7};
        EPS_R_REF = deg2rad(1); EPS_A_REF = deg2rad(1);
        EPS_LTR_REF = 0.1; EPS_E_REF = 0.1;
        margin=[-max(residual(6*K+4*N+1:6*K+10*N));-max(residual(6*K+(1:4*N)))];
        m_LTR=-max(residual(6*K+4*N+1:6*K+6*N));
        m_env=-max(residual(6*K+6*N+1:6*K+10*N));
        if isfield(P.M,'w_fixed') && P.M.w_fixed
            margin=-ones(2,1); m_LTR=-1; m_env=-1;
        end
        if isfield(P.M,'margin_mode') && P.M.margin_mode==2
            margin=[-max(residual(6*K+4*N+1:6*K+4*N+2));-max(residual(6*K+(1:4)))];
            m_LTR=-max(residual(6*K+4*N+1:6*K+4*N+2));
            m_env=-max(residual(6*K+6*N+1:6*K+6*N+4));
        elseif isfield(P.M,'margin_mode') && P.M.margin_mode==3
            x0=c.zeta(1:7); u0=c.zeta(8:10);
            r_stab=[(c.Hsh(1:2,:)*x0-c.Gsh(1:2))/EPS_R_REF; ...
                    (c.Hsh(3:4,:)*x0-c.Gsh(3:4))/EPS_A_REF];
            r_ltr=(c.Hr*x0+c.Or*u0-c.Gr)/EPS_LTR_REF;
            r_env=(c.Henv*x0-c.Genv-c.kapNode(1)*c.gkap)/EPS_E_REF;
            margin=[-max(r_ltr);-max(r_stab)];
            m_LTR=-max(r_ltr);
            m_env=-max(r_env);
        end
        if P.M.controller==3
            w2=P.M.w2_max;
            if margin(2)>0
                w2=min(max(F/margin(2),1),P.M.w2_max);
            end
            slack=max(-margin(2),0);
            S=F+w2*slack+rho_g*slack^2;
            w1=P.M.w1_max;
            if m_LTR>0
                w1=min(max(S/m_LTR,1),P.M.w1_max);
            end
            we=P.M.w1_max;
            if m_env>0
                we=min(max(S/m_env,1),P.M.w1_max);
            end
            wr=w2; wa=w2; wl=w1;
            if isfield(P.M,'w_env') && isfinite(P.M.w_env), we=P.M.w_env; end
        else
            wr=P.M.slack_w(1); wa=P.M.slack_w(2);
            wl=P.M.slack_w(3); we=P.M.slack_w(4);
            if P.M.controller==2
                rho_z=func_ZengRho(c.v,P.vehicle.mu,c.delta, ...
                    atan2(c.zeta(1),max(c.v,0.5)),c.zeta(2),P.vehicle.g, ...
                    P.M.rho_I0,P.M.rho_dI);
                wr=wr*rho_z;
            end
        end
        if isfield(P.M,'ced_m2') && P.M.ced_m2
            rho_y = P.M.ced_ratio_yaw;
            rho_e = P.M.ced_ratio_env;
            if wl < 1, wl = 1; end
            wr = wl/rho_y;
            wa = wl/rho_y;
            we = wl/rho_e;
        end
        varargout{1} = wr;
        varargout{2} = wa;
        varargout{3} = wl;
        varargout{4} = we;
        varargout{5} = margin;
    otherwise
        error('legacy_weights: unknown mode');
end
end
