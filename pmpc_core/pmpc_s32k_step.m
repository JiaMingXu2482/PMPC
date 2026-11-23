function [SW,Fdes,Tb,Icmd,Fd_act,I_act,stateNext] = pmpc_s32k_step(meas,state,delta_d,t,Temp_C,cmpD,cmpRD,I_hist) %#codegen
%PMPC_S32K_STEP  S32K144 single-precision 100 Hz controller + 4-corner GRU forward & bounds models.
%   Self-contained embedded entry point for NXP S32K144 (Cortex-M4F, 64 KB SRAM, 512 KB Flash):
%     - Full single-precision (float32) arithmetic -> hardware FPU, zero double soft-float calls
%     - Integrated 4-corner current dynamics (curr_dyn) + V22 E0 GRU forward damper model (fwd_mf)
%       + GRU force bounds (force_bounds_four) sharing ONE weight table (netF) and ONE hidden state
%     - Force-bounds preview disabled (preview_alpha = 0, current-step bounds only)
%     - 13x13 expm replaced by exact 7th-state decoupling + 6x6 4th-order Taylor (dt = Ts/4)
%     - Zero-copy Goldfarb-Idnani QP solver (s32k_qpkwik) with MaxIterations = 25 / 20
%     - Reftraj and GRU weights declared coder.const -> placed in Flash (.rodata), 0 B RAM

P = coder.const(s32k_const_params());
W = coder.const(s32k_const_reftraj());
netF = coder.const(s32k_const_netF());

% 1. 4-corner current dynamics + GRU forward damper model + GRU force bounds
%    Advances real damper state (10 x 1 ms substeps per 10 ms period), outputs actual 4-corner
%    damper force Fd_act [N] (CarSim compression +) and actual current I_act [A], plus force bounds.
[Flo,Fhi,F_at0,F_at16,Fd_act,I_act] = s32k_damper_and_bounds_four(netF,t,Temp_C,cmpD,cmpRD,I_hist);

% Feed internally computed forward-model damper force directly into MPC feedback
meas_in = meas;
meas_in.Fd = Fd_act;

% 2. 100 Hz Controller A step (6-arg call, no external pmpc_preview block)
[SW,Fdes,Tb,stateNext] = s32k_mpc_core(meas_in,W,P,Flo,Fhi,state,delta_d);

% 3. 4-corner linear current interpolation
Icmd = zeros(4,1,'single');
for cid = 1:4
    den = F_at16(cid) - F_at0(cid);
    if abs(den) > single(1e-6)
        ic = single(1.6) * (Fdes(cid) - F_at0(cid)) / den;
        Icmd(cid) = min(max(ic, single(0)), single(1.6));
    end
end
end

function [Flo,Fhi,F_at0,F_at16,Fd_act,I_act] = s32k_damper_and_bounds_four(netF,t,Temp_C,cmpD,cmpRD,I_cmd_prev) %#codegen
persistent st_h st_prev st_I x_prevs v_prevs a_filts step_cnt
if isempty(step_cnt)
    st_h = zeros(2,8,4,'single');
    st_prev = zeros(4,1,'single');
    st_I = zeros(4,1,'single');
    x_prevs = zeros(4,1,'single');
    v_prevs = zeros(4,1,'single');
    a_filts = zeros(4,1,'single');
    step_cnt = int32(0);
end
Flo = zeros(4,1,'single');
Fhi = zeros(4,1,'single');
F_at0 = zeros(4,1,'single');
F_at16 = zeros(4,1,'single');
Fd_act = zeros(4,1,'single');
I_act = zeros(4,1,'single');

dt_sub = single(0.001);
alpha_a = coder.const(single(1 - exp(-0.001 / 0.002)));
alpha_ir = coder.const(single(1 - exp(-0.001 / (0.010 / log(9)))));
alpha_if = coder.const(single(1 - exp(-0.001 / (0.019 / log(9)))));
n = netF.norm;
T_norm = (Temp_C - n.t_ref) / n.t_scale;
first_call = (step_cnt == int32(0));
step_cnt = int32(1);

for cid = 1:4
    x_now = n.x_ref - cmpD(cid);
    v_now = -cmpRD(cid);
    I_target = min(max(I_cmd_prev(cid), single(0)), single(1.6));

    if first_call
        x_prevs(cid) = x_now;
        v_prevs(cid) = v_now;
        a_filts(cid) = single(0);
    end

    x0 = x_prevs(cid);
    v0 = v_prevs(cid);
    dv_sub = (v_now - v0) * single(0.1);
    a_raw_sub = dv_sub / dt_sub;

    h = st_h(:,:,cid);
    p_I = st_prev(cid);
    i_act = st_I(cid);
    a_f = a_filts(cid);
    Fn = single(0);
    x_norm = (x_now - n.x_ref) / n.x_scale;
    v_norm = v_now / n.v_scale;
    a_norm = a_f / n.a_scale;

    % Advance 10 x 1 ms substeps of current dynamics (curr_dyn) + V22 E0 forward GRU (fwd_mf)
    for k = 1:10
        frac = single(k) * single(0.1);
        x_sub = x0 + frac * (x_now - x0);
        v_sub = v0 + frac * (v_now - v0);
        if first_call
            a_f = single(0);
        else
            a_f = (single(1) - alpha_a) * a_f + alpha_a * a_raw_sub;
        end
        if I_target > i_act
            i_act = i_act + alpha_ir * (I_target - i_act);
        else
            i_act = i_act + alpha_if * (I_target - i_act);
        end
        i_act = min(max(i_act, single(0)), single(1.6));

        x_norm = (x_sub - n.x_ref) / n.x_scale;
        v_norm = v_sub / n.v_scale;
        a_norm = a_f / n.a_scale;
        [Fn,h,p_I] = s32k_fwd_step(netF,x_norm,v_norm,a_norm,T_norm,i_act/single(1.6),h,p_I);
    end

    st_h(:,:,cid) = h;
    st_prev(cid) = p_I;
    st_I(cid) = i_act;
    x_prevs(cid) = x_now;
    v_prevs(cid) = v_now;
    a_filts(cid) = a_f;

    % Actual 4-corner damper force [N] (CarSim compression-positive sign) & actual current [A]
    Fd_act(cid) = -Fn * n.f_scale;
    I_act(cid) = i_act;

    % 0 A and 1.6 A trial bounds from the updated hidden state snapshot (h, p_I)
    f0 = -s32k_trial_mean(netF,x_norm,v_norm,a_norm,T_norm,single(0),h,p_I);
    f16 = -s32k_trial_mean(netF,x_norm,v_norm,a_norm,T_norm,single(1),h,p_I);
    F_at0(cid) = f0;
    F_at16(cid) = f16;
    Flo(cid) = min(f0,f16);
    Fhi(cid) = max(f0,f16);
end
end

function Fmean = s32k_trial_mean(netF,x_n,v_n,a_n,T_n,cand,h,prev_I) %#codegen
acc = single(0);
for s = 1:10
    [Fn,h,prev_I] = s32k_fwd_step(netF,x_n,v_n,a_n,T_n,cand,h,prev_I);
    acc = acc + Fn;
end
Fmean = (acc * single(0.1)) * netF.norm.f_scale;
end

function [Fn,h_new,prev_I_new] = s32k_fwd_step(net,x,v,a,t,i,h,prev_I) %#codegen
av = abs(v); vp = max(v,single(0)); vn = min(v,single(0));
sgn_v = s32k_fast_tanh(v * single(10));
tvp2  = s32k_fast_tanh(single(2)*vp);
tvp10 = s32k_fast_tanh(vp * single(10));
u = min(av * single(10), single(6));
slow = single(1) / (single(1) + u + single(0.5)*u*u + single(1/6)*u*u*u);
nfl = [x;v;a;prev_I;t; v;x*v;v*prev_I;v*t; tvp2;tvp10;prev_I*tvp10; ...
       vn*av;vn*vn*vn;a*vn;prev_I*vn*av; sgn_v;prev_I*sgn_v;x*x;x*x*x;a*prev_I; ...
       abs(a);a*v;abs(a)*sgn_v;prev_I*abs(a); slow;x*slow;abs(x)*slow; ...
       prev_I*x*slow;prev_I*abs(x)*slow;sgn_v*abs(x)];
hh0 = h(1,:)';
r0 = s32k_fast_sig(net.W_ir0*nfl + net.b_ir0 + net.W_hr0*hh0 + net.b_hr0);
z0 = s32k_fast_sig(net.W_iz0*nfl + net.b_iz0 + net.W_hz0*hh0 + net.b_hz0);
n0 = s32k_fast_tanh(net.W_in0*nfl + net.b_in0 + r0.*(net.W_hn0*hh0 + net.b_hn0));
h0 = (single(1)-z0).*n0 + z0.*hh0;
hh1 = h(2,:)';
r1 = s32k_fast_sig(net.W_ir1*h0 + net.b_ir1 + net.W_hr1*hh1 + net.b_hr1);
z1 = s32k_fast_sig(net.W_iz1*h0 + net.b_iz1 + net.W_hz1*hh1 + net.b_hz1);
n1 = s32k_fast_tanh(net.W_in1*h0 + net.b_in1 + r1.*(net.W_hn1*hh1 + net.b_hn1));
h1 = (single(1)-z1).*n1 + z1.*hh1;
h_new = [h0';h1'];
feat = [h1;nfl];
z = max(net.trunk_W*feat + net.trunk_b, single(0));
Fn = net.head_W*z + net.head_b;
prev_I_new = i;
end

function y = s32k_fast_tanh(x) %#codegen
xc = min(max(x, single(-3)), single(3));
x2 = xc .* xc;
y = xc .* (single(27) + x2) ./ (single(27) + single(9)*x2);
end

function y = s32k_fast_sig(x) %#codegen
y = single(0.5) + single(0.5)*s32k_fast_tanh(single(0.5)*x);
end

function [SW,Fdes,Tb,stateNext] = s32k_mpc_core(meas,W,P,Flo,Fhi,state,delta_d) %#codegen
% Static working buffers so main QP arrays live in .bss instead of on stack
persistent Y_buf Aqp_buf
if isempty(Y_buf)
    Y_buf = zeros(70,15,'single');
    Aqp_buf = zeros(190,20,'single');
end
stateNext = state;
V = P.vehicle; M = P.M;
Np = coder.const(10); Nc = coder.const(5);
nd = coder.const(3*Nc); n = coder.const(nd+5); m = coder.const(6*Nc+12*Np);

Fyf_ff = meas.Fy(1) + meas.Fy(3);
SW_raw = rad2deg(min(max(V.isw*(delta_d+state.u_prev(1)-V.cs_fy*Fyf_ff), -deg2rad(single(720))), deg2rad(single(720))));
max_step = rad2deg(V.delta_sw_rate_max*M.Ts_exec);
SW = state.sw_prev + min(max(SW_raw-state.sw_prev,-max_step),max_step);
Tb = state.brake_prev;
lo = min(Flo,Fhi); hi = max(Flo,Fhi);
Fdes = min(max(state.damper_prev,lo),hi);
if meas.Vx <= single(0), return; end

% Working point & piecewise-linear reference projection (no 1500-pt spline in RAM)
vx = max(meas.Vx, single(1));
delta = delta_d + state.u_prev(1);
alpha = [(meas.Vy+V.lf*meas.r)/vx - delta; (meas.Vy-V.lr*meas.r)/vx];
Fz = max(meas.Fz, single(1));
[Ff,Cf] = s32k_tire(P.tireF, alpha(1), Fz(1)+Fz(3));
[Fr,Cr] = s32k_tire(P.tireR, alpha(2), Fz(2)+Fz(4));
xi = sqrt(max(single(1)-(meas.Fx./(V.mu*Fz)).^2, single(0)));
xf = (Fz(1)*xi(1)+Fz(3)*xi(3))/(Fz(1)+Fz(3));
xr = (Fz(2)*xi(2)+Fz(4)*xi(4))/(Fz(2)+Fz(4));
Ff = xf*Ff; Fr = xr*Fr;
Cf = -max(abs(xf*Cf), single(0.032)*abs(V.CafHat));
Cr = -max(abs(xr*Cr), single(0.032)*abs(V.CarHat));
offsetPred = [Ff-Cf*alpha(1)-Cf*delta_d; Fr-Cr*alpha(2)];

Bd = single(0.5)*[-V.ldf;-V.ldr;V.ldf;V.ldr];
Mdlo = sum(min(Bd.*lo,Bd.*hi));
Mdhi = sum(max(Bd.*lo,Bd.*hi));
[ey,epsi,kap,kn,yr,idx] = s32k_ref(meas,W,P,state.path_index,Np);
stateNext.path_index = idx;

zeta = [meas.Vy;meas.r;meas.phi;meas.p;ey;epsi;Bd'*meas.Fd;state.u_prev];

% ZOH discretization via 6x6 4th-order Taylor + analytical 7th state
cd = cos(delta);
A6 = [(Cf*cd+Cr)/(V.m*vx), (Cf*V.lf*cd-Cr*V.lr)/(V.m*vx)-vx, 0,0,0,0; ...
      (V.lf*Cf*cd-V.lr*Cr)/(V.Iz*vx), (V.lf^2*Cf*cd+V.lr^2*Cr)/(V.Iz*vx), 0,0,0,0; ...
      0,0,0,1,0,0; ...
      V.ms*V.h_S2R*(Cf*cd+Cr)/(V.m*V.Ix*vx), V.ms*V.h_S2R*(Cf*V.lf*cd-Cr*V.lr)/(V.m*V.Ix*vx), (V.ms*V.g*V.h_S2R-V.Kt)/V.Ix,0,0,0; ...
      1,0,0,0,0,vx; 0,1,0,0,0,0];
B6 = [-Cf*cd/V.m,0,0; -V.lf*Cf*cd/V.Iz,1/V.Iz,0; 0,0,0; -V.ms*V.h_S2R*Cf*cd/(V.m*V.Ix),0,-1/V.Ix; 0,0,0; 0,0,0];
D6 = [0,cd/V.m,1/V.m; 0,V.lf*cd/V.Iz,-V.lr/V.Iz; 0,0,0; 0,V.ms*V.h_S2R*cd/(V.m*V.Ix),V.ms*V.h_S2R/(V.m*V.Ix); 0,0,0; -vx,0,0];
E = s32k_taylor(A6,B6,D6,M.Ts,max(M.tau_d,single(1e-4)));

A = [E(1:7,1:7),E(1:7,8:10);zeros(3,7,'single'),eye(3,'single')];
B = [E(1:7,8:10);eye(3,'single')];
D = [E(1:7,11:13);zeros(3,3,'single')];
X = zeros(10,nd,'single'); x = zeta;
Y_buf(:,:) = single(0); y = zeros(7*Np,1,'single');
for j = 1:Np
    x = A*x + D*[kap(j);offsetPred];
    X = A*X;
    if j <= Nc, X(:,(j-1)*3+(1:3)) = X(:,(j-1)*3+(1:3)) + B; end
    y((j-1)*7+(1:7)) = x(1:7);
    Y_buf((j-1)*7+(1:7),:) = X(1:7,:);
end
AI = kron(tril(ones(Nc,'single')),eye(3,'single'));
Ut = repmat(zeta(8:10),Nc,1);

% Explicit loop for H = 2*(Y'*Q*Y + R) and f = 2*Y'*Q*e -> 0 temporary 70x15 matrices on stack
X_REF = [single(1.0);single(0.2);deg2rad(single(2));deg2rad(single(10));single(0.3);deg2rad(single(1));single(1)];
U_REF = [deg2rad(single(1));single(500);single(500)];
Qn = M.Q_norm(:)./(X_REF.^2);
Rn = M.R_norm(:)./(U_REF.^2);
Qvec = repmat(Qn,Np,1);
Rvec = repmat(Rn,Nc,1);
H = zeros(n,n,'single'); f = zeros(n,1,'single');
e = y - yr;
for r_i = 1:70
    qr_w = Qvec(r_i);
    if qr_w > single(0)
        er_w = qr_w * e(r_i);
        for c1 = 1:nd
            y1 = Y_buf(r_i,c1);
            f(c1) = f(c1) + single(2)*er_w*y1;
            wy1 = single(2)*qr_w*y1;
            for c2 = 1:nd
                H(c1,c2) = H(c1,c2) + wy1*Y_buf(r_i,c2);
            end
        end
    end
end
for c1 = 1:nd
    H(c1,c1) = H(c1,c1) + single(2)*Rvec(c1);
end
Wb = M.Wb; rho_g = single(1e-4)*Wb;
H(end,end) = single(2)*rho_g;
for c1 = 1:n
    for c2 = (c1+1):n
        h_avg = single(0.5) * (H(c1,c2) + H(c2,c1));
        H(c1,c2) = h_avg;
        H(c2,c1) = h_avg;
    end
    H(c1,c1) = H(c1,c1) + single(1e-4);
end
f(nd+(1:4)) = M.slack_w(:);
f(end) = Wb;

% Actuator limits & constraints
dmax = V.delta_sw_max/V.isw;
umin = [max(-dmax,-dmax-delta_d); -V.mu*V.rt*(Fz(3)+Fz(4))*V.tf/(single(2)*V.rt); Mdlo];
umax = [min( dmax, dmax-delta_d);  V.mu*V.rt*(Fz(1)+Fz(2))*V.tf/(single(2)*V.rt); Mdhi];
duMax = [V.delta_sw_rate_max/V.isw*M.Ts_exec; max(umax(2),-umin(2))*M.Ts_exec/M.tau_mz; max(Mdhi-Mdlo,single(0))*M.Ts_exec/M.tau_md];
duLimit = repmat(duMax*(M.Ts/M.Ts_exec),Nc,1);
duLimit(1:3) = duMax;
duLimit(3) = max(duLimit(3), max([single(0);Mdlo-zeta(10);zeta(10)-Mdhi]));

r_max = V.mu*V.g/vx;
Fzr_st = V.m*V.g*V.lf/V.L;
alpha_r_sat = atan(single(3)*V.mu*Fzr_st/abs(V.CarHat));
Hsh = [0,1,0,0,0,0,0; 0,-1,0,0,0,0,0; 1/vx,-V.lr/vx,0,0,0,0,0; -1/vx,V.lr/vx,0,0,0,0,0];
Gsh = [r_max;r_max;alpha_r_sat;alpha_r_sat];
ay_c = [(Cf*cd+Cr)/(V.m*vx),(Cf*V.lf*cd-Cr*V.lr)/(V.m*vx),zeros(1,5,'single')];
kg = V.m*V.h_TL-V.ms*V.h_S2R; kl = single(2)/(V.m*V.g*V.tf);
Hr0 = kl*(kg*ay_c+[0,0,V.Kt,0,0,0,1]); Hr = [Hr0;-Hr0];
Or0 = kl*kg*[-Cf*cd/V.m,0,0]; Or = [Or0;-Or0];
Gr = [single(0.8);single(0.8)] - kl*kg*(offsetPred(1)*cd+offsetPred(2))/V.m*[single(1);single(-1)];
Henv = [0,0,0,0,1,V.lf,0; 0,0,0,0,1,-V.lr,0; 0,0,0,0,-1,-V.lf,0; 0,0,0,0,-1,V.lr,0];
Genv = (single(1.875)-single(0.5)*V.tf)*ones(4,1,'single');
gkap = [V.lf^2;V.lr^2;-V.lf^2;-V.lr^2]*single(0.5);

EPS_R = deg2rad(single(1)); EPS_A = deg2rad(single(1)); EPS_L = single(0.1); EPS_E = single(0.1);
Aqp_buf(:,:) = single(0); bqp = ones(m+2*n,1,'single');
bqp(1:m) = zeros(m,1,'single');
for j = 1:Nc
    for k = 1:2
        row = (j-1)*3+k;
        Aqp_buf(row,1:nd) = AI(row,:); Aqp_buf(3*Nc+row,1:nd) = -AI(row,:);
        if k == 2
            Aqp_buf(row,end) = -umax(2); bqp(row) = -Ut(row);
            Aqp_buf(3*Nc+row,end) = umin(2); bqp(3*Nc+row) = Ut(row);
        else
            bqp(row) = umax(k)-Ut(row);
            bqp(3*Nc+row) = Ut(row)-umin(k);
        end
    end
    row3 = (j-1)*3+3;
    bqp(row3) = single(1); bqp(3*Nc+row3) = single(1);
end
for j = 1:Np
    rows = (j-1)*7+(1:7);
    r = 6*Nc+(j-1)*4+(1:2);
    Aqp_buf(r,1:nd) = (Hsh(1:2,:)*Y_buf(rows,:))/EPS_R; Aqp_buf(r,nd+1) = single(-1);
    bqp(r) = (Gsh(1:2)-Hsh(1:2,:)*y(rows))/EPS_R;
    r = 6*Nc+(j-1)*4+2+(1:2);
    Aqp_buf(r,1:nd) = (Hsh(3:4,:)*Y_buf(rows,:))/EPS_A; Aqp_buf(r,nd+2) = single(-1);
    bqp(r) = (Gsh(3:4)-Hsh(3:4,:)*y(rows))/EPS_A;
    r = 6*Nc+4*Np+(j-1)*2+(1:2);
    ur = (min(j,Nc)-1)*3+(1:3);
    Aqp_buf(r,1:nd) = (Hr*Y_buf(rows,:)+Or*AI(ur,:))/EPS_L; Aqp_buf(r,nd+3) = single(-1);
    bqp(r) = (Gr-Hr*y(rows)-Or*Ut(ur))/EPS_L;
    r = 6*Nc+6*Np+(j-1)*4+(1:4);
    Aqp_buf(r,1:nd) = (Henv*Y_buf(rows,:))/EPS_E; Aqp_buf(r,nd+4) = single(-1);
    bqp(r) = (Genv+kn(j)*gkap-Henv*y(rows))/EPS_E;
    row = (min(j,Nc)-1)*3+3;
    r = 6*Nc+10*Np+2*j-1;
    Aqp_buf(r,1:nd) = AI(row,:); bqp(r) = Mdhi-Ut(row);
    Aqp_buf(r+1,1:nd) = -AI(row,:); bqp(r+1) = Ut(row)-Mdlo;
end
lbQ = [-duLimit;zeros(5,1,'single')];
ubQ = [duLimit;single(1e20)*ones(4,1,'single');single(1)];
% Inline scaling + solve on Aqp_buf directly (no 15.2 KB copy into helper function)
scale = zeros(n,1,'single');
for c1 = 1:n
    scale(c1) = single(1) / sqrt(max(H(c1,c1), single(1)));
    f(c1) = scale(c1) * f(c1);
end
for c1 = 1:n
    sc1 = scale(c1);
    for c2 = 1:n
        H(c1,c2) = H(c1,c2) * sc1 * scale(c2);
    end
end
for c1 = 1:n
    for c2 = (c1+1):n
        h_avg = single(0.5) * (H(c1,c2) + H(c2,c1));
        H(c1,c2) = h_avg;
        H(c2,c1) = h_avg;
    end
    H(c1,c1) = H(c1,c1) + single(1e-5);
end
for c1 = 1:n
    sc = scale(c1);
    for r_i = 1:m
        Aqp_buf(r_i,c1) = Aqp_buf(r_i,c1) * sc;
    end
end
for j = 1:n
    if abs(lbQ(j)) < single(1e10)
        Aqp_buf(m+j,j) = single(-1); bqp(m+j) = -lbQ(j)/scale(j);
    end
    if abs(ubQ(j)) < single(1e10)
        Aqp_buf(m+n+j,j) = single(1); bqp(m+n+j) = ubQ(j)/scale(j);
    end
end
for r_i = 1:(m+2*n)
    s2 = single(0);
    for c1 = 1:n, s2 = s2 + Aqp_buf(r_i,c1)*Aqp_buf(r_i,c1); end
    if s2 > single(0)
        % Negate in-place (-A*x >= -b) so s32k_qpkwik reads Aqp_buf directly with ZERO 15.2 KB copy
        invn = single(-1)/max(sqrt(s2), single(1e-6));
        for c1 = 1:n, Aqp_buf(r_i,c1) = Aqp_buf(r_i,c1)*invn; end
        bqp(r_i) = bqp(r_i)*invn;
    else
        bqp(r_i) = -bqp(r_i);
    end
end
iA0 = logical(state.active_main(:));
if nnz(iA0) > n, iA0(:) = false; end
[y_sol,status,act] = s32k_qpkwik(H,f,Aqp_buf,bqp,iA0,int32(50),single(1e-3));
ok = status > 0;
if ~ok && any(iA0)
    [y_sol,status,act] = s32k_qpkwik(H,f,Aqp_buf,bqp,false(m+2*n,1),int32(50),single(1e-3));
    ok = status > 0;
end
z = zeros(n,1,'single');
if ok
    z = scale.*y_sol;
    stateNext.active_main = act;
end
du = zeros(3,1,'single');
if ok
    plan = z(1:nd);
    du = plan(1:3);
    plan(1:3) = single(0);
    a = M.Ts_exec/M.Ts;
    stateNext.plan = (single(1)-a)*plan + a*[plan(4:end);zeros(3,1,'single')];
end
stateNext.u_prev = zeta(8:10) + du;

% Lower-level brake & damper 4-var QPs
u = stateNext.u_prev;
delta_cmd = delta_d + u(1);
SW_raw = rad2deg(min(max(V.isw*(delta_cmd-V.cs_fy*Fyf_ff),-deg2rad(single(720))),deg2rad(single(720))));
SW = stateNext.sw_prev + min(max(SW_raw-stateNext.sw_prev,-max_step),max_step);
stateNext.sw_prev = SW;

B_br = [V.tf/2*cos(delta_cmd)-V.lf*sin(delta_cmd), V.tr/2, -V.tf/2*cos(delta_cmd)-V.lf*sin(delta_cmd), -V.tr/2]/V.rt;
bMax = V.rt*sqrt(max((V.mu*Fz).^2-(Cf*alpha(1)*single(0.5)).^2,single(0)));
prev_b = min(max(stateNext.brake_prev,single(0)),bMax);
kd = single(0.003)*(V.tf/V.rt)^2;
if abs(u(2)) <= single(1)
    stateNext.brake_prev = max(prev_b - single(2e4)*M.Ts_exec, single(0));
    stateNext.active_brake = false(8,1);
else
    Hb = single(2)*(B_br'*B_br);
    for ii = 1:4
        gbr_i = (single(1)/(V.rt*V.mu*Fz(ii)))^2;
        Hb(ii,ii) = Hb(ii,ii) + single(2)*(single(0.1)*gbr_i + kd);
    end
    fb = single(-2)*(B_br'*u(2) + kd*prev_b);
    Ab = zeros(8,4,'single'); bb = ones(8,1,'single');
    [T,okb,stateNext.active_brake] = s32k_solve_inplace(Hb,fb,Ab,bb,zeros(4,1,'single'),bMax,0,stateNext.active_brake);
    if okb, stateNext.brake_prev = T; end
end
Tb = stateNext.brake_prev;

prev_d = min(max(stateNext.damper_prev,lo),hi);
span = max(hi-lo,single(1)); w = (mean(span)./span).^2; w = w/mean(w);
Hd = single(2)*(Bd*Bd');
for ii = 1:4
    Hd(ii,ii) = Hd(ii,ii) + single(2)*(single(0.005)*w(ii) + single(0.05));
end
fd = single(-2)*(Bd*u(3) + single(0.05)*prev_d);
Ad = zeros(8,4,'single'); bd = ones(8,1,'single');
[F,okd,stateNext.active_damper] = s32k_solve_inplace(Hd,fd,Ad,bd,lo,hi,0,stateNext.active_damper);
if okd, stateNext.damper_prev = F; else, stateNext.damper_prev = prev_d; end
Fdes = stateNext.damper_prev;
end

function [x,ok,activeNext] = s32k_solve_inplace(H,f,A,b,lb,ub,m,activePrev) %#codegen
n = coder.const(size(H,1)); mtot = coder.const(size(A,1));
x = zeros(n,1,'single'); ok = false; activeNext = false(mtot,1);
scale = zeros(n,1,'single');
for j = 1:n
    scale(j) = single(1) / sqrt(max(H(j,j), single(1e-6)));
    f(j) = scale(j) * f(j);
end
for j = 1:n
    for k = 1:n
        H(j,k) = H(j,k) * scale(j) * scale(k);
    end
end
for j = 1:n
    for k = (j+1):n
        h_avg = single(0.5) * (H(j,k) + H(k,j));
        H(j,k) = h_avg;
        H(k,j) = h_avg;
    end
end
if m > 0
    for j = 1:n
        for r_i = 1:m
            A(r_i,j) = A(r_i,j) * scale(j);
        end
    end
end
for j = 1:n
    if abs(lb(j)) < single(1e10)
        A(m+j,j) = single(-1); b(m+j) = -lb(j)/scale(j);
    end
    if abs(ub(j)) < single(1e10)
        A(m+n+j,j) = single(1); b(m+n+j) = ub(j)/scale(j);
    end
end
norms = sqrt(sum(A.^2,2)); rowscale = max(norms,single(1e-6)); rowscale(norms==0) = single(1);
A = -bsxfun(@rdivide,A,rowscale); b = -b./rowscale;
iA0 = logical(activePrev(:)); iA0(norms==0) = false;
if nnz(iA0) > n, iA0(:) = false; end
[y,status,act] = s32k_qpkwik(H,f,A,b,iA0,int32(30),single(1e-3));
ok = status > 0;
if ~ok && any(iA0)
    [y,status,act] = s32k_qpkwik(H,f,A,b,false(mtot,1),int32(30),single(1e-3));
    ok = status > 0;
end
if ok
    x = scale.*y;
    activeNext = act;
end
end

function [ey,epsi,kap,kn,yr,idx] = s32k_ref(m,W,P,prev,N) %#codegen
V = P.vehicle; N = coder.const(N);
nw = size(W,1);
start = min(max(round(prev),single(1)),single(nw-1));
stop = min(single(nw),start+single(80));
best = single(1e30); idx = start;
for k = start:stop
    d = (W(k,2)-m.X)^2 + (W(k,3)-m.Y)^2;
    if d < best, best = d; idx = k; end
end
seg = min(max(idx,single(1)),single(nw-1));
dx = W(seg+1,2)-W(seg,2); dy = W(seg+1,3)-W(seg,3);
u = min(max(((m.X-W(seg,2))*dx+(m.Y-W(seg,3))*dy)/max(dx^2+dy^2,single(1e-6)),single(0)),single(1));
px = W(seg,2)+u*dx; py = W(seg,3)+u*dy;
psi = W(seg,4)+u*(W(seg+1,4)-W(seg,4));
ey = (px-m.X)*sin(m.yaw) - (py-m.Y)*cos(m.yaw);
epsi = -(mod(psi-m.yaw+single(pi),single(2*pi))-single(pi));
station = W(seg,7)+u*(W(seg+1,7)-W(seg,7));
kap = zeros(N,1,'single'); kn = zeros(N,1,'single'); yr = zeros(7*N,1,'single');
K = -V.m/(single(2)*V.L^2)*(V.lf/V.CarHat-V.lr/V.CafHat);
for j = 1:N
    next = station + m.Vx*P.M.Ts;
    kn(j) = s32k_interp(W(:,7),W(:,5),next);
    kap(j) = kn(j);
    station = next;
    delta = V.L*kn(j)*(single(1)+K*m.Vx^2);
    den = max(V.L*(single(1)+K*m.Vx^2),single(1e-6));
    vy = (single(1)-V.m*V.lf*m.Vx^2/(single(2)*V.L*V.CafHat*V.lr))*V.lr*m.Vx*delta/den;
    r = m.Vx*delta/den;
    yr((j-1)*7+1) = min(abs(vy),m.Vx*atan(single(0.02)*V.mu*V.g))*sign(delta);
    yr((j-1)*7+2) = min(abs(r),V.mu*V.g/max(m.Vx,single(1e-3)))*sign(delta);
end
end

function yq = s32k_interp(x,y,xq) %#codegen
n = numel(x);
if xq <= x(1), yq = y(1); return; end
if xq >= x(n), yq = y(n); return; end
step = x(2) - x(1);
k = min(max(floor((xq-x(1))/step)+1, 1), n-1);
u = (xq - x(k)) / max(x(k+1)-x(k), single(1e-6));
yq = y(k) + u*(y(k+1)-y(k));
end

function [F,C] = s32k_tire(T,alpha,Fz) %#codegen
z = min(max(Fz,T.fzlo),T.fzhi);
z2 = z*z;
C = max(Fz,single(0))*(T.cq(1)*z2 + T.cq(2)*z + T.cq(3));
peak = max(max(Fz,single(0))*(T.mq(1)*z2 + T.mq(2)*z + T.mq(3)), single(1));
t = tan(min(max(alpha,single(-1.4)),single(1.4)));
if abs(t) >= single(3)*peak/C
    F = -peak*sign(t); C = single(0);
else
    t2 = t*t; t3 = t2*t;
    C2 = C*C; C3 = C2*C; peak2 = peak*peak;
    F = -C*t + C2/(single(3)*peak)*abs(t)*t - C3/(single(27)*peak2)*t3;
    C = (-C + single(2)*C2/(single(3)*peak)*abs(t) - C3/(single(9)*peak2)*t2)*(single(1)+t2);
end
end

function E = s32k_taylor(A6,B6,D6,Ts,tau_d) %#codegen
dt = Ts*single(0.25); I6 = eye(6,'single');
H = A6*dt; H2 = H*H; H3 = H2*H;
Ad_s = I6 + H + single(0.5)*H2 + single(1/6)*H3 + single(1/24)*(H3*H);
Psi_s = dt*(I6 + single(0.5)*H + single(1/6)*H2 + single(1/24)*H3);
Ad_2 = Ad_s*Ad_s; Psi_2 = (Ad_s+I6)*Psi_s;
Ad6 = Ad_2*Ad_2; Psi6 = (Ad_2+I6)*Psi_2;
e_s = exp(-dt/tau_d);
J0 = tau_d*(single(1)-e_s); J1 = tau_d*(dt-J0);
J2 = tau_d*(single(0.5)*dt*dt-J1); J3 = tau_d*(single(1/6)*dt*dt*dt-J2);
A6_2 = A6*A6;
c7_s = (J0*I6 + J1*A6 + J2*A6_2 + J3*(A6_2*A6))*B6(:,3);
b3_s = Psi_s*B6(:,3) - c7_s;
E8 = eye(8,'single');
E8(1:6,1:6) = Ad_s; E8(1:6,7) = c7_s; E8(7,7) = e_s;
E8(1:6,8) = b3_s; E8(7,8) = single(1)-e_s;
E8_2 = E8*E8; E8_4 = E8_2*E8_2;
E = zeros(13,13,'single');
E(1:6,1:6) = Ad6; E(1:7,7) = E8_4(1:7,7);
E(1:6,8:9) = Psi6*B6(:,1:2); E(1:7,10) = E8_4(1:7,8);
E(1:6,11:13) = Psi6*D6;
end

function P = s32k_const_params()
coder.extrinsic('s32k_host_init');
P = coder.const(s32k_host_init('P'));
end

function W = s32k_const_reftraj()
coder.extrinsic('s32k_host_init');
W = coder.const(s32k_host_init('W'));
end

function net = s32k_const_netF()
coder.extrinsic('s32k_host_init');
net = coder.const(s32k_host_init('net'));
end
