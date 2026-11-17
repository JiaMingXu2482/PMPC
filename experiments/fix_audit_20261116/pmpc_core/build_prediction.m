function p=build_prediction(c,P,plan,tauIn,capScale) %#codegen
%BUILD_PREDICTION 线性化 + 精确 ZOH + 控制增量预测。
% x=[Vy;r;phi;p;ey;epsi;Md_actual], u=[delta;Mz;Md_command]。
% c 为本拍工作点，plan 提供固定控制时域尺寸；N=Np，K=Nc。
% tauIn（可选，标量）：本拍时滞常数。preview 用上一拍电流状态算好后传进来，
% 保证 preview 与 QP 用的是同一个 tau；不传则按 c 里的本拍口径现算。
if nargin<4, tauIn=0; end
if nargin<5, capScale=1; end

N=coder.const(size(c.kap,1)); 
K=coder.const(numel(plan)/3);
V=P.vehicle; 
M=P.M; 
v=c.v; 
cd=cos(c.delta); 
Cf=c.Cf;
Cr=c.Cr;

% 连续六状态：横向、横摆、侧倾角/角速度、横向/航向跟踪误差。
A=[ (Cf*cd+Cr)/(V.m*v),             (Cf*V.lf*cd-Cr*V.lr)/(V.m*v)-v,0,0,0,0; ...
    (V.lf*Cf*cd-V.lr*Cr)/(V.Iz*v),  (V.lf^2*Cf*cd+V.lr^2*Cr)/(V.Iz*v),0,0,0,0; ...
    0,0,0,1,0,0; ...
    V.ms*V.h_S2R*(Cf*cd+Cr)/(V.m*V.Ix*v), ...
    V.ms*V.h_S2R*(Cf*V.lf*cd-Cr*V.lr)/(V.m*V.Ix*v), ...
    (V.ms*V.g*V.h_S2R-V.Kt)/V.Ix,0,0,0; ...
    1,0,0,0,0,v; 0,1,0,0,0,0];

B=[-Cf*cd/V.m,0,0;-V.lf*Cf*cd/V.Iz,1/V.Iz,0;0,0,0; ...
    -V.ms*V.h_S2R*Cf*cd/(V.m*V.Ix),0,-1/V.Ix;0,0,0;0,0,0];

% 扰动向量为 [道路曲率;前轴轮胎偏置;后轴轮胎偏置]。
D=[0,cd/V.m,1/V.m;0,V.lf*cd/V.Iz,-V.lr/V.Iz;0,0,0; ...
    0,V.ms*V.h_S2R*cd/(V.m*V.Ix),V.ms*V.h_S2R/(V.m*V.Ix); ...
    0,0,0;-v,0,0];

% 增加实际 Md 状态，用 tau_d 描述力矩命令到实际力矩的一阶响应。
% tau_d->0 表示阻尼力瞬时建立（no-comp 基准）；取下限避免 1/tau_d 发散。
% 时变时滞（M.tau_d_mode=2）：由四角压缩速度幅值决定，标定自力阶跃响应
% 的 t10-90（50/100/200/400 mm/s -> 17/19/22/22 ms）。分段线性、末段饱和。
% M.tau_d_mode=1（默认）用常数 M.tau_d。
if tauIn>0
    tau_d = max(tauIn, 1e-4);     % preview 交过来的同一拍 tau（含下限）
elseif isfield(M,'tau_d_mode') && (M.tau_d_mode==3 || M.tau_d_mode==4)
    % 3 = 四角加权聚合，4 = 主导角；聚合权重与主导角都在 prepare_step 里算好放进 c
    if M.tau_d_mode==3, tau_d = c.tau_d_eff; else, tau_d = c.tau_d_dom; end
else
    tau_d = tau_d_effective(M, 0.8, 0.8, 1000*mean(abs(c.vd)));
end
tau_d=max(tau_d,1e-4);
A=[A,B(:,3);zeros(1,6),-1/tau_d];
B(:,3)=0; B=[B;0,0,1/tau_d]; D=[D;zeros(1,3)];

% 矩阵指数同时求 Ad/Bd/Dd，输入与扰动在预测步内零阶保持。
Mbig=[A,B,D;zeros(6,13)];
% ---- 两阶段非均匀网格（Tan 2016 / Kim 2021） ----
% Ts1 近场细步长，Ts2 远场粗步长，前 Np1 步用 Ts1。参数为标量，向量在此本地构造。
% 车速自适应远场步长（Kim 2021 time-varying horizon）：
% 低速用长视界防侧翻，高速压缩视界、把分辨率集中到近场。
% 端点由两个标量给出，线性插值并夹紧，避免 params 出现向量字段。
Ts2=M.Ts2;
if M.Ts2_v50>0 && M.Ts2_v100>0
    vkm=3.6*c.v;
    sl=(M.Ts2_v100-M.Ts2_v50)/50;
    Ts2=M.Ts2_v50+sl*(vkm-50);
    Ts2=min(max(Ts2,min(M.Ts2_v50,M.Ts2_v100)),max(M.Ts2_v50,M.Ts2_v100));
end
E1=expm(Mbig*M.Ts1);
A1=[E1(1:7,1:7),E1(1:7,8:10);zeros(3,7),eye(3)];
B1=[E1(1:7,8:10);eye(3)]; D1=[E1(1:7,11:13);zeros(3)];
uniform=(abs(Ts2-M.Ts1)<1e-12) && (abs(M.md_far_decay-1.0)<1e-12) && (M.C_phi_far<=0) && (capScale>=1);
if uniform
    A2=A1; B2=B1; D2=D1;
else
    if M.C_phi_far>0
        % 远场不再延续旧命令的符号，而是让 x(7) 跟踪被动侧倾阻尼
        %   Md_pass = -sign(A(4,7)) * C_phi * p
        % A(4,7) = -1/Ix < 0，故实际为 +C_phi*p，与 0 A 实测 LSQ 同号（R2=0.974）。
        Mbig_far=Mbig;
        Mbig_far(7,4)=Mbig_far(7,4) - sign(A(4,7))*(M.C_phi_far/tau_d);
        E2=expm(Mbig_far*Ts2);
    else
        E2=expm(Mbig*Ts2);
    end
    A2=[E2(1:7,1:7),E2(1:7,8:10);zeros(3,7),eye(3)];
    B2=[E2(1:7,8:10);eye(3)]; D2=[E2(1:7,11:13);zeros(3)];
    if M.C_phi_far>0
        A2(:,10)=0;   % 远场无命令托底
        B2(:,3)=0;
    end
    % Kuan 2023 Eq.23：远场释放保持的 Md 命令（第10个增广状态）
    % md_far_decay 定义在参考步长 0.05 s 下；折算到实际 Ts2，保证物理衰减时间不随网格变化。
    % decay_step^1 对应每步 Ts2，故 decay_step = md_far_decay^(Ts2/0.05)。
    if M.C_phi_far<=0
        if M.md_far_decay<=0
            decayStep=0;
        else
            decayStep=(M.md_far_decay*capScale)^(Ts2/0.05);
        end
        A2(:,10)=decayStep*A2(:,10);
    end
    if M.Nc_md>0 && M.Nc_md<=M.Np1, B2(:,3)=0; end
end
np1=M.Np1;
if np1<=0 || np1>N, np1=N; end

% x/y 是零增量自由响应，X/Y 是控制增量映射；控制时域后保持末端输入。
X=zeros(10,3*K); x=c.zeta;
Y=zeros(7*N,3*K); y=zeros(7*N,1);
for j=1:N
    if j<=np1
        Aj=A1; Bj=B1; Dj=D1;
    else
        Aj=A2; Bj=B2; Dj=D2;
    end
    x=Aj*x+Dj*[c.kap(j);c.offset];
    X=Aj*X;
    if j<=K, X(:,(j-1)*3+(1:3))=X(:,(j-1)*3+(1:3))+Bj; end
    y((j-1)*7+(1:7))=x(1:7);
    Y((j-1)*7+(1:7),:)=X(1:7,:);
end

% 预测状态=y+Y*DeltaU；绝对输入序列=Ut+AI*DeltaU。
p=struct('Y',Y,'y',y,'AI',kron(tril(ones(K)),eye(3)), ...
    'Ut',repmat(c.zeta(8:10),K,1),'tau_d',tau_d);
end
