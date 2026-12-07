function plot_sectionV_v4(only)
%PLOT_SECTIONV_V4  IEEE TVT Section V, v4 review revision (36 panels).
%   All legends stay inside the axes; CDC uses fixed ST_r2 windows.
if nargin < 1, only = ''; end
root = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code';
diag = [root '/Controller/EXP_DUALRES_TTI/diag_v26'];
csv  = [root '/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_route2_paper_data_pack/csv'];
abl  = [root '/Controller/EXP_DUALRES_TTI/PMPC_Results/EXP_DUALRES_TTI/v23_route2_sym30_bound_ablation/csv'];
out  = [root '/TEX/newfigures_tti'];

T = struct(); tags = {'A','B','C'};
for i = 1:3
    T.(tags{i})       = readtable(fullfile(csv,sprintf('mil1_dock80_zhang23_%s.csv',tags{i})));
    T.(['F' tags{i}]) = readtable(fullfile(csv,sprintf('mil2_fh60_c150_%s.csv',tags{i})));
    T.(['H' tags{i}]) = readtable(fullfile(csv,sprintf('mil3_dlc90_u040_%s.csv',tags{i})));
end
T.ideal = readtable(fullfile(csv,'mil1_dock80_ideal_C.csv'));
T.mu    = readtable(fullfile(csv,'dock_mu_profiles.csv'));
T.ref   = readtable(fullfile(csv,'ref_dlc_path.csv'));
T.fhsw  = readtable(fullfile(csv,'fh60_c150_steer_sw.csv'));
T.hil   = readtable(fullfile(csv,'hil_dlc90_u040_C.csv'));
T.ablN  = readtable(fullfile(abl,'fh60_c150_nflgru.csv'));
T.ablS  = readtable(fullfile(abl,'fh60_c150_staticlut.csv'));

if want(only,'cdc')
    D = load(fullfile(diag,'v23_cdc_fig_data_v4.mat'));
    I = load(fullfile(diag,'v23_cdc_inv_v4.mat'));
    cdc_panels(D,out);
    cdc_inverse(I,out);
    static_lut_3d(D,out);
end
if want(only,'fh')
    fh_input_ltr(T,out);
    fh_ablation(T,out);
    fh_alloc(T,out);
    fh_abc(T,out);
end
if want(only,'dock')
    dock(T,out);
end
if want(only,'hil')
    hil(T,out);
end
fprintf('SECTIONV_V4_DONE\n');
end

function tf = want(only,tag)
tf = isempty(only) || contains(only,tag);
end

%% ==================================================================== Fig. 6
function cdc_panels(D,out)
S = D.S; L = {'A','B','C'};
for p = 1:3
    cdc_disp(S{p},p,L{p},out);
    cdc_force(S{p},p,L{p},out);
end
end

function cdc_disp(s,p,letter,out)
if p < 3, sz = 'half'; else, sz = 'full'; end
h = newPanelFig(sz);
if h.half, L = 1.00; R = 0.62; else, L = 1.15; R = 0.72; end
h.ap(1) = L; h.ap(3) = h.W - L - R;
set(h.ax,'Units','centimeters','Position',h.ap);
ax = h.ax; xx = s.x - mean(s.x);
yyaxis(ax,'left');
hD = plot(ax,s.t,xx,'-','Color',[0 0 1],'LineWidth',h.lw);
if p == 3, ylD = [-13.5 13.5]; else, ylD = [-11.5 12.5]; end
ylim(ax,ylD); set(ax,'YTick',-10:5:10);
ylabel(ax,'Displacement [mm]','FontSize',h.fsLab);
yyaxis(ax,'right');
hI = plot(ax,s.t,s.I,'-','Color',[1 0 0],'LineWidth',h.lw);
ylim(ax,[-0.10 2.70]); set(ax,'YTick',0:0.5:2.5);
ylabel(ax,'Current [A]','FontSize',h.fsLab);
xl = {[0 2.0],[1.10 1.50],[0 4.5]};
xt = {0:0.5:2.0, 1.1:0.1:1.5, 0:1:4};
xlim(ax,xl{p}); set(ax,'XTick',xt{p});
xlabel(ax,'Time [s]','FontSize',h.fsLab);
set(ax.YAxis(1),'Color',[0.15 0.15 0.15],'FontSize',h.fsAx);
set(ax.YAxis(2),'Color',[0.15 0.15 0.15],'FontSize',h.fsAx);
set(ax.XAxis,'Color',[0.15 0.15 0.15],'FontSize',h.fsAx);
yyaxis(ax,'left');
svChk(['cdc_disp' letter],xx,ylD);
svChk(['cdc_i' letter],s.I,[-0.10 2.70]);
svLeg(h,[hD hI],{'Displacement','Current'},['fig_cdc_val_disp' letter], ...
    {'north'},[2],false);
saveFullFig(h,['fig_cdc_val_disp' letter],out);
end

function cdc_force(s,p,letter,out)
if p < 3, sz = 'half'; else, sz = 'full'; end
h = newPanelFig(sz);
if h.half, L = 1.00; R = 0.20; else, L = 1.15; R = 0.45; end
h.ap(1) = L; h.ap(3) = h.W - L - R;
set(h.ax,'Units','centimeters','Position',h.ap);
ax = h.ax;
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
hm = plot(ax,s.t,s.Ft,'-', 'Color',[0 0 0],'LineWidth',h.lw);
hf = plot(ax,s.t,s.Fs,':', 'Color',[0 1 0],'LineWidth',h.lw);
hn = plot(ax,s.t,s.Fe,'--','Color',[0 0 1],'LineWidth',h.lw);
hg = plot(ax,s.t,s.Fp,'-', 'Color',[1 0 0],'LineWidth',h.lw);
ylF = {[-1120 1250],[-1080 700],[-300 230]};
ytF = {-1000:500:1000,-1000:500:500,-200:100:200};
xl  = {[0 2.0],[1.10 1.50],[0 4.5]};
xt  = {0:0.5:2.0, 1.1:0.1:1.5, 0:1:4};
xlim(ax,xl{p}); ylim(ax,ylF{p}); set(ax,'XTick',xt{p},'YTick',ytF{p});
ylabel(ax,'Damping force [N]','FontSize',h.fsLab);
xlabel(ax,'Time [s]','FontSize',h.fsLab);
svChk(['cdc_Ft' letter],s.Ft,ylF{p});
svChk(['cdc_Fp' letter],s.Fp,ylF{p});
if strcmp(letter,'A')
    svLeg(h,[hm hf hn hg],{'Measured','NFL-MLP','NLCSNN','NFL-GRU'}, ...
        ['fig_cdc_val_force' letter],{'north','northeast'},[2],false);
else
    svLeg(h,[hm hf hn hg],{'Measured','NFL-MLP','NLCSNN','NFL-GRU'}, ...
        ['fig_cdc_val_force' letter],{'northeast','southeast'},[2 1],false);
end
saveFullFig(h,['fig_cdc_val_force' letter],out);
end

%% ==================================================================== Fig. 7
function cdc_inverse(I,out)
h = newPanelFig('full'); ax = h.ax;
t = I.tw(:); fd = I.fd(:)/1000; fr = I.fr(:)/1000;
hD = plot(ax,t,fd,'-','Color',[0 0 0],'LineWidth',h.lw);
hR = plot(ax,t,fr,'--','Color',[1 0 0],'LineWidth',h.lw);
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 2.0]); ylim(ax,[-1.10 0.98]);
set(ax,'XTick',0:0.5:2.0,'YTick',-1:0.5:0.5);
xlabel(ax,'Time [s]','FontSize',h.fsLab);
ylabel(ax,'Damping force [kN]','FontSize',h.fsLab);
svChk('cdc_inv_des',fd,[-1.10 0.98]);
svChk('cdc_inv_rec',fr,[-1.10 0.98]);
fprintf('AUDIT fig_cdc_inverse_tracking window R2=%.4f RMSE=%.2f N (full-run R2=%.4f)\n', ...
    I.R2,I.rmseV,0.99318);
svLeg(h,[hD hR],{'Desired force','Reconstructed force'}, ...
    'fig_cdc_inverse_tracking',{'north','northeast'},[2],false);
saveFullFig(h,'fig_cdc_inverse_tracking',out);
end

%% ==================================================================== Fig. 9
function static_lut_3d(D,out)
W = 8.89; H = 6.20;
f = figure('Units','centimeters','Position',[2 2 W H],'Color','w', ...
    'Visible','off','InvertHardcopy','off');
ax = axes('Parent',f,'Units','centimeters','Position',[1.30 0.95 6.50 4.95]);
hold(ax,'on'); grid(ax,'on'); box(ax,'on');
Z = (D.F/1000).'; V = D.V(:).'; Ii = D.I(:).';
n = 256; c1 = [0.23 0.30 0.75]; c2 = [0.97 0.97 0.97]; c3 = [0.70 0.13 0.13];
q = linspace(0,1,n)'; cm = zeros(n,3); lo = q<0.5;
cm(lo,:)  = (1-2*q(lo))*c1 + 2*q(lo)*c2;
cm(~lo,:) = (2-2*q(~lo))*c2 + (2*q(~lo)-1)*c3;
[Vq,Iq] = meshgrid(linspace(-1,1,101),linspace(0,1.6,41));
Zq = interp2(V,Ii,Z,Vq,Iq,'spline');
hS = surf(ax,Vq,Iq,Zq,'EdgeColor','none','FaceAlpha',1.0); colormap(ax,cm);
set(hS,'LineStyle','none','EdgeAlpha',0); shading(ax,'interp');
F0 = Z(1,:); F16 = Z(end,:);
h0  = plot3(ax,V,zeros(size(V)),F0,'-','Color',[1 0 0],'LineWidth',1.00);
h16 = plot3(ax,V,1.6*ones(size(V)),F16,'--','Color',[0 0 1],'LineWidth',1.00);
xlim(ax,[-1 1]); ylim(ax,[0 1.6]); zlim(ax,[-2.2 7.4]);
set(ax,'XTick',-1:0.5:1,'YTick',0:0.4:1.6,'ZTick',-2:2:6, ...
    'FontName','Times New Roman','FontSize',8.0,'LineWidth',0.55, ...
    'GridAlpha',0.12,'GridLineStyle',':','TickDir','in');
ax.YTickLabel{1} = '';
xlabel(ax,'Velocity [m/s]','FontSize',8.0);
ylabel(ax,'Current [A]','FontSize',8.0);
zlabel(ax,'Damping force [kN]','FontSize',8.0);
view(ax,55,18); pbaspect(ax,[1.25 1 0.85]);
st = svLegStyle(struct('half',false), 6.2, 1);
[lg,~,~] = compactLegend(f,ax,[h0 h16],{'Minimum current','Maximum current'}, ...
    'northeast',st,'fig_static_lut_3d',0,true);
lg.Units = 'centimeters'; lp = lg.Position;
set(lg,'Position',[1.30+6.50-lp(3)-0.10, 0.95+4.95-lp(4)-0.12, lp(3), lp(4)]);
uistack(lg,'top');
svChk('static_lut_surface',Zq,[-2.2 7.4]);
set(findall(f,'-property','FontName'),'FontName','Times New Roman');
set(f,'PaperUnits','centimeters','PaperSize',[W H], ...
    'PaperPosition',[0 0 W H],'PaperPositionMode','manual');
densifyDots(f);
savefig(f,fullfile(out,'fig_static_lut_3d.fig'));
print(f,fullfile(out,'fig_static_lut_3d.pdf'),'-dpdf','-vector');
print(f,fullfile(out,'fig_static_lut_3d.png'),'-dpng','-r450');
audit3d(fullfile(out,'fig_static_lut_3d'));
close(f);
end

function audit3d(p)
txt = fileread([p '.pdf']);
tok = regexp(txt,'MediaBox\s*\[([^\]]*)\]','tokens','once');
bb = sscanf(tok{1},'%f'); ii = imfinfo([p '.png']);
fprintf('AUDIT %-28s pdf=%.0fx%.0f pt  png=%dx%d px\n', ...
    'fig_static_lut_3d',bb(3)-bb(1),bb(4)-bb(2),ii.Width,ii.Height);
end

%% ============================================================== Fig. 8
function fh_input_ltr(T,out)
h = newPanelFig('full'); ax = h.ax;
m = T.fhsw.t_s <= 8;
plot(ax,T.fhsw.t_s(m),T.fhsw.SW_C_deg(m),'-','Color',[0 0 0],'LineWidth',h.lw);
xlim(ax,[0 8]); ylim(ax,[-330 330]); set(ax,'XTick',0:2:8,'YTick',-300:150:300);
xlabel(ax,'Time [s]','FontSize',h.fsLab);
ylabel(ax,'Steering wheel [deg]','FontSize',h.fsLab);
svChk('fh_sw',T.fhsw.SW_C_deg(m),[-330 330]);
saveFullFig(h,'fig_fh_sw_input',out);

h = newPanelFig('full'); ax = h.ax; C = T.FC;
hA = plot(ax,C.t_s,C.LTR_true,'-','Color',[0 0 0],'LineWidth',h.lw);
hP = plot(ax,C.t_s,C.LTR_p_dt10,'--','Color',[0 0 1],'LineWidth',h.lw);
hQ = plot(ax,C.t_s,C.LTR_qs_phi,'-.','Color',[1 0 0],'LineWidth',h.lw);
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 8]); ylim(ax,[-0.90 0.90]); set(ax,'XTick',0:2:8,'YTick',-0.8:0.4:0.8);
xlabel(ax,'Time [s]','FontSize',h.fsLab);
ylabel(ax,'Load transfer ratio','FontSize',h.fsLab);
svChk('fh_ltr_true',C.LTR_true,[-0.90 0.90]);
svChk('fh_ltr_pred',C.LTR_p_dt10,[-0.90 0.90]);
svLeg(h,[hA hP hQ],{'Actual','Predicted (0.1 s)','Quasi-static'}, ...
    'fig_fh_ltr_pred',{'southeast','northeast','southwest','northwest'},[1 2]);
saveFullFig(h,'fig_fh_ltr_pred',out);
end

%% ============================================================== Fig. 10
function fh_ablation(T,out)
N = T.ablN; S = T.ablS; t = N.t_s;
eN = max(0,max(N.Md_ref_Nm-N.Md_hi_true_Nm,N.Md_lo_true_Nm-N.Md_ref_Nm));
eS = max(0,max(S.Md_ref_Nm-S.Md_hi_true_Nm,S.Md_lo_true_Nm-S.Md_ref_Nm));
twoLine(h_new('full'),t,eN,eS,['Bound violation [' u_Nm ']'],[0 300],0:100:300, ...
    'fig_fh_ablation_excess','fig_fh_ablation_excess_full',out);

twoLine(h_new('full'),t,N.Md_real_Nm-N.Md_ref_Nm,S.Md_real_Nm-S.Md_ref_Nm, ...
    ['Moment error [' u_Nm ']'],[-650 420],-600:200:400, ...
    'fig_fh_ablation_md_err','fig_fh_ablation_md_err_full',out);

cc = {'fl','fr','rl','rr'}; cols = {'L1','R1','L2','R2'};
yls = {[-240 300],[-260 380],[-450 1100],[-250 580]};
yts = {-200:100:300,-200:100:300,-400:200:1000,-200:200:400};
for q = 1:4
    c = cols{q};
    twoLine(h_new('half'),t,N.(['Fd_' c '_N'])-N.(['Fdes_' c '_N']), ...
        S.(['Fd_' c '_N'])-S.(['Fdes_' c '_N']),'Force error [N]', ...
        yls{q},yts{q},['fig_fh_ablation_fd_err_' cc{q}], ...
        ['fig_fh_ablation_fd_err_' cc{q} '_half'],out);
end
end

function h = h_new(sz)
h = newPanelFig(sz);
end

function twoLine(h,t,yN,yS,ylab,yl,yt,tag,name,out)
ax = h.ax; t = t(:);
hS = plot(ax,t,yS,'--','Color',[0 0 1],'LineWidth',h.lw);
hN = plot(ax,t,yN,'-','Color',[1 0 0],'LineWidth',h.lw);
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 8]); ylim(ax,yl); set(ax,'XTick',0:2:8,'YTick',yt);
xlabel(ax,'Time [s]','FontSize',h.fsLab);
ylabel(ax,ylab,'FontSize',h.fsLab);
svChk(tag,yN,yl); svChk([tag '_S'],yS,yl);
svLeg(h,[hN hS],{'NFL-GRU','Static-LUT'},tag, ...
    {'northeast','southeast','northwest','southwest'},[2 1]);
saveFullFig(h,tag,out);
end

%% ============================================================== Fig. 11
function fh_alloc(T,out)
C = T.FC; t = C.t_s;
h = newPanelFig('full'); ax = h.ax;
hF = svBand(ax,t,C.Mz_lo_Nm/1000,C.Mz_hi_Nm/1000,[0.70 0.80 0.92]);
hA = plot(ax,t,C.Mz_real_Nm/1000,'-','Color',[1 0 0],'LineWidth',h.lw);
hD = plot(ax,t,C.Mz_ref_Nm/1000,'--','Color',[0 0 0],'LineWidth',h.lw);
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 8]); ylim(ax,[-11.2 8.6]); set(ax,'XTick',0:2:8,'YTick',-10:5:5);
xlabel(ax,'Time [s]','FontSize',h.fsLab);
ylabel(ax,['Yaw moment [' u_kn ']'],'FontSize',h.fsLab);
svChk('alloc_mz',C.Mz_real_Nm/1000,[-11.2 8.6]);
svLeg(h,[hF hD hA],{'Feasible region','Desired moment','Actual moment'}, ...
    'fig_fh_alloc_mz',{'southeast','northeast','southwest','northwest'},[1 2]);
saveFullFig(h,'fig_fh_alloc_mz',out);

h = newPanelFig('full'); ax = h.ax;
hF = svBand(ax,t,C.Md_lo_Nm/1000,C.Md_hi_Nm/1000,[0.70 0.80 0.92]);
hA = plot(ax,t,C.Md_real_Nm/1000,'-','Color',[1 0 0],'LineWidth',h.lw);
hD = plot(ax,t,C.Md_ref_Nm/1000,'--','Color',[0 0 0],'LineWidth',h.lw);
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 8]); ylim(ax,[-5.6 4.0]); set(ax,'XTick',0:2:8,'YTick',-4:2:4);
xlabel(ax,'Time [s]','FontSize',h.fsLab);
ylabel(ax,['Roll moment [' u_kn ']'],'FontSize',h.fsLab);
svChk('alloc_md',C.Md_real_Nm/1000,[-5.6 4.0]);
svLeg(h,[hF hD hA],{'Feasible region','Desired moment','Actual moment'}, ...
    'fig_fh_alloc_md',{'southeast','northeast','southwest','northwest'},[1 2]);
saveFullFig(h,'fig_fh_alloc_md',out);

cl = {[0 0 0],[1 0 0],[0 0 1],[0 1 0]}; ls = {'-','--','-.',':'}; lb = {'FL','FR','RL','RR'};
h = newPanelFig('half'); ax = h.ax;
Y = [C.Tb_L1_Nm C.Tb_R1_Nm C.Tb_L2_Nm C.Tb_R2_Nm]/1000; hs = gobjects(1,4);
for k = 1:4, hs(k) = plot(ax,t,Y(:,k),ls{k},'Color',cl{k},'LineWidth',h.lw); end
xlim(ax,[0 8]); ylim(ax,[-0.05 2.5]); set(ax,'XTick',0:2:8,'YTick',0:0.5:2.5);
xlabel(ax,'Time [s]','FontSize',h.fsLab);
ylabel(ax,['Brake torque [' u_kn ']'],'FontSize',h.fsLab);
svChk('fh_tb4',Y(:),[-0.05 2.5]);
svLeg(h,hs,lb,'fig_fh_tb4',{'northeast','southeast','northwest','southwest'},[2 1]);
saveFullFig(h,'fig_fh_tb4',out);

h = newPanelFig('half'); ax = h.ax;
Y = [C.Fd_L1_N C.Fd_R1_N C.Fd_L2_N C.Fd_R2_N]/1000; hs = gobjects(1,4);
for k = 1:4, hs(k) = plot(ax,t,Y(:,k),ls{k},'Color',cl{k},'LineWidth',h.lw); end
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 8]); ylim(ax,[-2.5 5.0]); set(ax,'XTick',0:2:8,'YTick',-2:2:4);
xlabel(ax,'Time [s]','FontSize',h.fsLab);
ylabel(ax,'Damping force [kN]','FontSize',h.fsLab);
svChk('fh_fd4',Y(:),[-2.5 5.0]);
svLeg(h,hs,lb,'fig_fh_fd4',{'northeast','southeast','northwest','southwest'},[2 1]);
saveFullFig(h,'fig_fh_fd4',out);
end

%% ============================================================== Fig. 12
function fh_abc(T,out)
h = newPanelFig('full'); ax = h.ax;
plot(ax,[0 8],[0.8 0.8],'--','Color',[1 0 0],'LineWidth',0.70,'HandleVisibility','off');
plot(ax,[0 8],[-0.8 -0.8],'--','Color',[1 0 0],'LineWidth',0.70,'HandleVisibility','off');
hS = svCtrl(h,T.FC.t_s,T.FC.LTR_true,T.FB.t_s,T.FB.LTR_true,T.FA.t_s,T.FA.LTR_true);
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 8]); ylim(ax,[-1.02 1.02]); set(ax,'XTick',0:2:8,'YTick',-1:0.5:1);
xlabel(ax,'Time [s]','FontSize',h.fsLab); ylabel(ax,'Load transfer ratio','FontSize',h.fsLab);
svChk('fh_ltr_abc',T.FA.LTR_true,[-1.02 1.02]);
svLeg(h,hS,svNames(),'fig_fh_ltr',{'northeast','southeast','northwest','southwest'},[1 2]);
saveFullFig(h,'fig_fh_ltr',out);

h = newPanelFig('full'); ax = h.ax;
hS = svCtrl(h,T.FC.t_s,T.FC.Mz_real_Nm/1000,T.FB.t_s,T.FB.Mz_real_Nm/1000, ...
    T.FA.t_s,T.FA.Mz_real_Nm/1000);
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 8]); ylim(ax,[-11.0 8.2]); set(ax,'XTick',0:2:8,'YTick',-10:5:5);
xlabel(ax,'Time [s]','FontSize',h.fsLab); ylabel(ax,['Yaw moment [' u_kn ']'],'FontSize',h.fsLab);
svChk('fh_mz_real',T.FC.Mz_real_Nm/1000,[-11.0 8.2]);
svLeg(h,hS,svNames(),'fig_fh_mz',{'southeast','northeast','southwest','northwest'},[1 2]);
saveFullFig(h,'fig_fh_mz',out);

h = newPanelFig('full'); ax = h.ax;
hS = plot(ax,T.FB.t_s,T.FB.eta,'--','Color',[0 0 1],'LineWidth',h.lw);
hT = plot(ax,T.FC.t_s,T.FC.eta,'-','Color',[1 0 0],'LineWidth',h.lw);
xlim(ax,[0 8]); ylim(ax,[-0.08 1.10]); set(ax,'XTick',0:2:8,'YTick',[0 1]);
xlabel(ax,'Time [s]','FontSize',h.fsLab); ylabel(ax,'Risk factor','FontSize',h.fsLab);
svChk('fh_eta',T.FC.eta,[-0.08 1.10]);
svLeg(h,[hT hS],{'TTI-MPC','Static-MPC'},'fig_fh_eta', ...
    {'northeast','northwest','southeast','southwest'},[1 2]);
saveFullFig(h,'fig_fh_eta',out);
end

%% ========================================================== Figs. 13, 14
function dock(T,out)
h = newPanelFig('full'); ax = h.ax; m = T.mu.Xpath_m <= 300;
hT = plot(ax,T.mu.Xpath_m(m),T.mu.mu_true(m),'--','Color',[0 0 0],'LineWidth',h.lw);
hE = plot(ax,T.mu.Xpath_m(m),T.mu.mu_Zhang23_80ms(m),'-','Color',[1 0 0],'LineWidth',h.lw);
xlim(ax,[0 300]); ylim(ax,[0.25 1.0]); set(ax,'XTick',0:100:300,'YTick',0.2:0.2:1);
xlabel(ax,'Longitudinal displacement [m]','FontSize',h.fsLab);
ylabel(ax,'Friction coefficient','FontSize',h.fsLab);
svChk('dock_mu_true',T.mu.mu_true(m),[0.25 1.0]);
svChk('dock_mu_est',T.mu.mu_Zhang23_80ms(m),[0.25 1.0]);
svLeg(h,[hT hE],{'True friction','Estimated friction'},'fig_dock80_mu', ...
    {'northeast','southeast','southwest','northwest'},[1 2]);
saveFullFig(h,'fig_dock80_mu',out);

% xy with bottom-left curve-free inset, arrow, and top legend
h = newPanelFig('half'); ax = h.ax;
hR = plot(ax,T.ref.X_m,T.ref.Y_m,':','Color',[0 0 0],'LineWidth',h.lw);
hS = svCtrl(h,T.C.Xcg_m,T.C.Ycg_m,T.B.Xcg_m,T.B.Ycg_m,T.A.Xcg_m,T.A.Ycg_m);
xlim(ax,[0 300]); ylim(ax,[-3.2 6.4]); set(ax,'XTick',0:100:300,'YTick',-2:2:6);
xlabel(ax,'Longitudinal displacement [m]','FontSize',h.fsLab);
ylabel(ax,'Lateral displacement [m]','FontSize',h.fsLab);
rectangle(ax,'Position',[148 -0.82 54 0.98],'EdgeColor',[0.25 0.25 0.25], ...
    'LineStyle','--','LineWidth',0.45,'HandleVisibility','off');
ai = svInset(h,svDataBox(h,[5 124],[-3.02 -0.35]));
mI = T.ref.X_m >= 148 & T.ref.X_m <= 202;
mA = T.A.Xcg_m >= 148 & T.A.Xcg_m <= 202;
mB = T.B.Xcg_m >= 148 & T.B.Xcg_m <= 202;
mC = T.C.Xcg_m >= 148 & T.C.Xcg_m <= 202;
plot(ai,T.ref.X_m(mI),T.ref.Y_m(mI),':','Color',[0 0 0],'LineWidth',0.78);
plot(ai,T.A.Xcg_m(mA),T.A.Ycg_m(mA),'-','Color',[0 1 0],'LineWidth',0.78);
plot(ai,T.B.Xcg_m(mB),T.B.Ycg_m(mB),'--','Color',[0 0 1],'LineWidth',0.78);
plot(ai,T.C.Xcg_m(mC),T.C.Ycg_m(mC),'-.','Color',[1 0 0],'LineWidth',0.78);
xlim(ai,[148 202]); ylim(ai,[-0.82 0.16]); set(ai,'XTick',[],'YTick',[]);
svArrow(h,[148 -0.45],[125 -1.20]);
svChk('dock_xy',T.C.Ycg_m,[-3.2 6.4]);
svLeg(h,[hS hR],[svNames() {'Reference'}],'fig_dock80_xy', ...
    {'north'},[2],false);
saveFullFig(h,'fig_dock80_xy',out);

% ey without ideal
h = newPanelFig('half'); ax = h.ax;
hS = svCtrl(h,T.C.Xcg_m,T.C.ey_m,T.B.Xcg_m,T.B.ey_m,T.A.Xcg_m,T.A.ey_m);
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 300]); ylim(ax,[-2.0 3.0]); set(ax,'XTick',0:100:300,'YTick',-2:1:3);
xlabel(ax,'Longitudinal displacement [m]','FontSize',h.fsLab);
ylabel(ax,'Lateral error [m]','FontSize',h.fsLab);
svChk('dock_ey',T.A.ey_m,[-2.0 3.0]);
svLeg(h,hS,svNames(),'fig_dock80_ey',{'northeast','northwest','southeast','southwest'},[1 2]);
saveFullFig(h,'fig_dock80_ey',out);

% sw with bottom-left curve-free inset and arrow
h = newPanelFig('full'); ax = h.ax;
hS = svCtrl(h,T.C.t_s,T.C.SW_deg,T.B.t_s,T.B.SW_deg,T.A.t_s,T.A.SW_deg);
xlim(ax,[0 14]); ylim(ax,[-650 780]); set(ax,'XTick',0:2:14,'YTick',-600:300:600);
xlabel(ax,'Time [s]','FontSize',h.fsLab); ylabel(ax,'Steering wheel [deg]','FontSize',h.fsLab);
rectangle(ax,'Position',[5.0 -300 1.4 310],'EdgeColor',[0.25 0.25 0.25], ...
    'LineStyle','--','LineWidth',0.45,'HandleVisibility','off');
ai = svInset(h,svDataBox(h,[0.45 4.15],[-610 -140]));
mS = T.A.t_s >= 5.0 & T.A.t_s <= 6.4;
plot(ai,T.A.t_s(mS),T.A.SW_deg(mS),'-','Color',[0 1 0],'LineWidth',1.0);
plot(ai,T.B.t_s(mS),T.B.SW_deg(mS),'--','Color',[0 0 1],'LineWidth',1.0);
plot(ai,T.C.t_s(mS),T.C.SW_deg(mS),'-.','Color',[1 0 0],'LineWidth',1.0);
xlim(ai,[5.0 6.4]); ylim(ai,[-300 10]); set(ai,'XTick',[],'YTick',[]);
svArrow(h,[5.0 -210],[4.20 -330]);
svChk('dock_sw',T.A.SW_deg,[-650 780]);
svLeg(h,hS,svNames(),'fig_dock80_sw',{'northeast','southeast','northwest'},[1 2]);
saveFullFig(h,'fig_dock80_sw',out);

h = newPanelFig('full'); ax = h.ax;
hS = svCtrl(h,T.C.t_s,T.C.Mz_real_Nm/1000,T.B.t_s,T.B.Mz_real_Nm/1000, ...
    T.A.t_s,T.A.Mz_real_Nm/1000);
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 14]); ylim(ax,[-3.2 2.7]); set(ax,'XTick',0:2:14,'YTick',-3:1:2);
xlabel(ax,'Time [s]','FontSize',h.fsLab); ylabel(ax,['Yaw moment [' u_kn ']'],'FontSize',h.fsLab);
svChk('dock_mz',T.B.Mz_real_Nm/1000,[-3.2 2.7]);
svLeg(h,hS,svNames(),'fig_dock80_mz',{'southeast','northeast','southwest','northwest'},[1 2]);
saveFullFig(h,'fig_dock80_mz',out);

h = newPanelFig('full'); ax = h.ax;
hS = plot(ax,T.B.t_s,T.B.eta,'--','Color',[0 0 1],'LineWidth',h.lw);
hT = plot(ax,T.C.t_s,T.C.eta,'-','Color',[1 0 0],'LineWidth',h.lw);
xlim(ax,[0 14]); ylim(ax,[-0.08 1.10]); set(ax,'XTick',0:2:14,'YTick',[0 1]);
xlabel(ax,'Time [s]','FontSize',h.fsLab); ylabel(ax,'Risk factor','FontSize',h.fsLab);
svChk('dock_eta',T.C.eta,[-0.08 1.10]);
svLeg(h,[hT hS],{'TTI-MPC','Static-MPC'},'fig_dock80_eta', ...
    {'northeast','northwest','southeast','southwest'},[1 2]);
saveFullFig(h,'fig_dock80_eta',out);
end

function ax = svInset(h,pos)
ax = axes('Parent',h.f,'Units','centimeters','Position',pos);
hold(ax,'on'); grid(ax,'on'); box(ax,'on');
set(ax,'FontName','Times New Roman','FontSize',4.8,'LineWidth',0.40, ...
    'TickDir','in','GridAlpha',0.15,'GridLineStyle',':','Color','w');
set(ax,'Layer','top');
end

function pos = svDataBox(h,xr,yr)
xl = xlim(h.ax); yl = ylim(h.ax);
x0 = h.ap(1) + (xr(1) - xl(1)) / diff(xl) * h.ap(3);
y0 = h.ap(2) + (yr(1) - yl(1)) / diff(yl) * h.ap(4);
w  = diff(xr) / diff(xl) * h.ap(3);
ht = diff(yr) / diff(yl) * h.ap(4);
pos = [x0 y0 w ht];
end

function svArrow(h,p1,p2)
xl = xlim(h.ax); yl = ylim(h.ax);
xn = (h.ap(1) + ([p1(1) p2(1)] - xl(1)) / diff(xl) * h.ap(3)) / h.W;
yn = (h.ap(2) + ([p1(2) p2(2)] - yl(1)) / diff(yl) * h.ap(4)) / h.H;
annotation(h.f,'arrow',xn,yn,'HeadStyle','vback2', ...
    'HeadLength',4.5,'HeadWidth',3.5,'LineWidth',0.55,'Color',[0.20 0.20 0.20]);
end

%% ======================================================== Fig. 16 and Fig. 17
function hil(T,out)
h = newPanelFig('half'); ax = h.ax;
hR = plot(ax,T.ref.X_m,T.ref.Y_m,':','Color',[0 0 0],'LineWidth',h.lw);
hS = svCtrl(h,T.HC.Xcg_m,T.HC.Ycg_m,T.HB.Xcg_m,T.HB.Ycg_m,T.HA.Xcg_m,T.HA.Ycg_m);
xlim(ax,[0 300]); ylim(ax,[-4.4 4.4]); set(ax,'XTick',0:100:300,'YTick',-4:2:4);
xlabel(ax,'Longitudinal displacement [m]','FontSize',h.fsLab);
ylabel(ax,'Lateral displacement [m]','FontSize',h.fsLab);
svChk('hil_xy',T.HA.Ycg_m,[-4.4 4.4]);
svLeg(h,[hS hR],[svNames() {'Reference'}],'fig_hil_xy', ...
    {'southwest','northeast','southeast','northwest'},[2 1]);
saveFullFig(h,'fig_hil_xy',out);

h = newPanelFig('half'); ax = h.ax;
hS = svCtrl(h,T.HC.Xcg_m,T.HC.ey_m,T.HB.Xcg_m,T.HB.ey_m,T.HA.Xcg_m,T.HA.ey_m);
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 300]); ylim(ax,[-4.2 4.2]); set(ax,'XTick',0:100:300,'YTick',-4:2:4);
xlabel(ax,'Longitudinal displacement [m]','FontSize',h.fsLab);
ylabel(ax,'Lateral error [m]','FontSize',h.fsLab);
svChk('hil_ey',T.HA.ey_m,[-4.2 4.2]);
svLeg(h,hS,svNames(),'fig_hil_ey',{'northeast','southeast','northwest','southwest'},[1 2]);
saveFullFig(h,'fig_hil_ey',out);

h = newPanelFig('full'); ax = h.ax;
hS = svCtrl(h,T.HC.t_s,T.HC.SW_deg,T.HB.t_s,T.HB.SW_deg,T.HA.t_s,T.HA.SW_deg);
xlim(ax,[0 12.6]); ylim(ax,[-780 780]); set(ax,'XTick',0:2:12,'YTick',-600:300:600);
xlabel(ax,'Time [s]','FontSize',h.fsLab); ylabel(ax,'Steering wheel [deg]','FontSize',h.fsLab);
svChk('hil_sw',T.HA.SW_deg,[-780 780]);
svLeg(h,hS,svNames(),'fig_hil_sw',{'southeast','northeast','southwest','northwest'},[1 2]);
saveFullFig(h,'fig_hil_sw',out);

h = newPanelFig('full'); ax = h.ax;
hS = svCtrl(h,T.HC.t_s,T.HC.r_degps,T.HB.t_s,T.HB.r_degps,T.HA.t_s,T.HA.r_degps);
yline(ax,0,'-','Color',[0.2 0.2 0.2],'LineWidth',h.lwZero,'HandleVisibility','off');
xlim(ax,[0 12.6]); ylim(ax,[-17 17]); set(ax,'XTick',0:2:12,'YTick',-15:5:15);
xlabel(ax,'Time [s]','FontSize',h.fsLab); ylabel(ax,'Yaw rate [deg/s]','FontSize',h.fsLab);
svChk('hil_r',T.HA.r_degps,[-17 17]);
svLeg(h,hS,svNames(),'fig_hil_r',{'southeast','northeast','southwest','northwest'},[1 2]);
saveFullFig(h,'fig_hil_r',out);

h = newPanelFig('full'); ax = h.ax;
hS = plot(ax,T.HB.t_s,T.HB.eta,'--','Color',[0 0 1],'LineWidth',h.lw);
hT = plot(ax,T.HC.t_s,T.HC.eta,'-','Color',[1 0 0],'LineWidth',h.lw);
xlim(ax,[0 12.6]); ylim(ax,[-0.08 1.10]); set(ax,'XTick',0:2:12,'YTick',[0 1]);
xlabel(ax,'Time [s]','FontSize',h.fsLab); ylabel(ax,'Risk factor','FontSize',h.fsLab);
svChk('hil_eta',T.HC.eta,[-0.08 1.10]);
svLeg(h,[hT hS],{'TTI-MPC','Static-MPC'},'fig_hil_eta', ...
    {'northeast','northwest','southeast','southwest'},[1 2]);
saveFullFig(h,'fig_hil_eta',out);

C = T.hil; m = (C.t_s > 0) & (C.QP_Iter >= 1);
h = newPanelFig('half'); ax = h.ax;
plot(ax,C.t_s(m),C.CtrlTime_ms(m),'-','Color',[1 0 0],'LineWidth',h.lw);
xlim(ax,[0 12.5]); ylim(ax,[0 10]); set(ax,'XTick',0:2:12,'YTick',0:2:10);
xlabel(ax,'Time [s]','FontSize',h.fsLab); ylabel(ax,'Computation time [ms]','FontSize',h.fsLab);
svChk('hil_time',C.CtrlTime_ms(m),[0 10]);
fprintf('AUDIT fig_hil_time peak=%.3f mean=%.3f ms\n',max(C.CtrlTime_ms(m)),mean(C.CtrlTime_ms(m)));
saveFullFig(h,'fig_hil_time',out);

h = newPanelFig('half'); ax = h.ax;
plot(ax,C.t_s(m),C.QP_Iter(m),'-','Color',[1 0 0],'LineWidth',h.lw);
xlim(ax,[0 12.5]); ylim(ax,[0 10.8]); set(ax,'XTick',0:2:12,'YTick',0:2:10);
xlabel(ax,'Time [s]','FontSize',h.fsLab); ylabel(ax,'QP iterations','FontSize',h.fsLab);
svChk('hil_qp',C.QP_Iter(m),[0 10.8]);
fprintf('AUDIT fig_hil_qp_iter peak=%d mean=%.3f\n',max(C.QP_Iter(m)),mean(C.QP_Iter(m)));
saveFullFig(h,'fig_hil_qp_iter',out);
end

%% ================================================================ helpers
function hs = svCtrl(h,xC,yC,xB,yB,xA,yA)
hs = gobjects(1,3);
hs(1) = plot(h.ax,xA,yA,'-', 'Color',[0 1 0],'LineWidth',h.lw);
hs(2) = plot(h.ax,xB,yB,'--','Color',[0 0 1],'LineWidth',h.lw);
hs(3) = plot(h.ax,xC,yC,'-.','Color',[1 0 0],'LineWidth',h.lw);
end

function L = svNames()
L = {'Fixed-MPC','Static-MPC','TTI-MPC'};
end

function hF = svBand(ax,t,lo,hi,fc)
t = t(:); lo = lo(:); hi = hi(:);
ok = isfinite(t) & isfinite(lo) & isfinite(hi);
hF = patch(ax,[t(ok); flipud(t(ok))],[lo(ok); flipud(hi(ok))],fc,'EdgeColor','none');
uistack(hF,'bottom');
end

function svLeg(h,hs,labs,tag,corners,ncList,allowExtra)
if nargin < 7, allowExtra = true; end
if h.half, fss = [6.0 5.5]; else, fss = [6.2 5.8]; end
if allowExtra
    extra = {'center','north','south','east','west'};
    for q = 1:numel(extra)
        if ~any(strcmpi(corners,extra{q})), corners{end+1} = extra{q}; end
    end
end
bestN = inf; bestLG = []; bestLoc = corners{1}; bestCfg = [fss(1) ncList(1)];
for j = 1:numel(fss)
    for ic = 1:numel(ncList)
        for c = 1:numel(corners)
            st = svLegStyle(h,fss(j),ncList(ic));
            [lg,n,loc] = compactLegend(h.f,h.ax,hs,labs,corners{c},st,tag,2*2.54/300,true);
            if svBleed(h,lg), n = max(n,1e6); end
            if n < bestN
                if ~isempty(bestLG) && isgraphics(bestLG), delete(bestLG); end
                bestN = n; bestLG = lg; bestLoc = loc; bestCfg = [fss(j) ncList(ic)];
            else
                if isgraphics(lg), delete(lg); end
            end
            if n == 0, break; end
        end
        if bestN == 0, break; end
    end
    if bestN == 0, break; end
end
if isgraphics(bestLG)
    bestLG.LineWidth = 0.35*h.half + 0.40*(~h.half);
    uistack(bestLG,'top');
end
fprintf('AUDIT %-24s legend fs=%.1f cols=%d loc=%s overlap_count=%d\n', ...
    tag,bestCfg(1),bestCfg(2),upper(bestLoc),bestN);
if bestN > 0, fprintf('WARNING_OVERLAP %s count=%d\n',tag,bestN); end
end

function st = svLegStyle(h,fs,ncols)
if h.half
    if fs >= 6, tok=8.5; row=7.2; padY=1.2; padL=2.0; padR=2.0;
    else,       tok=8.5; row=6.3; padY=1.0; padL=1.8; padR=1.8; end
else
    tok=10.0; row=7.3; padY=1.4; padL=1.4; padR=1.6;
end
st = struct('fs',fs,'row',row,'rowS',row,'padY',padY,'padL',padL, ...
    'padR',padR,'tok',tok,'gap',2.0,'patch',3.0,'colGap',2.0,'ncols',ncols);
end

function svLegBottom(h,hs,labs,tag)
st = svLegStyle(h,5.5,2);
[lg,n,loc] = compactLegend(h.f,h.ax,hs,labs,'south',st,tag,2*2.54/300,true);
if isgraphics(lg)
    lg.LineWidth = 0.35*h.half + 0.40*(~h.half);
    uistack(lg,'top');
end
fprintf('AUDIT %-24s legend fs=5.5 cols=2 loc=SOUTH overlap_count=%d\n',tag,n);
end

function bad = svBleed(h,lg)
lg.Units = 'centimeters'; lp = lg.Position;
bad = lp(3) > h.ap(3)-0.02 || lp(4) > h.ap(4)-0.02;
end

function svChk(name,y,yl)
y = y(isfinite(y));
fprintf('DATA %-22s min=%9.3f max=%9.3f  ylim=[%8.3f %8.3f]\n', ...
    name,min(y),max(y),yl(1),yl(2));
if min(y) < yl(1)-1e-6 || max(y) > yl(2)+1e-6
    fprintf('WARNING_DATA_CLIP %s\n',name);
end
end

function s = u_kn
s = ['kN' char(183) 'm'];
end

function s = u_Nm
s = ['N' char(183) 'm'];
end
