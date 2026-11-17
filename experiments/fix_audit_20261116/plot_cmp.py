import numpy as np, scipy.io as sio
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
for _f in [r'C:\Windows\Fonts\msyh.ttc', r'C:\Windows\Fonts\simhei.ttf']:
    try:
        font_manager.fontManager.addfont(_f)
    except Exception:
        pass
plt.rcParams['font.sans-serif'] = ['Microsoft YaHei','SimHei','DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False
from pathlib import Path

ROOT = Path(r'D:\OneDrive - mail.scut.edu.cn\Thesis\Code\Controller\MAIN\experiments\fix_audit_20261116')
OUT  = ROOT/'figs'; OUT.mkdir(exist_ok=True)
ISW  = 18.57

def load(tag):
    S = sio.loadmat(ROOT/'results'/f'{tag}.mat', squeeze_me=True, struct_as_record=False)
    return np.asarray(S['D'], float), np.ravel(np.asarray(S['t'], float))

def fig_pair(base_tag, mh_tag, title, fname):
    Db, t = load(base_tag); Dm, tm = load(mh_tag)
    n = min(Db.shape[1], Dm.shape[1]); Db=Db[:,:n]; Dm=Dm[:,:n]; t=(t[:n]+tm[:n])/2
    sig = dict(ey=0, epsi=1, LTR=4, Md=5, Mz=17, delta=18, Vx=19)
    if fname=='cmp_fishhook':
        # FishHook 由 CarSim 外部转向驱动、AFS 关闭，SW≡0，delta 无意义 -> 改用车速
        cfg = [('ey','横向误差 $e_y$ [m]',1.0),
               ('epsi','航向误差 $e_\psi$ [deg]',180/np.pi),
               ('LTR','载荷转移率 LTR [-]',1.0),
               ('Md','减振器力矩 $M_d$ [N·m]',1.0),
               ('Mz','差动制动 $M_z$ [N·m]',1.0),
               ('Vx','车速 $V_x$ [km/h]',3.6)]
    else:
        cfg = [('ey','横向误差 $e_y$ [m]',1.0),
               ('epsi','航向误差 $e_\psi$ [deg]',180/np.pi),
               ('LTR','载荷转移率 LTR [-]',1.0),
               ('Md','减振器力矩 $M_d$ [N·m]',1.0),
               ('Mz','差动制动 $M_z$ [N·m]',1.0),
               ('delta','前轮转角 $\delta$ [deg]',1/ISW)]
    fig, axs = plt.subplots(3,2, figsize=(11,8.5), sharex=True)
    for ax,(k,lab,sc) in zip(axs.ravel(), cfg):
        ax.plot(t, Db[sig[k]]*sc, lw=1.1, color='#888888', label='基线（均匀步长 + 远场保持 $M_d$）')
        ax.plot(t, Dm[sig[k]]*sc, lw=1.1, color='#1f77b4', label='多时域（非均匀 + 远场释放）')
        ax.set_ylabel(lab); ax.grid(alpha=.3)
        if k=='LTR': ax.axhline(0.8, ls='--', lw=.9, color='r'); ax.set_ylim(0,1.0)
        if k=='Md':  ax.plot(t, Dm[6], lw=.8, ls='--', color='#ff7f0e', label='$M_d$ 命令（多时域）')
    for ax in axs[-1]: ax.set_xlabel('时间 [s]')
    axs[0,0].legend(fontsize=8, loc='best')
    fig.suptitle(title, fontsize=12)
    fig.tight_layout()
    fig.savefig(OUT/f'{fname}.pdf', bbox_inches='tight')
    fig.savefig(OUT/f'{fname}.png', dpi=300, bbox_inches='tight')
    plt.close(fig)
    print('saved', fname)

fig_pair('F1_uni_hold','F4_nu_rel', 'FishHook 80 km/h（cargo 170 kg，Np=20 / Nc=10 / 视界 1.0 s）','cmp_fishhook')
fig_pair('S1_base','S2_mh',       'Slalom 80 km/h（Np=20 / Nc=10 / 视界 1.0 s）','cmp_slalom')
