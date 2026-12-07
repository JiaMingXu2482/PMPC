# -*- coding: utf-8 -*-
"""V4 CDC figure data: fixed ST_r2 windows + RLF full panel + LUT surface."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import scipy.io as sio
import torch

ROOT = Path(r"D:/OneDrive - mail.scut.edu.cn/Thesis/Code")
PKG = ROOT / "TVT_TTI_GitHub_Release/01_CDC_Damper_SSNN"
EXP = PKG / "experiments/v23_baselines_eischens2025"
V23 = PKG / "experiments/v23_improved_fwd"
DATA = PKG / "data/Parsed_v19_F42_I42"
OLD = ROOT / "Controller/EXP_DUALRES_TTI/diag_v26/v23_cdc_fig_data_v3.mat"
OUT = ROOT / "Controller/EXP_DUALRES_TTI/diag_v26/v23_cdc_fig_data_v4.mat"
sys.path[:0] = [str(EXP), str(V23), str(PKG / "training_code")]

from v20_data import read_dataset, normalization, sample  # noqa: E402
from v22_models import V22Model  # noqa: E402
from models_baselines import StaticNFLMLP, EischensNLCSNN_RK4  # noqa: E402

dev = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
ST_NAME = "ST_10mm_Vel0.13_step5_0_1.6A_r2"
RLF_NAME = "RLF_RMS10mm_2Hz_r1"
A0, A1 = 4800, 6800          # Row 1, 2.0 s
B0, B1 = 5900, 6300          # Row 2, 1.10..1.50 s on the parent axis
C0, C1 = 3250, 7750          # Row 3, 4.5 s


def load_models():
    out = {}
    m = StaticNFLMLP()
    ck = torch.load(EXP / "runs/static_mlp_s7_clean/best_pooled.pth",
                    map_location="cpu", weights_only=False)
    m.load_state_dict(ck["state_dict"]); out["static"] = m.to(dev).eval()
    m = EischensNLCSNN_RK4()
    ck = torch.load(EXP / "runs/eischens_rk4_s7_clean/best_pooled.pth",
                    map_location="cpu", weights_only=False)
    m.load_state_dict(ck["state_dict"]); out["eischens"] = m.to(dev).eval()
    m = V22Model("E0")
    ck = torch.load(V23 / "runs/E0_PhysReg_mono10ms_ft_s7/best_balanced.pth",
                    map_location="cpu", weights_only=True)
    m.load_state_dict(ck["state_dict"]); out["proposed"] = m.to(dev).eval()
    return out


def pack(t, x, cur, Ft, Fs, Fe, Fp):
    return dict(t=np.asarray(t, float), x=np.asarray(x, float),
                I=np.asarray(cur, float), Ft=np.asarray(Ft, float),
                Fs=np.asarray(Fs, float), Fe=np.asarray(Fe, float),
                Fp=np.asarray(Fp, float))


def rmse(a, b):
    return float(np.sqrt(np.mean((a - b) ** 2)))


def main():
    print("DEVICE", dev)
    train = read_dataset(str(DATA), "train")
    val = read_dataset(str(DATA), "validation")
    norm = normalization(train)
    models = load_models()
    items = {it["name"]: it for it in val}
    it = items[ST_NAME]
    u, _f, _v = sample(it, norm)
    with torch.no_grad():
        pr = {k: m(u.to(dev))[0].float().cpu().numpy() * float(norm["f_scale"])
              for k, m in models.items()}
    v = it["values"].numpy()
    pos, cur, Ft = v[:, 0], v[:, 3], v[:, 5]
    N = len(Ft)
    assert N > A1 and B1 <= N

    tA = np.arange(A0, A1) / 1000.0 - A0 / 1000.0
    W1 = pack(tA, pos[A0:A1], cur[A0:A1], Ft[A0:A1],
              pr["static"][A0:A1], pr["eischens"][A0:A1], pr["proposed"][A0:A1])
    tB = np.arange(B0, B1) / 1000.0 - A0 / 1000.0
    W2 = pack(tB, pos[B0:B1], cur[B0:B1], Ft[B0:B1],
              pr["static"][B0:B1], pr["eischens"][B0:B1], pr["proposed"][B0:B1])
    it3 = items[RLF_NAME]
    u3, _f3, _v3 = sample(it3, norm)
    with torch.no_grad():
        pr3 = {k: m(u3.to(dev))[0].float().cpu().numpy() * float(norm["f_scale"])
               for k, m in models.items()}
    v3 = it3["values"].numpy()
    tC = np.arange(C0, C1) / 1000.0 - C0 / 1000.0
    W3 = pack(tC, v3[C0:C1, 0], v3[C0:C1, 3], v3[C0:C1, 5],
              pr3["static"][C0:C1], pr3["eischens"][C0:C1], pr3["proposed"][C0:C1])

    for tag, W in (("A", W1), ("B", W2), ("C", W3)):
        print("ROW%s n=%d t=%.3f..%.3f I=%.3f..%.3f pos=%.2f..%.2f" %
              (tag, len(W["t"]), W["t"][0], W["t"][-1], W["I"].min(),
               W["I"].max(), W["x"].min(), W["x"].max()))
        for k in ("proposed", "eischens", "static"):
            print("   %-9s RMSE %.2f N" % (k, rmse(W[{"proposed":"Fp","eischens":"Fe","static":"Fs"}[k]], W["Ft"])))

    old = sio.loadmat(str(OLD), squeeze_me=True, struct_as_record=False)
    V = np.asarray(old["V"], float).ravel()
    I = np.asarray(old["I"], float).ravel()
    F = np.asarray(old["F"], float)
    S = np.empty(3, dtype=object); S[0], S[1], S[2] = W1, W2, W3
    sio.savemat(OUT, dict(S=S, V=V.reshape(1, -1), I=I.reshape(1, -1), F=F,
                          st_name=ST_NAME, rlf_name=RLF_NAME))
    print("SAVED", OUT)
    print("CDC_V4_PREP_DONE")


if __name__ == "__main__":
    main()
