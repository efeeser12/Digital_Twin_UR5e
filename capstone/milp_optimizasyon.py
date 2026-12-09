"""
Capstone I - Isletme ekibi: katalog + bekleme -> MILP secim -> tam cevrim dogrulama  (v2, senaryo A/B)

Kullanim:
    python milp_optimizasyon.py                              # A ve B icin optimizasyon + cikti dosyalari
    python milp_optimizasyon.py --replay replay.csv          # + %5 tam cevrim kontrolu

Girdi dosyalari (ayni klasorde): catalog_v2_A.csv, catalog_v2_B.csv, waits_v2_A.csv, waits_v2_B.csv

Bir cevrim = O1 -> W1_grasp -> O2 -> W2_release -> O3
Model (her senaryo S ve yuk L icin ayri):
    x[o,c] = 1  ->  o operasyonunda c adayi secildi
    min  sum E[o,c] * x[o,c]                         (+ sabit bekleme enerjisi)
    s.t. sum_c x[o,c] = 1                  her operasyon icin
         sum T[o,c] * x[o,c] + T_bekleme <= takt     cevrim suresi siniri
         x[o,c] = 0 eger feasible = 0
         x ikili
Takt degeri taranarak (epsilon-kisit yontemi) sure-enerji Pareto egrisi cikarilir.
"""
import sys, json, glob
import numpy as np
import pandas as pd
from scipy.optimize import milp, LinearConstraint, Bounds

OPS = ["O1", "O2", "O3"]
E_MOT, E_ELEC = "E_motion_Wh", "E_elec_Wh"
SAPMA_LIMIT = 5.0  # yuzde


def yukle():
    kat = pd.concat([pd.read_csv(f) for f in sorted(glob.glob("catalog_v2_*.csv"))], ignore_index=True)
    bek = pd.concat([pd.read_csv(f) for f in sorted(glob.glob("waits_v2_*.csv"))], ignore_index=True)
    return kat, bek


def veri_kontrol(kat, bek):
    notlar = []
    for S, d in kat.groupby("scenario"):
        beklenen = d.op_id.nunique() * d.cand_id.nunique() * d.load_kg.nunique()
        notlar.append(f"[{S}] {len(d)} satir (beklenen {beklenen}), surum {', '.join(d.version.unique())}")
        if d.duplicated(["op_id", "cand_id", "load_kg"]).any():
            notlar.append(f"[{S}] UYARI: tekrar eden (op, aday, yuk)")
        inf = d[d.feasible == 0]
        notlar.append(f"[{S}] elenen aday: {len(inf)}" +
                      ("" if inf.empty else "  -> " + ", ".join(f"{r.op_id}/{r.cand_id}/{r.load_kg}kg ({r.reason})" for r in inf.itertuples())))
        num = ["T_s", E_MOT, E_ELEC]
        for op in OPS:
            x = d[d.op_id == op]
            if all(np.allclose(x[x.load_kg == L].sort_values("cand_id")[num].values,
                               x[x.load_kg == 0].sort_values("cand_id")[num].values) for L in x.load_kg.unique()):
                notlar.append(f"[{S}] {op}: yuk sonucu degistirmiyor")
        p = (d[E_ELEC] - d[E_MOT]) / d.T_s * 3600
        notlar.append(f"[{S}] E_elec - E_motion = {p.mean():.1f} W x sure (std {p.std():.2e})")
        key = ["op_id", "load_kg", "T_s", E_ELEC]
        dup = d[d.duplicated(key, keep=False)].groupby(key).cand_id.apply(lambda s: "=".join(sorted(s)))
        if len(dup):
            notlar.append(f"[{S}] ayni sonucu veren adaylar: " + ", ".join(sorted(set(dup))))
    for (S, L), b in bek.groupby(["scenario", "load_kg"]):
        if len(b) != 2:
            notlar.append(f"UYARI: [{S}] {L} kg icin {len(b)} bekleme satiri")
    return notlar


def bekleme(bek, S, L):
    b = bek[(bek.scenario == S) & (bek.load_kg == L)]
    return float(b.T_s.sum()), float(b[E_MOT].sum()), float(b[E_ELEC].sum())


def coz(d, obj, takt_hareket):
    """Tek MILP. d = tek (senaryo, yuk) satirlari. takt_hareket = takt - bekleme suresi."""
    d = d[d.feasible == 1].reset_index(drop=True)
    A = [(d.op_id == o).astype(float).to_numpy() for o in OPS] + [d.T_s.to_numpy()]
    r = milp(d[obj].to_numpy(),
             constraints=LinearConstraint(np.array(A), [1, 1, 1, 0], [1, 1, 1, takt_hareket]),
             integrality=np.ones(len(d)), bounds=Bounds(0, 1))
    if r.status != 0:
        return None
    s = d[r.x > 0.5].set_index("op_id").loc[OPS]
    return list(s.cand_id), float(s.T_s.sum()), float(s[E_MOT].sum()), float(s[E_ELEC].sum())


def pareto(kat, bek, obj, adim=0.01):
    satirlar = []
    for (S, L), d in kat.groupby(["scenario", "load_kg"]):
        tw, ewm, ewe = bekleme(bek, S, L)
        f = d[d.feasible == 1]
        tmin, tmax = f.groupby("op_id").T_s.min().sum(), f.groupby("op_id").T_s.max().sum()
        onceki = None
        for th in np.arange(tmin, tmax + adim, adim):
            s = coz(d, obj, round(th, 4))
            if s and s[0] != onceki:
                sec, T, em, ee = s
                satirlar.append({"scenario": S, "load_kg": int(L), "amac": obj,
                                 "takt_siniri_s": round(th + tw, 2),
                                 "O1": sec[0], "O2": sec[1], "O3": sec[2],
                                 "T_cevrim_s": round(T + tw, 4), "E_motion_Wh": em + ewm, "E_elec_Wh": ee + ewe})
                onceki = sec
    return pd.DataFrame(satirlar)


def temsilci_secimler(par):
    """Her (senaryo, yuk) icin 3 secim: Hizli (min T), Dengeli (diz noktasi), Ekonomik (min E_motion)."""
    out = []
    for (S, L), p in par.groupby(["scenario", "load_kg"]):
        p = p.reset_index(drop=True)
        t = (p.T_cevrim_s - p.T_cevrim_s.min()) / max(np.ptp(p.T_cevrim_s), 1e-12)
        e = (p[E_MOT] - p[E_MOT].min()) / max(np.ptp(p[E_MOT]), 1e-12)
        idx = {"Hizli": p.T_cevrim_s.idxmin(), "Dengeli": int(np.argmin(np.hypot(t, e))), "Ekonomik": p[E_MOT].idxmin()}
        for ad, i in idx.items():
            r = p.loc[i]
            out.append({"secim_id": f"S-{S}-L{L}-{ad}", "scenario": S, "load_kg": int(L), "profil": ad,
                        "O1": r.O1, "O2": r.O2, "O3": r.O3, "beklenen_T_s": r.T_cevrim_s,
                        "beklenen_E_motion_Wh": r[E_MOT], "beklenen_E_elec_Wh": r[E_ELEC]})
    return pd.DataFrame(out)


def dogrula(secimler, replay):
    """replay.csv: secim_id, olculen_T_s, olculen_E_motion_Wh, olculen_E_elec_Wh"""
    m = secimler.merge(replay, on="secim_id")
    for k in ["T_s", E_MOT, E_ELEC]:
        m[f"sapma_{k}_%"] = (m[f"olculen_{k}"] - m[f"beklenen_{k}"]).abs() / m[f"beklenen_{k}"] * 100
    cols = [c for c in m if c.startswith("sapma_")]
    m["gecti"] = (m[cols] <= SAPMA_LIMIT).all(axis=1)
    return m


if __name__ == "__main__":
    kat, bek = yukle()
    print("== Veri kontrolu ==")
    for n in veri_kontrol(kat, bek):
        print(" -", n)

    par_m = pareto(kat, bek, E_MOT)
    par_e = pareto(kat, bek, E_ELEC)
    pd.concat([par_m, par_e]).to_csv("pareto_sonuclari.csv", index=False)
    print("\n== Pareto (E_motion) ==\n", par_m.to_string(index=False))
    print("\n== Pareto (E_elec) ==\n", par_e.to_string(index=False))

    sec = temsilci_secimler(par_m)
    sec.to_csv("secilen_konfigurasyonlar.csv", index=False)
    with open("secilen_konfigurasyonlar.json", "w", encoding="utf-8") as f:
        json.dump({"katalog_surumu": kat.version.iloc[0], "amac": E_MOT,
                   "cevrim": "O1 -> W1_grasp -> O2 -> W2_release -> O3",
                   "secimler": sec.to_dict(orient="records")}, f, ensure_ascii=False, indent=2)
    pd.DataFrame({"secim_id": sec.secim_id, "olculen_T_s": "", "olculen_E_motion_Wh": "",
                  "olculen_E_elec_Wh": ""}).to_csv("replay_sablon.csv", index=False)
    print("\n== Tam cevrim icin secilenler ==\n", sec.to_string(index=False))

    if "--replay" in sys.argv:
        m = dogrula(sec, pd.read_csv(sys.argv[sys.argv.index("--replay") + 1]))
        m.to_csv("dogrulama_sonucu.csv", index=False)
        print("\n== %5 kontrolu ==\n", m[["secim_id"] + [c for c in m if c.startswith("sapma_")] + ["gecti"]].to_string(index=False))
