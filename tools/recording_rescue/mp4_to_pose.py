# -*- coding: utf-8 -*-
""".db3 を失った録画の「_color.mp4」から、マーカー（骨）の動きを取り出す。

FRS-SIMULATOR の録画は、.db3 のほかに画面の映像 _color.mp4 を残している。映像は間引かれている
（ふつう 15 コマに 1 コマ = 2 fps）が、ArUco マーカーは写っているので、姿勢を計算し直せる。

  出力（元のファイルは変えない。出力先に新しく作る）
    <名前>_mp4復元_pose.npz   … ④の「姿勢時系列を読込」で読める形
    <名前>_mp4復元_時系列.csv … 時刻・マーカーごとの位置と向き・基準のマーカーから見た動き
    <名前>_mp4復元_グラフ.png … 基準のマーカーから見た移動距離と回転
    <名前>_mp4復元_報告.txt   … 検出率・時刻の決め方・向きの確かさ・注意

  できないこと: 深度は戻せない（.db3 そのものは作れない）。コマの間の動きは分からない。

使い方: 引数なしで画面が開く。コマンドなら
    python mp4_to_pose.py 録画_color.mp4 [ほかの録画_color.mp4 …] [--size 15] [--ref 1] [--out フォルダ]
"""
import argparse
import csv
import json
import math
import os
import re
import sys
import traceback
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
DEFAULT_CAMERA = HERE / "camera_D405_1280x720.json"
DETECT_VERSION = 3            # 本体の④の版（向きの選び方は、この中で確かめている）
FLIP_DEG = 20.0


# ---------------------------------------------------------------- 入出力
def read_camera(path):
    """カメラの内部パラメータ。④の結果（.npz）か、JSON（fx, fy, cx, cy, width, height, dist）。"""
    path = Path(path)
    if path.suffix.lower() == ".npz":
        with np.load(str(path), allow_pickle=True) as z:
            q = json.loads(str(z["meta_json"].item()))["intrinsics"]
    else:
        q = json.loads(path.read_text(encoding="utf-8"))
        q = q.get("intrinsics", q)
    miss = [k for k in ("fx", "fy", "cx", "cy", "width", "height") if k not in q]
    if miss:
        raise ValueError(f"カメラの値が足りません: {miss}（{path}）")
    q = dict(q)
    q["dist"] = [float(x) for x in (q.get("dist") or [0] * 5)]
    return q


def base_of(mp4):
    """…_color.mp4 → 元の録画の名前（拡張子なし）。"""
    p = Path(mp4)
    s = p.stem
    return p.with_name(s[:-6] if s.lower().endswith("_color") else s)


def find_sidecar(mp4):
    b = base_of(mp4)
    for c in (b.with_name(b.name + ".db3.capture.json"), b.with_name(b.name + ".bag.capture.json")):
        if c.exists():
            return c
    return None


# ---------------------------------------------------------------- 映像のコマ番号
def _render_rec(n, fps):
    """録画の画面と同じ文字を描く（FRS-SIMULATOR の録画の画面と同じ書き方）。"""
    im = np.zeros((34, 470), np.uint8)
    cv2.putText(im, f"REC  {n} frames  (t={n / max(fps, 1):.1f}s)", (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, 255, 2, cv2.LINE_AA)
    return im[8:34, 60:470]          # 「REC」のあとの数字から


class FrameNumberReader:
    """映像の左上に焼き込まれた「REC ○○ frames (t=…s)」から、録画の何コマ目かを読む。"""

    def __init__(self, n_max, fps):
        self.n = np.arange(1, int(n_max) + 1)
        M = np.stack([_render_rec(int(k), fps).ravel() for k in self.n]).astype(np.float32)
        M -= M.mean(1, keepdims=True)
        self.M = M / (np.linalg.norm(M, axis=1, keepdims=True) + 1e-9)

    def scores(self, bgr):
        a = bgr[8:34, 60:470].astype(np.float32)
        v = (a[:, :, 2] - np.maximum(a[:, :, 0], a[:, :, 1])).clip(0).ravel()   # 赤い文字だけ
        v = v - v.mean()
        s = np.linalg.norm(v)
        return self.M @ (v / s) if s > 1e-6 else np.zeros(len(self.n), np.float32)


def decide_numbers(S, numbers):
    """コマごとの点数 S（映像のコマ数 × 候補）から、番号 = 間隔 × k + 初め を決める。

    1 枚ずつ読んだ番号ではなく、等間隔の並び全体の点数が最大のものを選ぶ（読み違いに強い）。
    返り値: 番号の並び, 間隔, 一致した枚数の割合, 平均の点数
    """
    m, n = S.shape
    read = numbers[np.argmax(S, 1)]
    best = None
    rows = np.arange(m)
    for step in range(1, 61):
        last = n - step * (m - 1)
        if last < 1:
            break
        starts = np.arange(min(last, 400))
        val = np.zeros(len(starts), np.float64)
        for k in rows:
            val += S[k, starts + step * k]
        j = int(np.argmax(val))
        if best is None or val[j] > best[0]:
            best = (float(val[j]), step, int(starts[j]))
    if best is None:
        return None
    v, step, st = best
    seq = numbers[st + step * rows]
    return seq, step, float(np.mean(read == seq)), v / m


def doubled_frames(side):
    """録画に 2 枚続けて入っている「同じ時刻のコマ」の数（落ちた 1 枚の代わりに同じ画像がもう一度届いたもの）。

    JSON には場所が残らないので、空白と空白の間に入るはずの枚数と、実際の枚数の差から数だけを出す。
    """
    ev = sorted((side or {}).get("events") or [], key=lambda e: float(e["t"]))
    n, dur, nom = int((side or {}).get("n") or 0), float((side or {}).get("dur") or 0), float((side or {}).get("nominal_fps") or 0)
    if not ev or n < 2 or dur <= 0 or not nom > 0:
        return 0
    k, t = 0, 0.0
    for e in ev:
        k += int(round((float(e["t"]) - t) * nom))
        t = float(e["t"]) + float(e["sec"])
    return max(0, n - 1 - len(ev) - k - int(round((dur - t) * nom)))


def times_of(numbers, side, fps):
    """録画のコマ番号（1 から）→ 録画開始からの秒。JSON にコマ落ちの記録があれば、その分をずらす。"""
    side = side or {}
    nom = float(side.get("nominal_fps") or 0)
    dt = 1.0 / (nom if nom > 0 else fps)
    n = max(int(side.get("n") or 0), int(np.max(numbers)))
    dur = float(side.get("dur") or 0)
    ev = sorted(side.get("events") or [], key=lambda e: float(e["t"]))
    if not ev:
        if dur > 0 and n > 1 and n == int(side.get("n") or 0):
            dt = dur / (n - 1)
        return (np.asarray(numbers) - 1) * dt
    # 同じ時刻のコマは、1 コマ分の小さい空白のすぐ手前に出る（実際の録画で確かめた）。
    # 数が空白より少なければ、小さい空白から順に、録画全体に散らして置く。
    dbl = np.zeros(len(ev), int)
    left = doubled_frames(side)
    size = np.array([int(e.get("frames") or 1) for e in ev])
    while left > 0:
        for f in np.unique(size):
            k = np.where(size == f)[0]
            m = min(left, len(k))
            dbl[k[(np.arange(m) * len(k)) // m]] += 1
            left -= m
            if left <= 0:
                break
    tt = [0.0]
    for e, d in zip(ev, dbl):
        t0, t1 = tt[-1], float(e["t"])
        k = max(0, int(round((t1 - t0) / dt)))
        tt += [t0 + (t1 - t0) * (i + 1) / k for i in range(k)]      # 空白の直前の時刻まで
        tt += [t1] * int(d)
        tt.append(t1 + float(e["sec"]))                              # 空白の直後のコマ
    while len(tt) < n:
        tt.append(tt[-1] + dt)
    return np.asarray(tt)[np.asarray(numbers) - 1]


# ---------------------------------------------------------------- 検出と姿勢
def make_detector(dict_name):
    """本体の④と同じ設定（AprilTag 方式の角の精密化）。"""
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    p.aprilTagQuadDecimate = 1.0
    p.aprilTagQuadSigma = 0.0
    p.aprilTagMinClusterPixels = 5
    p.aprilTagMaxNmaxima = 10
    p.aprilTagCriticalRad = 10.0 * math.pi / 180.0
    p.aprilTagMaxLineFitMse = 10.0
    p.aprilTagMinWhiteBlackDiff = 5
    p.aprilTagDeglitch = 0
    p.adaptiveThreshWinSizeMin = 3
    p.adaptiveThreshWinSizeMax = 23
    p.adaptiveThreshWinSizeStep = 4
    p.adaptiveThreshConstant = 7
    p.minMarkerPerimeterRate = 0.02
    p.maxMarkerPerimeterRate = 4.0
    p.polygonalApproxAccuracyRate = 0.03
    p.maxErroneousBitsInBorderRate = 0.15
    p.errorCorrectionRate = 0.6
    return cv2.aruco.ArucoDetector(d, p)


def ang(Ra, Rb):
    return float(np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1))))


def inv(T):
    M = np.eye(4)
    M[:3, :3] = T[:3, :3].T
    M[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return M


def two_solutions(corners, obj, K, dist):
    """平面マーカーの 2 つの姿勢の候補 [(再投影誤差 px, T)]。"""
    c = corners.reshape(4, 2).astype(np.float64)
    n, rv, tv, _ = cv2.solvePnPGeneric(obj, c, K, dist, flags=cv2.SOLVEPNP_IPPE)
    out = []
    for r, t in zip(rv, tv):
        T = np.eye(4)
        T[:3, :3] = cv2.Rodrigues(r)[0]
        T[:3, 3] = np.asarray(t, float).ravel()
        q = cv2.projectPoints(obj, r, t, K, dist)[0].reshape(4, 2)
        out.append((float(np.sqrt(((q - c) ** 2).sum(1).mean())), T))
    out.sort(key=lambda x: x[0])
    return out


def choose_chain(cands):
    """コマごとの 2 候補から、映像全体でつながる方を選ぶ。

    深度が無いので、(a) 再投影誤差が小さい、(b) 前のコマと向きが急に変わらない、の 2 つで決める。
    返り値: 選んだ番号の列, 確かさ（向きの取り違えが起きそうなとき小さい）
    確かさ = 逆の候補だけをたどったときの誤差の中央値 ÷ 選んだ列の誤差の中央値
    """
    idx = [i for i, c in enumerate(cands) if c]
    sel = [None] * len(cands)
    if not idx:
        return sel, float("nan")
    sig, jump = 0.15, 8.0            # 角の読み取りのばらつき [px]・1 コマの間に許す向きの変化 [度]
    cost = [min(e / sig, 20.0) ** 2 for e, _ in cands[idx[0]]]
    back = []
    for a, b in zip(idx[:-1], idx[1:]):
        nc, bk = [], []
        for e, T in cands[b]:
            w = [cost[k] + min(ang(cands[a][k][1][:3, :3], T[:3, :3]) / jump, 5.0) ** 2 / (b - a)
                 for k in range(len(cands[a]))]
            k = int(np.argmin(w))
            nc.append(w[k] + min(e / sig, 20.0) ** 2)
            bk.append(k)
        cost = nc
        back.append(bk)
    k = int(np.argmin(cost))
    for i in range(len(idx) - 1, -1, -1):
        sel[idx[i]] = k
        if i > 0:
            k = back[i - 1][k]
    e_sel = [cands[i][sel[i]][0] for i in idx]
    e_oth = [cands[i][1 - sel[i]][0] for i in idx if len(cands[i]) > 1]
    conf = float(np.median(e_oth) / max(np.median(e_sel), 0.02)) if e_oth else float("inf")
    return sel, conf


# ---------------------------------------------------------------- 1 本の処理
def recover(mp4, camera, size_mm=15.0, dict_name="DICT_4X4_100", ref_id=None, ids=None,
            out_dir=None, log=print, progress=None, cancel=None, plot=True):
    """1 本の _color.mp4 を処理して、書き出したファイルと結果を返す。"""
    mp4 = Path(mp4)
    cam = read_camera(camera)
    K = np.array([[cam["fx"], 0, cam["cx"]], [0, cam["fy"], cam["cy"]], [0, 0, 1.0]])
    dist = np.array(cam["dist"], float)
    h = float(size_mm) / 2.0
    obj = np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]], float)   # 本体と同じ（Y 下向き）
    warn = []

    sp = find_sidecar(mp4)
    side = json.loads(sp.read_text(encoding="utf-8")) if sp else None
    if side is None:
        warn.append("録画の JSON（….db3.capture.json）が見つかりません。時刻は 30 fps・コマ落ちなしとして計算しました。")

    cap = cv2.VideoCapture(str(mp4))
    if not cap.isOpened():
        raise RuntimeError(f"映像を開けません: {mp4}")
    w, hh = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if (w, hh) != (int(cam["width"]), int(cam["height"])):
        cap.release()
        raise RuntimeError(f"映像の大きさ {w}x{hh} が、カメラの値 {cam['width']}x{cam['height']} と違います。"
                           "同じ解像度で撮った録画の④の結果（.npz）を「カメラの値」に指定してください。")
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or 0
    mp4_fps = float(cap.get(cv2.CAP_PROP_FPS) or 0)
    fps = 30.0 if side is None else float(min((6, 15, 30, 60, 90), key=lambda v: abs(v - float(side.get("nominal_fps") or 30))))
    n_max = int(side["n"]) if side else max(total * 60, 1)
    reader = FrameNumberReader(min(n_max, 40000), int(fps))
    det = make_detector(dict_name)

    S, found = [], []
    while True:
        if cancel and cancel():
            cap.release()
            raise RuntimeError("中止しました（ファイルは作っていません）")
        ok, im = cap.read()
        if not ok:
            break
        S.append(reader.scores(im))
        c, i, _ = det.detectMarkers(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY))
        found.append({} if i is None else {int(k): cc.reshape(4, 2) for cc, k in zip(c, i.ravel())})
        if progress and len(found) % 5 == 0:
            progress(len(found), total)
    cap.release()
    M = len(found)
    if M == 0:
        raise RuntimeError("映像からコマを読めませんでした（ファイルが壊れている可能性があります）")

    # --- 時刻 ---
    r = decide_numbers(np.stack(S), reader.n)
    if r is not None and r[3] > 0.6 and r[2] > 0.5:
        numbers, step, agree, score = r
        how = f"映像に焼き込まれたコマ番号（REC …）から。{step} コマに 1 枚・番号の一致 {agree * 100:.0f}%"
        if agree < 0.9:
            warn.append(f"焼き込まれたコマ番号の一部が読み取りにくいです（一致 {agree * 100:.0f}%）。時刻を確かめてください。")
    else:
        step = max(1, int(round(fps / mp4_fps))) if mp4_fps > 0 else 15
        first = (15 // step + 1) * step
        numbers = first + step * np.arange(M)
        how = f"映像の fps（{mp4_fps:.2f}）からの推定。{step} コマに 1 枚"
        warn.append("焼き込まれたコマ番号を読めなかったので、時刻は推定です（録画の初めが 0.5 秒ほどずれることがあります）。")
    t = times_of(numbers, side, fps)
    n_dbl = doubled_frames(side)
    if n_dbl:
        warn.append(f"コマ落ちの多い録画で、同じ時刻のコマが {n_dbl} 枚まじっています。その場所は記録に無いので、"
                    f"時刻には最大で {n_dbl / fps + 0.3:.1f} 秒ほどの見積もりの誤差がありえます（動きの大きさには影響しません）。")

    # --- マーカーの ID ---
    cnt = {}
    for d in found:
        for k in d:
            cnt[k] = cnt.get(k, 0) + 1
    if ids:
        use = sorted(set(int(x) for x in ids))
    else:
        use = sorted(k for k, v in cnt.items() if v >= max(3, 0.1 * M))
    if not use or not any(cnt.get(k) for k in use):
        raise RuntimeError(f"マーカーが見つかりません（辞書 {dict_name}）。辞書や ID の指定を確かめてください。")

    # --- 姿勢 ---
    bones, info = {}, {}
    for k in use:
        cands = [two_solutions(d[k], obj, K, dist) if k in d else None for d in found]
        sel, conf = choose_chain(cands)
        P = np.tile(np.eye(4), (M, 1, 1))
        D = np.zeros(M, bool)
        E = np.full(M, np.nan)
        last = None
        for i, c in enumerate(cands):
            if c:
                E[i], P[i] = c[sel[i]]
                D[i] = True
                last = P[i]
            elif last is not None:
                P[i] = last                       # 本体と同じく、見えないコマは直前の値（detected=False）
        g = np.where(D)[0]
        jumps = sum(ang(P[a][:3, :3], P[b][:3, :3]) > FLIP_DEG for a, b in zip(g[:-1], g[1:]))
        side_px = np.median([np.linalg.norm(d[k] - np.roll(d[k], 1, 0), axis=1).mean() for d in found if k in d]) if D.any() else np.nan
        bones[k] = {"poses": P, "detected": D, "reproj_err": E}
        info[k] = {"rate": 100.0 * D.mean(), "err": float(np.nanmedian(E)) if D.any() else np.nan,
                   "conf": conf, "jumps": int(jumps), "side_px": float(side_px)}
        if D.any() and conf < 2.0:
            warn.append(f"ID{k}: 向きの 2 つの候補の差が小さく、傾きが逆の可能性があります（確かさ {conf:.1f}。2 以上が目安）。")
        if jumps:
            warn.append(f"ID{k}: となりのコマで {FLIP_DEG:.0f}° を超えて向きが変わる所が {jumps} か所あります。")
        if info[k]["rate"] < 90:
            warn.append(f"ID{k}: 検出率が {info[k]['rate']:.0f}% です。")
    if ref_id is None:
        ref_id = 1 if info.get(1, {}).get("rate", 0) >= 90 else max(info, key=lambda k: info[k]["rate"])
    if ref_id not in bones or not bones[ref_id]["detected"].any():
        raise RuntimeError(f"基準のマーカー ID{ref_id} が映像に見つかりません。見つかった ID: {sorted(cnt)}")

    if info[ref_id]["conf"] < 4.0:
        others = [k for k in info if k != ref_id and info[k]["conf"] >= 4.0 and info[k]["rate"] >= 90]
        warn.append(f"基準の ID{ref_id} はカメラの正面を向いていて、向きが決まりにくい録画です。ほかの骨の動きにも揺れが出ます。"
                    + (f"別の基準（ID{'・'.join(map(str, others))}）でも試して見比べてください。" if others else ""))

    # --- 書き出し ---
    b = base_of(mp4)
    out = Path(out_dir) if out_dir else mp4.parent / "mp4から復元"
    out.mkdir(parents=True, exist_ok=True)

    def free_name(suffix):
        """同じ名前があれば番号を付ける（前の結果を上書きしない）。"""
        q = out / f"{b.name}_mp4復元{suffix}"
        n = 2
        while q.exists():
            q = out / f"{b.name}_mp4復元_{n}{suffix}"
            n += 1
        return q

    meta = {"frame_count": M,
            "read_info": {"end_reason": "録画の終わり", "partial_sets": 0, "expected": M, "read": M},
            "intrinsics": dict(cam), "marker_size_mm": float(size_mm), "aruco_dict": dict_name,
            "source": str(mp4), "detect_version": DETECT_VERSION, "rescued": {},
            "recovered_from_mp4": {"frame_numbers": [int(x) for x in numbers], "every": int(step),
                                   "original_db3": str(b) + ".db3"}}
    f_npz = free_name("_pose.npz")
    pay = {"timestamps": np.asarray(t, float), "meta_json": np.array(json.dumps(meta, ensure_ascii=False), dtype=object)}
    for k, v in bones.items():
        pay[f"id_{k}_poses"], pay[f"id_{k}_detected"], pay[f"id_{k}_reproj_err"] = v["poses"], v["detected"], v["reproj_err"]
    np.savez_compressed(str(f_npz), **pay)

    rel = {}
    Pr, Dr = bones[ref_id]["poses"], bones[ref_id]["detected"]
    for k, v in bones.items():
        if k == ref_id:
            continue
        ok = Dr & v["detected"]
        if not ok.any():
            continue
        R = np.stack([inv(Pr[i]) @ v["poses"][i] for i in range(M)])
        i0 = int(np.where(ok)[0][0])
        mv = np.linalg.norm(R[:, :3, 3] - R[i0, :3, 3], axis=1)
        rt = np.array([ang(R[i0, :3, :3], R[i, :3, :3]) for i in range(M)])
        mv[~ok] = rt[~ok] = np.nan
        rel[k] = {"T": R, "ok": ok, "move": mv, "rot": rt}
    f_csv = free_name("_時系列.csv")
    with open(f_csv, "w", newline="", encoding="utf-8-sig") as f:
        q = csv.writer(f)
        head = ["録画のコマ番号", "時刻[s]"]
        for k in bones:
            head += [f"ID{k}_{x}" for x in ("検出", "x[mm]", "y[mm]", "z[mm]", "rx[deg]", "ry[deg]", "rz[deg]", "再投影誤差[px]")]
        for k in rel:
            head += [f"ID{ref_id}から見たID{k}_{x}" for x in ("x[mm]", "y[mm]", "z[mm]", "移動距離[mm]", "回転[deg]")]
        q.writerow(head)
        for i in range(M):
            row = [int(numbers[i]), f"{t[i]:.4f}"]
            for k, v in bones.items():
                if v["detected"][i]:
                    T = v["poses"][i]
                    row += [1] + [f"{x:.4f}" for x in T[:3, 3]] + [f"{x:.4f}" for x in np.degrees(cv2.Rodrigues(T[:3, :3])[0].ravel())] + [f"{v['reproj_err'][i]:.3f}"]
                else:
                    row += [0] + [""] * 7
            for k, v in rel.items():
                row += ([f"{x:.4f}" for x in v["T"][i][:3, 3]] + [f"{v['move'][i]:.4f}", f"{v['rot'][i]:.4f}"]) if v["ok"][i] else [""] * 5
            q.writerow(row)

    f_png = None
    if plot and rel:
        f_png = free_name("_グラフ.png")
        try:
            draw(f_png, b.name, t, rel, ref_id)
        except Exception as e:
            warn.append(f"グラフを描けませんでした: {e}")
            f_png = None

    L = [f"録画: {b.name}", f"映像: {mp4}", f"JSON: {sp or '（無い）'}", f"カメラの値: {camera}",
         f"マーカー: {size_mm:g} mm ・ {dict_name} ・ 基準 ID{ref_id}", "",
         f"取り出したコマ: {M} 枚（{t[0]:.2f}〜{t[-1]:.2f} 秒・平均 {(M - 1) / max(t[-1] - t[0], 1e-9):.2f} fps）",
         f"時刻の決め方: {how}"]
    if side:
        L.append(f"元の録画: {side.get('n')} コマ / {float(side.get('dur', 0)):.1f} 秒 / コマ落ち {side.get('gaps', 0)}")
    L += ["", "マーカーごとの結果"]
    for k, v in info.items():
        L.append(f"  ID{k}: 検出率 {v['rate']:.1f}% ・ 再投影誤差 {v['err']:.2f} px ・ 写っている大きさ {v['side_px']:.0f} px ・ "
                 f"向きの確かさ {'99 以上' if v['conf'] > 99 else format(v['conf'], '.1f')} ・ 20°超の跳び {v['jumps']} か所")
    if rel:
        L += ["", f"ID{ref_id} から見た動き（最初のコマから）"]
        for k, v in rel.items():
            L.append(f"  ID{k}: 移動距離 最大 {np.nanmax(v['move']):.2f} mm ・ 回転 最大 {np.nanmax(v['rot']):.2f}°")
    L += ["", "■ 注意"] + [f"・{x}" for x in warn]
    L += [f"・映像から取り出した値です。.db3 から計算した④より粗く、コマの間（約 {np.median(np.diff(t)) if M > 1 else 0:.1f} 秒）の動きは分かりません。",
          "・接触（ヒートマップ・接触圧）の判定には使わないでください。骨の全体の動きを見るためのものです。",
          "・深度は戻せないので、「深度から推定」した補正後のマーカーの大きさは使えません（ノギスの値を使います）。"]
    f_txt = free_name("_報告.txt")
    f_txt.write_text("\n".join(L), encoding="utf-8-sig")
    log("\n".join(L))
    log(f"\n書き出し先: {out}")
    return {"npz": f_npz, "csv": f_csv, "png": f_png, "txt": f_txt, "numbers": np.asarray(numbers), "times": t,
            "bones": bones, "info": info, "warn": warn, "ref": ref_id}


def draw(path, title, t, rel, ref_id):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    matplotlib.rcParams["font.family"] = ["Yu Gothic", "Meiryo", "MS Gothic", "sans-serif"]
    col = ["#0072B2", "#D55E00", "#009E73", "#CC79A7", "#E69F00", "#56B4E9", "#555555"]
    fig = Figure(figsize=(9, 6), dpi=150)
    FigureCanvasAgg(fig)
    a, b = fig.subplots(2, 1, sharex=True)
    for n, (k, v) in enumerate(rel.items()):
        c = col[n % len(col)]
        a.plot(t, v["move"], "-o", ms=2.5, lw=1.2, color=c, label=f"ID{k}")
        b.plot(t, v["rot"], "-o", ms=2.5, lw=1.2, color=c, label=f"ID{k}")
    a.set_ylabel("移動距離 [mm]")
    b.set_ylabel("回転 [°]")
    b.set_xlabel("録画開始からの時刻 [s]")
    a.set_title(f"{title}\nID{ref_id} から見た動き（映像から復元・点が実際のコマ）", fontsize=10)
    for x in (a, b):
        x.grid(alpha=0.3)
        x.set_ylim(bottom=0)
    a.set_ylim(top=a.get_ylim()[1] * 1.2)            # 凡例が線に重ならないように、上を空ける
    a.legend(ncol=min(len(rel), 6), fontsize=9, loc="upper left")
    fig.tight_layout()
    fig.savefig(str(path))


# ---------------------------------------------------------------- 画面
def gui():
    import queue
    import threading
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk

    root = tk.Tk()
    root.title("映像（_color.mp4）から骨の動きを取り出す")
    root.geometry("860x640")
    files, q, state = [], queue.Queue(), {"run": False, "stop": False, "out": None}
    f = ttk.Frame(root, padding=10)
    f.pack(fill="both", expand=True)
    ttk.Label(f, text="① 録画の _color.mp4 を選ぶ（何本でも。同じフォルダに JSON も置いておく）", font=("", 10, "bold")).pack(anchor="w")
    row = ttk.Frame(f)
    row.pack(fill="x", pady=(2, 8))
    lb = tk.Listbox(row, height=6)
    lb.pack(side="left", fill="both", expand=True)
    bt = ttk.Frame(row)
    bt.pack(side="left", padx=(6, 0), anchor="n")

    def add(paths):
        for p in paths:
            p = str(p)
            if p not in files:
                files.append(p)
                lb.insert("end", p)

    def pick():
        add(filedialog.askopenfilenames(parent=root, title="_color.mp4 を選ぶ", filetypes=[("画面の映像", "*_color.mp4"), ("mp4", "*.mp4")]))

    def pick_dir():
        d = filedialog.askdirectory(parent=root, title="フォルダを選ぶ（中の _color.mp4 をすべて足す）")
        if d:
            a = sorted(Path(d).rglob("*_color.mp4"))
            add(a)
            if not a:
                messagebox.showinfo("フォルダ", "_color.mp4 が見つかりませんでした。", parent=root)

    def clear():
        files.clear()
        lb.delete(0, "end")

    for x, c in (("ファイルを足す…", pick), ("フォルダごと足す…", pick_dir), ("一覧を空にする", clear)):
        ttk.Button(bt, text=x, command=c, width=18).pack(pady=1)

    ttk.Label(f, text="② 設定（ふつうはこのまま）", font=("", 10, "bold")).pack(anchor="w")
    g = ttk.Frame(f)
    g.pack(fill="x", pady=(2, 8))
    size, dic, ref, ids = tk.StringVar(value="15.0"), tk.StringVar(value="DICT_4X4_100"), tk.StringVar(value="自動"), tk.StringVar(value="自動")
    cam, out = tk.StringVar(value=str(DEFAULT_CAMERA)), tk.StringVar(value="")
    dicts = ["DICT_4X4_50", "DICT_4X4_100", "DICT_4X4_250", "DICT_4X4_1000", "DICT_5X5_100", "DICT_6X6_250"]
    for c, (x, v) in enumerate((("マーカーの大きさ（ノギス）[mm]", size), ("辞書", dic), ("基準のマーカーの ID", ref), ("使う ID（例 0,1,4）", ids))):
        ttk.Label(g, text=x).grid(row=0, column=c, sticky="w", padx=(0, 10))
        (ttk.Combobox(g, textvariable=v, values=dicts, width=16) if v is dic else ttk.Entry(g, textvariable=v, width=16)).grid(row=1, column=c, sticky="w", padx=(0, 10))

    def line(text, v, cmd):
        r = ttk.Frame(f)
        r.pack(fill="x", pady=1)
        ttk.Label(r, text=text, width=40).pack(side="left")
        ttk.Entry(r, textvariable=v).pack(side="left", fill="x", expand=True)
        ttk.Button(r, text="参照…", command=cmd).pack(side="left", padx=(4, 0))

    line("カメラの値（同じカメラの④の .npz も可）", cam, lambda: cam.set(filedialog.askopenfilename(
        parent=root, filetypes=[("カメラの値", "*.json *.npz")]) or cam.get()))
    line("出力先（空なら映像の隣に作る）", out, lambda: out.set(filedialog.askdirectory(parent=root) or out.get()))

    r3 = ttk.Frame(f)
    r3.pack(fill="x", pady=(8, 4))
    b_run = ttk.Button(r3, text="③ 取り出す")
    b_run.pack(side="left")
    b_stop = ttk.Button(r3, text="中止", state="disabled", command=lambda: state.update(stop=True))
    b_stop.pack(side="left", padx=6)
    b_open = ttk.Button(r3, text="出力先を開く", state="disabled", command=lambda: os.startfile(state["out"]))
    b_open.pack(side="left")
    pv = tk.StringVar(value="")
    ttk.Label(r3, textvariable=pv).pack(side="left", padx=10)
    fr = ttk.Frame(f)
    fr.pack(fill="both", expand=True)
    tx = tk.Text(fr, wrap="word", height=14)
    sb = ttk.Scrollbar(fr, command=tx.yview)
    tx.configure(yscrollcommand=sb.set)
    sb.pack(side="right", fill="y")
    tx.pack(side="left", fill="both", expand=True)

    def work(todo, opt):
        good = 0
        for n, p in enumerate(todo, 1):
            q.put(("log", f"\n{'=' * 60}\n[{n}/{len(todo)}] {Path(p).name}\n{'=' * 60}"))
            try:
                res = recover(p, log=lambda s: q.put(("log", s)), cancel=lambda: state["stop"],
                              progress=lambda a, b, n=n: q.put(("p", f"{n}/{len(todo)} 本目  {a}/{b} コマ")), **opt)
                state["out"] = str(res["npz"].parent)
                good += 1
            except Exception as e:
                q.put(("log", f"× できませんでした: {e}"))
                if not isinstance(e, (RuntimeError, ValueError, OSError)):
                    q.put(("log", traceback.format_exc()))
            if state["stop"]:
                break
        q.put(("end", f"終わりました（{good}/{len(todo)} 本）"))

    def run():
        if state["run"]:
            return
        if not files:
            messagebox.showinfo("録画", "①で _color.mp4 を選んでください。", parent=root)
            return
        try:
            opt = {"camera": cam.get().strip(), "size_mm": float(size.get()), "dict_name": dic.get().strip(),
                   "ref_id": None if ref.get().strip() in ("", "自動") else int(ref.get()),
                   "ids": None if ids.get().strip() in ("", "自動") else [int(x) for x in re.split(r"[,、\s]+", ids.get().strip()) if x],
                   "out_dir": out.get().strip() or None}
            if opt["size_mm"] <= 0 or not hasattr(cv2.aruco, opt["dict_name"]):
                raise ValueError("大きさか辞書")
        except ValueError as e:
            messagebox.showwarning("設定", f"②の値を確かめてください（数字は半角）。\n{e}", parent=root)
            return
        state.update(run=True, stop=False)
        b_run.config(state="disabled")
        b_stop.config(state="normal")
        threading.Thread(target=work, args=(list(files), opt), daemon=True).start()

    b_run.config(command=run)

    def poll():
        try:
            while True:
                k, v = q.get_nowait()
                if k == "log":
                    tx.insert("end", v + "\n")
                    tx.see("end")
                else:
                    pv.set(v)
                    if k == "end":
                        state["run"] = False
                        b_run.config(state="normal")
                        b_stop.config(state="disabled")
                        if state["out"]:
                            b_open.config(state="normal")
        except queue.Empty:
            pass
        root.after(100, poll)

    poll()
    root._test = {"add": add, "run": run, "text": tx, "state": state, "out": out}      # 自動テスト用
    return root


def main():
    for s in (sys.stdout, sys.stderr):
        try:
            s.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass
    if len(sys.argv) == 1:
        gui().mainloop()
        return 0
    a = argparse.ArgumentParser(description="_color.mp4 からマーカーの動きを取り出す")
    a.add_argument("mp4", nargs="+")
    a.add_argument("--size", type=float, default=15.0, help="マーカーの大きさ [mm]（ノギス）")
    a.add_argument("--dict", default="DICT_4X4_100")
    a.add_argument("--ref", type=int, default=None, help="基準のマーカーの ID")
    a.add_argument("--ids", type=int, nargs="*", default=None)
    a.add_argument("--camera", default=str(DEFAULT_CAMERA), help="カメラの値の JSON か、同じカメラの④の .npz")
    a.add_argument("--out", default=None)
    o = a.parse_args()
    bad = 0
    for p in o.mp4:
        try:
            recover(p, o.camera, o.size, o.dict, o.ref, o.ids, o.out)
        except Exception as e:
            bad += 1
            print(f"× {p}: {e}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
