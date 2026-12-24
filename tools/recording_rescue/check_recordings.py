# -*- coding: utf-8 -*-
"""消えた .db3 の手がかり探し ＋「骨がバラバラ」の原因の確認（読み取り専用）。

ファイルの移動・削除・書き換えは一切しない。結果はデスクトップの「調査結果_日時.txt」に書くだけ。

使い方:
    python check_recordings.py                 … 調べるタブの名前を聞いてから、録画の行方を調べる
    python check_recordings.py C:\\FRS-Simulator … FRS-Simulator のフォルダを指定するとき（ふつうは自動で見つかる）
    python check_recordings.py --tabs 試験A 試験B      … 詳しく見るタブの名前を変える
    python check_recordings.py --all --calib-only … すべてのタブの、モデルとキャリブの食い違いだけを点検する（録画は探さない）
管理者で開いた画面から実行すると、Windows の変更の記録（USN ジャーナル）から
.db3 が消えた・名前が変わった日時も探す。
"""
import argparse
import csv
import ctypes
import datetime
import hashlib
import io
import json
import os
import re
import string
import subprocess
import sys
from pathlib import Path

KEYS = ("",)                     # 詳しく見るタブの名前（一部でよい。空文字ならすべて）
BAD = []                         # 食い違いの見つかった所
MB_PER_FRAME = (1.1, 2.0)        # .db3 の 1 コマの大きさのめやす [MB]
OUT = []


def say(*a):
    s = " ".join(str(x) for x in a)
    OUT.append(s)
    try:
        print(s, flush=True)
    except Exception:
        print(s.encode("ascii", "replace").decode(), flush=True)


def head(t):
    say("\n" + "=" * 70 + "\n" + t + "\n" + "=" * 70)


def when(p):
    return datetime.datetime.fromtimestamp(os.path.getmtime(p)).strftime("%Y-%m-%d %H:%M")


def find_app(given=None):
    for c in ([Path(given)] if given else []) + list(Path(__file__).resolve().parents)[:4] + [
            Path("C:/FRS-Simulator"), Path.home() / "Desktop/FRS-Simulator"]:
        if (c / "FRS-SIMULATOR.py").exists():
            return c
    return None


def drives():
    k = ctypes.windll.kernel32
    bits = k.GetLogicalDrives()
    # 2=リムーバブル 3=固定（ネットワークは遅いので見ない）
    return [f"{d}:\\" for i, d in enumerate(string.ascii_uppercase)
            if bits >> i & 1 and k.GetDriveTypeW(f"{d}:\\") in (2, 3)]


def volume(root):
    """(ファイルシステムの名前, 空き GB)。"""
    fs = ctypes.create_unicode_buffer(64)
    ctypes.windll.kernel32.GetVolumeInformationW(root, None, 0, None, None, None, fs, 64)
    free = ctypes.c_ulonglong(0)
    ctypes.windll.kernel32.GetDiskFreeSpaceExW(root, ctypes.byref(free), None, None)
    return fs.value or "不明", free.value / 1e9


def scan(root):
    """録画に関わるファイルを集める。"""
    skip = {"windows", "program files", "program files (x86)", "$recycle.bin", "system volume information"}
    for d, subs, files in os.walk(root, onerror=lambda e: None):
        if os.path.dirname(d.rstrip("\\")) == d.rstrip("\\") or len(Path(d).parts) == 1:
            subs[:] = [x for x in subs if x.lower() not in skip]
        for f in files:
            low = f.lower()
            if low.endswith((".db3", ".db3.capture.json", "_color.mp4")):
                yield os.path.join(d, f)


def powershell(cmd):
    try:
        r = subprocess.run(["powershell", "-NoProfile", "-Command",
                            "[Console]::OutputEncoding=[Text.Encoding]::UTF8; " + cmd],
                           capture_output=True, timeout=180)
        return r.stdout.decode("utf-8", "replace").strip()
    except Exception as e:
        return f"（調べられませんでした: {e}）"


def part_files():
    db3, js, mp4 = {}, [], []
    for r in drives():
        fs, free = volume(r)
        say(f"  {r}（{fs}・空き {free:.0f} GB）を調べています…"
            + ("  ← FAT32 は 1 つ 4 GB までしか入りません。大きい .db3 はコピーに失敗します" if fs.upper() == "FAT32" else ""))
        for p in scan(r):
            low = p.lower()
            if low.endswith(".db3"):
                db3.setdefault(os.path.basename(low), []).append(p)
            elif low.endswith(".json"):
                js.append(p)
            else:
                mp4.append(p)
    head("1. JSON はあるのに、同じフォルダに .db3 が無い録画")
    n = 0
    for j in sorted(js):
        b = j[:-len(".capture.json")]
        if os.path.exists(b):
            continue
        n += 1
        try:
            q = json.load(open(j, encoding="utf-8"))
            fr = int(q.get("n", 0))
            info = f"{fr} コマ / {q.get('dur', 0):.0f} 秒 / 元の大きさは約 {fr * MB_PER_FRAME[0] / 1000:.1f}〜{fr * MB_PER_FRAME[1] / 1000:.1f} GB"
        except Exception as e:
            info = f"JSON を読めません: {e}"
        say(f"[無い] {b}\n       撮影 {when(j)} / {info}")
        same = [x for x in db3.get(os.path.basename(b).lower(), [])]
        say("       → 同じ名前の .db3 が別の場所にありました: " + " , ".join(same) if same
            else "       → 同じ名前の .db3 は、つながっているドライブのどこにもありません")
        say(f"       _color.mp4: {'あり' if os.path.exists(b[:-4] + '_color.mp4') else '同じフォルダには無い'}")
    if not n:
        say("ありません")
    head("2. 見つかった .db3（1MB 以上・新しい順に 80 件。名前を変えて残っていないかを見る）")
    a = [p for v in db3.values() for p in v]
    a = sorted((p for p in a if os.path.getsize(p) > 1e6), key=os.path.getmtime, reverse=True)
    for p in a[:80]:
        say(f"{when(p)}  {os.path.getsize(p) / 1e9:7.2f} GB  {p}")
    say(f"（全部で {len(a)} 件）")


def part_trash():
    pat = "|".join(re.escape(k).replace("'", "''") for k in KEYS if k)
    name = f"db3|{pat}" if pat else "db3"
    path = f"\\.db3$|{pat}" if pat else "\\.db3$"
    head("3. ごみ箱の中の .db3・大きいファイル")
    say(powershell("$n=(New-Object -ComObject Shell.Application).Namespace(10); $n.Items() | ? { $_.Name -match '" + name + "' -or $_.Size -gt 500MB } | "
                   "% { '{0}  {1:N2} GB  元の場所: {2}  消した日時: {3}' -f $_.Name, ($_.Size/1GB), $n.GetDetailsOf($_,1), $n.GetDetailsOf($_,2) }") or "ありません")
    head("4. 「最近使ったファイル」に残っている .db3 の元の場所")
    say(powershell("$w=New-Object -ComObject WScript.Shell; gci \"$env:APPDATA\\Microsoft\\Windows\\Recent\" -Filter *.lnk | "
                   "% { $t=$w.CreateShortcut($_.FullName).TargetPath; if ($t -match '" + path + "') "
                   "{ '{0:yyyy-MM-dd HH:mm}  {1}  いまあるか: {2}' -f $_.LastWriteTime, $t, (Test-Path -LiteralPath $t) } }") or "ありません")


def part_usn():
    head("5. Windows の変更の記録（.db3 が消えた・動いた日時）")
    if not ctypes.windll.shell32.IsUserAnAdmin():
        say("管理者で実行していないので見ていません（管理者の PowerShell から実行すると見られます）")
        return
    for r in drives():
        try:
            p = subprocess.Popen(["fsutil", "usn", "readjournal", r[:2], "csv"], stdout=subprocess.PIPE,
                                 stderr=subprocess.DEVNULL)
            n = 0
            for raw in p.stdout:
                if b".db3" not in raw.lower() or b"capture.json" in raw.lower():
                    continue
                s = raw.decode("mbcs", "replace").strip()
                c = next(csv.reader(io.StringIO(s)))
                # 削除=0x200, 名前の変更（前）=0x1000, （後）=0x2000
                try:
                    code = int(c[3], 16)
                except Exception:
                    code = 0
                if code & 0x3200:
                    k = "削除" if code & 0x200 else ("名前の変更/移動（前）" if code & 0x1000 else "名前の変更/移動（後）")
                    say(f"  {r} {c[5] if len(c) > 5 else ''}  {k}: {c[1]}")
                    n += 1
            say(f"  {r} {n} 件（記録は古いものから消えるので、0 件でも「消していない」とは言えません）")
        except Exception as e:
            say(f"  {r} 見られませんでした: {e}")


def pose_path(app, name):
    safe = "".join(ch if (ch.isalnum() or ch in "-_") else "_" for ch in name)[:40]
    return app / "cache" / "ankle_pose" / f"pose_{safe}_{hashlib.md5(name.encode('utf-8')).hexdigest()[:8]}.npz"


_PTS = {}


def obj_points(path):
    """OBJ の、面に使われている頂点だけを読む（削ったモデルには、使われていない頂点が残っていることがある）。

    pyvista で読むより 5〜10 倍ほど速い。読めない書き方なら None を返す。
    """
    import numpy as np
    with open(path, "rb") as f:
        lines = f.read().split(b"\n")
    v = [x.split(None, 4)[1:4] for x in lines if x[:2] == b"v "]
    used = {t.partition(b"/")[0] for x in lines if x[:2] == b"f " for t in x.split()[1:]}
    idx = np.array([int(x) for x in used], dtype=int)
    if not v or not len(idx) or idx.min() < 1 or idx.max() > len(v):
        return None
    return np.array(v, dtype=float)[idx - 1]


def surf_dist(model, q):
    """点 q から、モデルの表面（いちばん近い頂点）までの距離 [mm]。"""
    import numpy as np
    import pyvista as pv
    if model not in _PTS:
        P = None
        if model.lower().endswith(".obj"):
            try:
                P = obj_points(model)
            except (ValueError, IndexError):
                P = None
        _PTS[model] = np.array(pv.read(model).points, dtype=float) if P is None else P
    return float(np.sqrt(((_PTS[model] - np.asarray(q, dtype=float)) ** 2).sum(1).min()))


def part_state(app, calib_only=False):
    try:
        import numpy as np
    except Exception:
        np = None
    st = app / "frs2015_gui_state_ankle_sim.json"
    if not st.exists():
        say(f"状態ファイルがありません: {st}")
        return
    s = json.load(open(st, encoding="utf-8"))
    tabs = s.get("tabs") or []
    groups = s.get("bone_groups") or {}
    hit = [t for t in tabs if any(k in str(t.get("name", "")) for k in KEYS)]
    if calib_only:
        return part_calib(hit, groups)
    head(f"6. ④（ArUco の検出）の結果が残っているか ← 残っていれば、骨の動きは .db3 なしで使えます\n   {app}")
    for t in hit:
        name = str(t.get("name", ""))
        sn = t.get("snapshot") or {}
        src = str(sn.get("ankle_depth", "") or "")
        say(f"■ {name}\n   ②の録画: {src or '（空）'} … {'あり' if src and os.path.exists(src) else '無い'}")
        p = pose_path(app, name)
        if p.exists() and np is not None:
            try:
                with np.load(str(p), allow_pickle=True) as z:
                    m = json.loads(str(z["meta_json"].item()))
                    det = {k[3:-9]: f"{100 * float(np.mean(z[k])):.0f}%" for k in z.files if k.endswith("_detected")}
                say(f"   ④の結果: ★あり {m.get('frame_count')} コマ / 検出率 {det} / 元の録画 {Path(str(m.get('source', ''))).name} / {when(p)}")
            except Exception as e:
                say(f"   ④の結果: ファイルはあるが読めません: {e}")
        else:
            say("   ④の結果: " + ("あり（numpy が無いので中は見ていません）" if p.exists() else "無い"))
    if not hit:
        say("名前に " + "・".join(KEYS) + " が入るタブはありません")
    used = {pose_path(app, str(t.get("name", ""))).name for t in tabs}
    d = app / "cache" / "ankle_pose"
    left = [f for f in (sorted(d.glob("pose_*.npz")) if d.is_dir() else []) if f.name not in used]
    say(f"\nいまのタブと結びつかない④の結果（タブの名前を変えた・消した分）: {len(left)} 件")
    for f in left:
        say(f"   {when(f)}  {f.name}")
    part_calib(hit, groups)


def part_calib(hit, groups):
    head("7. 骨のモデル・キャリブ・2点が、同じ座標のものか（バラバラの原因の確認）")
    say("キャリブのマーカーの位置と、2点の距離の点は、どちらもモデルの表面に乗っているはずです。\n"
        "10 mm より離れていたら、そのキャリブ・点は「別のモデル（別のスキャン）」のものです。")
    done = set()
    for t in hit:
        g = t.get("bone_group") or t.get("group")
        bones = (groups.get(g) or {}).get("bones") if g in groups else (t.get("snapshot") or {}).get("_bones")
        bones = bones or []
        key = json.dumps(bones, sort_keys=True, ensure_ascii=False)
        same = key in done
        done.add(key)
        say(f"\n■ {t.get('name', '')}" + (f"  [骨リスト共有: {(groups.get(g) or {}).get('name', g)}]" if g in groups else "")
            + ("  … 上のタブと同じ骨リスト" if same else ""))
        if same:
            continue
        by = {str(b.get("name", "")): b for b in bones}
        for b in bones:
            mp, cp = str(b.get("model_path", "") or ""), str(b.get("calib_model_path", "") or "")
            say(f"  ・{b.get('name', '')} (ID={b.get('aruco_id')})  モデル: {mp or '（なし）'}")
            if cp and cp != mp:
                say(f"      マーカー用モデル: {cp}")
            if b.get("display_model_path"):
                say(f"      表示変更用モデル: {b['display_model_path']}")
            M = b.get("marker_to_bone_T")
            if M is None:
                say("      キャリブ: なし（この骨は表示されません）")
                continue
            c = [M[0][3], M[1][3], M[2][3]]
            ref = cp or mp
            try:
                e = surf_dist(ref, c)
                if e > 10:
                    BAD.append(f"タブ「{t.get('name', '')}」の {b.get('name', '')}: キャリブ（{e:.0f} mm 離れている）")
                say(f"      キャリブのマーカーの位置 → {'マーカー用' if cp else ''}モデルの表面: {e:.1f} mm  "
                    + ("★★ 別のモデルのキャリブです（③をやり直す）" if e > 10 else "OK"))
            except Exception as ex:
                say(f"      キャリブの確認ができません: {ex}")
        for b in bones:
            for pr in (b.get("disp_pairs") or []):
                for bb, k in ((b, "point_a"), (by.get(str(pr.get("bone_b", ""))), "point_b")):
                    if not bb or not bb.get("model_path") or pr.get(k) is None:
                        continue
                    try:
                        e = surf_dist(str(bb["model_path"]), pr[k])
                        if e > 10:
                            BAD.append(f"タブ「{t.get('name', '')}」の 2点「{pr.get('name', '')}」（{bb.get('name', '')} 側・{e:.0f} mm 離れている）")
                        say(f"  2点「{pr.get('name', '')}」の {bb.get('name', '')} 側 → モデルの表面: {e:.1f} mm  "
                            + ("★★ 別のモデルで打った点です（打ち直す）" if e > 10 else "OK"))
                    except Exception as ex:
                        say(f"  2点の確認ができません: {ex}")


def main():
    global KEYS
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
    a = argparse.ArgumentParser(description="消えた録画の手がかり探しと、モデルとキャリブの点検（読み取り専用）")
    a.add_argument("app", nargs="?", help="FRS-SIMULATOR.py のあるフォルダ")
    a.add_argument("--tabs", nargs="+", help="詳しく見るタブの名前（一部でよい）")
    a.add_argument("--all", action="store_true", help="すべてのタブを見る")
    a.add_argument("--calib-only", action="store_true", help="モデルとキャリブの点検だけ（録画は探さない）")
    o = a.parse_args()
    if o.all or o.tabs:
        KEYS = tuple(o.tabs or ("",)) if not o.all else ("",)
    elif sys.stdin is not None and sys.stdin.isatty():
        a = input("調べるタブの名前の一部（いくつかあるときは空白で区切る。何も入れずに Enter ですべて）: ").split()
        KEYS = tuple(a) or ("",)
    say("調査日時:", datetime.datetime.now().strftime("%Y-%m-%d %H:%M"), "（読み取りだけ。何も変えません）")
    app = find_app(o.app)
    if app:
        part_state(app, o.calib_only)
    else:
        say("FRS-SIMULATOR.py のあるフォルダが見つかりません。 python check_recordings.py フォルダ で指定してください")
    if not o.calib_only:
        part_trash()
        part_usn()
        head("録画ファイルを探しています（数分かかることがあります）")
        part_files()
    if app:
        head("まとめ: モデルとキャリブ・2点の食い違い")
        say("\n".join("★★ " + x for x in BAD) if BAD else "見つかりませんでした（調べたタブの範囲で）")
    out = Path.home() / "Desktop"
    out = (out if out.is_dir() else Path.home()) / f"{'キャリブの点検' if o.calib_only else '調査結果'}_{datetime.datetime.now():%Y%m%d_%H%M%S}.txt"
    out.write_text("\n".join(OUT), encoding="utf-8-sig")
    print(f"\n結果を保存しました: {out}")


if __name__ == "__main__":
    main()
