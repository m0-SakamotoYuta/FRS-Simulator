# -*- coding: utf-8 -*-
"""録画のフォルダを写したあと、「元を消してよいか」を確かめる（読み取り専用。コピーも削除もしない）。

使い方: 引数なしで、写し元と写し先のフォルダを選ぶ画面が出る。コマンドなら
    python check_copy.py 写し元 写し先 [--full]
  ふつうは、大きさ＋中身の抜き取り（初め・途中 6 か所・終わり）で比べる。--full は中身を全部比べる（時間がかかる）。
"""
import argparse
import ctypes
import datetime
import hashlib
import json
import os
import sys
from pathlib import Path

CH = 1 << 20


def volume_fs(path):
    fs = ctypes.create_unicode_buffer(64)
    ctypes.windll.kernel32.GetVolumeInformationW(os.path.splitdrive(os.path.abspath(path))[0] + "\\", None, 0, None, None, None, fs, 64)
    return fs.value or "不明"


def digest(p, full):
    n = os.path.getsize(p)
    h = hashlib.sha256()
    with open(p, "rb") as f:
        if full or n <= 8 * CH:
            while True:
                b = f.read(8 * CH)
                if not b:
                    break
                h.update(b)
        else:
            for k in range(8):
                f.seek(int((n - CH) * k / 7))
                h.update(f.read(CH))
    return h.hexdigest()


def db3_state(p):
    """.db3（SQLite）が途中で切れていないか。先頭に書かれたページ数 × 大きさ と、実際の大きさを比べる。"""
    try:
        n = os.path.getsize(p)
        with open(p, "rb") as f:
            b = f.read(100)
        if n < 1e6:
            return f"ほとんど空です（{n / 1e3:.0f} KB）"
        if not b.startswith(b"SQLite format 3\0"):
            return "録画のファイルの形ではありません"
        page = int.from_bytes(b[16:18], "big")
        page = 65536 if page == 1 else page
        want = page * int.from_bytes(b[28:32], "big")
        if want and n < want:
            return f"途中で切れています（{n / 1e9:.2f} GB / 本来 {want / 1e9:.2f} GB）"
        return ""
    except OSError as e:
        return f"読めません: {e}"


def files(root):
    return {os.path.relpath(os.path.join(d, f), root): os.path.join(d, f) for d, _, fs in os.walk(root) for f in fs}


def compare(src, dst, full=False, say=print):
    """(問題の一覧, 調べたファイルの数)。"""
    src, dst = os.path.abspath(src), os.path.abspath(dst)
    bad = []
    if not os.path.isdir(src) or not os.path.isdir(dst):
        return ["フォルダが見つかりません"], 0
    a, b = Path(src).resolve(), Path(dst).resolve()
    if a == b or a in b.parents or b in a.parents:
        return ["写し元と写し先が同じか、片方がもう片方の中にあります"], 0
    fs = volume_fs(dst)
    say(f"写し元: {src}（{volume_fs(src)}）\n写し先: {dst}（{fs}）")
    if fs.upper() == "FAT32":
        say("⚠ 写し先は FAT32 です。1 つ 4 GB を超えるファイル（長い録画の .db3）は入りません。exFAT か NTFS の媒体を使ってください。")
    A, B = files(src), files(dst)
    for i, (r, p) in enumerate(sorted(A.items()), 1):
        q = B.get(r)
        size = os.path.getsize(p)
        if q is None:
            bad.append(f"写し先に無い: {r}（{size / 1e9:.2f} GB）")
        elif os.path.getsize(q) != size:
            bad.append(f"大きさが違う: {r}（元 {size:,} / 写し {os.path.getsize(q):,} バイト）")
        else:
            try:
                if digest(p, full) != digest(q, full):
                    bad.append(f"中身が違う: {r}")
            except OSError as e:
                bad.append(f"読めない: {r}（{e}）")
        if size > 1e9 or i % 200 == 0:
            say(f"  {i}/{len(A)}  {r}")
    for name, root, F in (("写し元", src, A), ("写し先", dst, B)):
        for r, p in sorted(F.items()):
            low = r.lower()
            if low.endswith(".db3.capture.json") and not os.path.exists(p[:-len(".capture.json")]):
                n = ""
                try:
                    n = f"・{json.load(open(p, encoding='utf-8')).get('n')} コマの録画"
                except Exception:
                    pass
                bad.append(f"{name}に JSON だけあって .db3 が無い: {r[:-len('.capture.json')]}{n}")
            elif low.endswith(".db3"):
                s = db3_state(p)
                if s:
                    bad.append(f"{name}の .db3: {r} … {s}")
    return bad, len(A)


def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
    a = argparse.ArgumentParser(description="録画の写しを確かめる（読み取り専用）")
    a.add_argument("src", nargs="?")
    a.add_argument("dst", nargs="?")
    a.add_argument("--full", action="store_true", help="中身を全部比べる")
    o = a.parse_args()
    if not o.src or not o.dst:
        import tkinter as tk
        from tkinter import filedialog
        w = tk.Tk()
        w.withdraw()
        w.attributes("-topmost", True)
        o.src = o.src or filedialog.askdirectory(parent=w, title="写し元のフォルダ（コピーする前からある方）")
        o.dst = o.dst or (filedialog.askdirectory(parent=w, title="写し先のフォルダ（写し元と同じ中身のはずの方）") if o.src else "")
        w.destroy()
        if not o.src or not o.dst:
            print("やめました")
            return 2
    L = []

    def say(s):
        L.append(s)
        print(s, flush=True)

    say(f"録画の写しの確認  {datetime.datetime.now():%Y-%m-%d %H:%M}（{'中身を全部比べる' if o.full else '大きさ＋中身の抜き取り'}）")
    bad, n = compare(o.src, o.dst, o.full, say)
    say("\n" + "=" * 60)
    if bad or not n:
        say(f"★★ まだ元を消さないでください（問題 {len(bad)} 件・調べたファイル {n} 個）")
        for x in bad or ["写し元にファイルがありません"]:
            say("・" + x)
    else:
        say(f"○ {n} 個のファイルはすべて写っています。.db3 もそろっています。")
    d = Path.home() / "Desktop"
    f = (d if d.is_dir() else Path.home()) / f"写しの確認_{datetime.datetime.now():%Y%m%d_%H%M%S}.txt"
    f.write_text("\n".join(L), encoding="utf-8-sig")
    print(f"\n結果を保存しました: {f}")
    return 1 if bad or not n else 0


if __name__ == "__main__":
    sys.exit(main())
