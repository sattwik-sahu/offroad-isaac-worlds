"""Download the asset packs listed in assets/sources.yaml into this repository.

    pixi run fetch-assets                         # required packs
    pixi run fetch-assets --with worlds characters
    pixi run fetch-assets --only vegetation
    pixi run fetch-assets --list

Downloads go to assets/.downloads/ (resumable, kept so a re-run does not download again; delete it to free space)
and are unpacked as each pack's `extract` mapping says. A pack whose `check` path already exists is skipped.
"""
import argparse
import os
import shutil
import subprocess
import sys
import zipfile

import yaml

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
DL = os.path.join(ROOT, "assets", ".downloads")


def human(n):
    for u in ("B", "KB", "MB", "GB"):
        if n < 1024:
            return f"{n:.0f} {u}"
        n /= 1024
    return f"{n:.1f} TB"


def download(url, dest, size=None):
    if os.path.exists(dest) and (size is None or os.path.getsize(dest) == size):
        print(f"  have {os.path.relpath(dest, ROOT)}")
        return
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    if "drive.google.com" in url:
        import gdown
        gdown.download(url, dest, fuzzy=True, resume=True)
        return
    import requests
    from tqdm import tqdm
    part = dest + ".part"
    have = os.path.getsize(part) if os.path.exists(part) else 0
    headers = {"Range": f"bytes={have}-"} if have else {}
    with requests.get(url, stream=True, headers=headers, timeout=60) as r:
        r.raise_for_status()
        total = int(r.headers.get("content-length", 0)) + have
        mode = "ab" if have and r.status_code == 206 else "wb"
        with open(part, mode) as f, tqdm(total=total, initial=have if mode == "ab" else 0, unit="B",
                                          unit_scale=True, desc=os.path.basename(dest)) as bar:
            for chunk in r.iter_content(1 << 20):
                f.write(chunk)
                bar.update(len(chunk))
    if size and os.path.getsize(part) != size:
        raise RuntimeError(f"{url}: got {os.path.getsize(part)} bytes, expected {size}")
    os.replace(part, dest)


def extract(zpath, mapping):
    with zipfile.ZipFile(zpath) as z:
        names = z.namelist()
        for src, dst in mapping.items():
            src = "" if src in (".", "") else src.rstrip("/") + "/"
            dst_abs = os.path.join(ROOT, dst)
            members = [n for n in names if n.startswith(src) and not n.endswith("/")]
            print(f"  unpack {len(members)} files -> {os.path.relpath(dst_abs, ROOT)}/")
            for n in members:
                out = os.path.normpath(os.path.join(dst_abs, n[len(src):]))
                if not out.startswith(ROOT + os.sep):
                    raise RuntimeError(f"unsafe path in zip: {n}")
                os.makedirs(os.path.dirname(out), exist_ok=True)
                with z.open(n) as fi, open(out, "wb") as fo:
                    shutil.copyfileobj(fi, fo, 1 << 20)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--with", dest="extra", nargs="*", default=[], help="optional packs to add (worlds, characters, megascans)")
    ap.add_argument("--only", nargs="*", help="just these packs")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--force", action="store_true", help="fetch even if the check path exists")
    a = ap.parse_args()
    packs = yaml.safe_load(open(os.path.join(ROOT, "assets", "sources.yaml")))["packs"]
    if a.list:
        for k, p in packs.items():
            ok = os.path.exists(os.path.join(ROOT, p["check"]))
            src = p.get("url") or p.get("script") or "(not published yet)"
            print(f"{'installed' if ok else 'missing  '}  {k:11s} {'required' if p.get('required') else 'optional'}  {src}")
        return
    want = a.only or [k for k, p in packs.items() if p.get("required")] + a.extra
    missing = []
    for k in want:
        p = packs[k]
        print(f"== {k}: {p['what']}")
        if os.path.exists(os.path.join(ROOT, p["check"])) and not a.force:
            print(f"  installed ({p['check']})")
            continue
        if p.get("script"):
            subprocess.check_call([sys.executable, os.path.join(ROOT, p["script"])], cwd=ROOT)
            continue
        if not p.get("url"):
            print(f"  no download link yet: put the files in {p['check']} by hand, or set packs.{k}.url in assets/sources.yaml")
            missing.append(k)
            continue
        if p.get("bytes"):
            print(f"  {human(p['bytes'])}")
        z = os.path.join(DL, f"{k}.zip")
        download(p["url"], z, p.get("bytes"))
        extract(z, p["extract"])
    if missing:
        print(f"\nnot installed (no link): {', '.join(missing)}")
        sys.exit(1 if any(packs[k].get("required") for k in missing) else 0)
    print("\nall requested packs installed")


if __name__ == "__main__":
    main()
