"""Maintainers: zip the packs that are not downloadable from their original source, for upload (Google Drive ...).

    pixi run pack-assets                    # library + characters + worlds
    pixi run pack-assets library            # just one

Writes dist/offroad-<pack>.zip with paths relative to the repository root, the layout `pixi run fetch-assets`
unpacks. Upload each zip, share it as "Anyone with the link", and paste the link into assets/sources.yaml.
"""
import os
import sys
import zipfile

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
PACKS = {
    "library": ["assets/lib", "assets/textures", "assets/catalog", "assets/cache"],
    "characters": ["assets/packs/animals", "assets/characters"],
    "worlds": ["worlds"],
    "robots": ["robots"],
}
SKIP = (".locks", "__pycache__", ".part")


def main():
    names = sys.argv[1:] or list(PACKS)
    os.makedirs(os.path.join(ROOT, "dist"), exist_ok=True)
    for name in names:
        out = os.path.join(ROOT, "dist", f"offroad-{name}.zip")
        n = 0
        with zipfile.ZipFile(out, "w", zipfile.ZIP_STORED, allowZip64=True) as z:   # USD/JPG/PNG barely compress
            for top in PACKS[name]:
                for d, _, files in os.walk(os.path.join(ROOT, top), followlinks=True):
                    if any(s in d for s in SKIP):
                        continue
                    for f in files:
                        p = os.path.join(d, f)
                        z.write(p, os.path.relpath(p, ROOT))
                        n += 1
        print(f"{os.path.relpath(out, ROOT)}: {n} files, {os.path.getsize(out) / 2**20:.0f} MB")


if __name__ == "__main__":
    main()
