"""Download a curated CC0 asset set from Poly Haven (https://polyhaven.com, all assets CC0).

Fills gaps in the local library: logs/trunks, branches, roots, boulders, ground textures, HDRI skies.
Files go to  <Assets>/External_CC0/{models,textures,hdri}/<asset_id>/  with md5 verification,
plus LICENSES.md listing every asset and source URL.

Run (system python is fine):  python3 tools/fetch_cc0.py  [--dry-run]
"""
import hashlib
import json
import os
import sys
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from paths import CC0 as DEST  # noqa: E402
UA = {"User-Agent": "offroad-sim-asset-fetch/1.0"}

MODELS = {
    # fallen logs / trunks / stumps
    "dead_tree_trunk": "fallen log", "dead_tree_trunk_02": "fallen log", "dead_quiver_trunk": "fallen log (dry)",
    "tree_stump_01": "stump", "tree_stump_02": "stump",
    # branches (dynamic debris)
    "dry_branches_medium_01": "branches", "dead_quiver_branch_01": "branch", "dead_quiver_branch_02": "branch",
    # exposed roots
    "root_cluster_01": "roots", "root_cluster_02": "roots", "single_root": "root", "pine_roots": "roots",
    # boulders / rocks / formations
    "boulder_01": "boulder", "namaqualand_boulder_02": "boulder", "namaqualand_boulder_03": "boulder",
    "namaqualand_boulder_04": "boulder", "namaqualand_boulder_05": "boulder", "namaqualand_boulder_06": "boulder",
    "namaqualand_boulders_01": "boulder cluster", "namaqualand_rocks_01": "rocks", "namaqualand_stones_01": "stones",
    "namaqualand_cliff_01": "rock formation", "rock_07": "rock", "rock_09": "rock", "stone_01": "stone",
    "rock_moss_set_01": "mossy rocks", "rock_moss_set_02": "mossy rocks", "rock_face_01": "rock outcrop",
    "rock_face_02": "rock outcrop",
    # understory / scrub plants missing locally
    "fern_02": "fern", "wild_rooibos_bush": "scrub bush", "shrub_02": "shrub", "shrub_03": "shrub",
    "shrub_04": "shrub", "moss_01": "moss patch",
}
TEXTURES = {
    "brown_mud_02": "mud", "brown_mud_leaves_01": "mud+leaves", "forest_floor": "forest floor",
    "forest_leaves_02": "leaf litter", "forest_ground_04": "forest ground", "forrest_ground_01": "forest ground",
    "dry_ground_01": "dry soil", "dry_ground_rocks": "dry soil+rocks", "dry_mud_field_001": "cracked dry mud",
    "dry_decay_leaves": "dry leaves", "sandy_gravel_02": "sandy gravel", "sand_01": "sand",
    "gravel_ground_01": "gravel", "rocks_ground_02": "rocky ground", "rock_ground": "rock ground",
    "leaf_scattered_gravel": "gravel+leaves", "aerial_grass_rock": "grass+rock", "grass_path_2": "grass/dirt",
    "mossy_rock": "moss rock", "red_laterite_soil_stones": "laterite soil",
    # W6 snowy world
    "snow_01": "fresh snow", "snow_02": "fresh snow 2", "snow_03": "dirty snow", "snow_04": "dirty snow 2",
    "rocks_ground_04": "rocky ground with snow",
}
TEX_MAPS = ["Diffuse", "nor_gl", "Rough", "AO", "Displacement", "arm"]
HDRIS = {
    "kloofendal_overcast_puresky": "W1 overcast post-rain",
    "qwantani_afternoon_puresky": "W2 clear summer afternoon",
    "syferfontein_18d_clear_puresky": "W3 clear morning (sun 18 deg)",
    "kloofendal_misty_morning_puresky": "W4 misty overcast morning",
    "kloofendal_48d_partly_cloudy_puresky": "W5 partly cloudy",
    "snow_field_puresky": "W6 overcast winter sky",
}


def get_json(url):
    with urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=60) as r:
        return json.load(r)


def fetch(url, path, md5=None, dry=False):
    if os.path.exists(path) and (md5 is None or hashlib.md5(open(path, "rb").read()).hexdigest() == md5):
        return 0
    if dry:
        print("  would get", url)
        return 0
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".part"
    with urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=300) as r, open(tmp, "wb") as f:
        while chunk := r.read(1 << 20):
            f.write(chunk)
    if md5 and hashlib.md5(open(tmp, "rb").read()).hexdigest() != md5:
        os.remove(tmp)
        raise RuntimeError(f"md5 mismatch {url}")
    os.replace(tmp, path)
    return os.path.getsize(path)


def main():
    dry = "--dry-run" in sys.argv
    total = 0
    lic = ["# External CC0 assets\n", "All assets from Poly Haven (https://polyhaven.com), license CC0 1.0 (public domain).\n",
           "| type | id | purpose | source |", "|---|---|---|---|"]
    for aid, purpose in MODELS.items():
        files = get_json(f"https://api.polyhaven.com/files/{aid}")
        # prefer native USD (usdc + textures), fall back to glTF
        fmt = "usd" if "usd" in files else "gltf"
        res = "2k" if "2k" in files[fmt] else sorted(files[fmt])[0]
        entry = files[fmt][res][fmt]
        base = os.path.join(DEST, "models", aid)
        total += fetch(entry["url"], os.path.join(base, os.path.basename(entry["url"])), entry.get("md5"), dry)
        for rel, inc in entry.get("include", {}).items():
            total += fetch(inc["url"], os.path.join(base, rel), inc.get("md5"), dry)
        lic.append(f"| model | {aid} | {purpose} | https://polyhaven.com/a/{aid} |")
        print(f"model {aid} [{fmt} {res}] total={total/1e6:.0f}MB", flush=True)
    for aid, purpose in TEXTURES.items():
        files = get_json(f"https://api.polyhaven.com/files/{aid}")
        for m in TEX_MAPS:
            if m in files and "2k" in files[m]:
                e = files[m]["2k"].get("jpg") or files[m]["2k"].get("png")
                total += fetch(e["url"], os.path.join(DEST, "textures", aid, os.path.basename(e["url"])), e.get("md5"), dry)
        lic.append(f"| texture | {aid} | {purpose} | https://polyhaven.com/a/{aid} |")
        print(f"texture {aid} total={total/1e6:.0f}MB", flush=True)
    for aid, purpose in HDRIS.items():
        files = get_json(f"https://api.polyhaven.com/files/{aid}")
        e = files["hdri"]["4k"]["hdr"]
        total += fetch(e["url"], os.path.join(DEST, "hdri", os.path.basename(e["url"])), e.get("md5"), dry)
        lic.append(f"| hdri | {aid} | {purpose} | https://polyhaven.com/a/{aid} |")
        print(f"hdri {aid} total={total/1e6:.0f}MB", flush=True)
    if not dry:
        open(os.path.join(DEST, "LICENSES.md"), "w").write("\n".join(lic) + "\n")
    print(f"DONE downloaded {total/1e9:.2f} GB into {DEST}")


if __name__ == "__main__":
    main()
