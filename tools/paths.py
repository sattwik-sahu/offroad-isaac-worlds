"""Every location the tools use, relative to the repository (override the packs folder with OFFROAD_PACKS).

    assets/packs/Vegetation/      NVIDIA Omniverse "Vegetation" sample pack (Vegetation_NVD@10012)
    assets/packs/External_CC0/    Poly Haven / ambientCG CC0 models, textures, HDRIs (tools/fetch_cc0.py)
    assets/packs/megascans/       Megascans "African Slate Quarry" kit (FBX + JPG), source of the rock scans
    assets/packs/animals/         rigged character / animal models (*.usdz, *.glb) for the optional easter eggs
    assets/lib, assets/textures   the converted, metre-scaled library the worlds reference (built from the packs)

`pixi run fetch-assets` fills assets/ (see assets/sources.yaml).
"""
import os

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
PACKS = os.path.abspath(os.environ.get("OFFROAD_PACKS", os.path.join(ROOT, "assets", "packs")))
VEGETATION = os.path.join(PACKS, "Vegetation")
CC0 = os.path.join(PACKS, "External_CC0")
MEGASCANS = os.path.join(PACKS, "megascans")
ANIMALS = os.path.join(PACKS, "animals")
LIB = os.path.join(ROOT, "assets", "lib")
WORLDS = os.path.join(ROOT, "worlds")
