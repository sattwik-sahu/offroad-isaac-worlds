# Asset packs

The worlds are built from third-party asset packs. `pixi run fetch-assets` downloads them into `assets/`, as
listed in `assets/sources.yaml`. Nothing is looked up outside the repository: every USD layer references
`assets/…` with relative paths, so the clone can be moved or copied anywhere.

| Pack | Folder | Source | Needed for |
|---|---|---|---|
| **vegetation** | `assets/packs/Vegetation` | NVIDIA Omniverse *Vegetation* sample pack, `Vegetation_NVD@10012.zip` (2.7 GB), [direct download](https://d4i3qtqj3r0z5.cloudfront.net/Vegetation_NVD@10012.zip) | trees, shrubs, grass, tropical plants in every world |
| **cc0** | `assets/packs/External_CC0` | [Poly Haven](https://polyhaven.com) (CC0), fetched asset by asset by `tools/fetch_cc0.py` | HDRI skies, ground textures, logs, stumps, roots, boulders |
| **library** | `assets/lib`, `assets/textures`, `assets/catalog` | lab Google Drive (`offroad-library.zip`) | the converted, metre-scaled wrappers the worlds reference |
| worlds | `worlds/` | lab Google Drive (`offroad-worlds.zip`) | optional: the six built worlds |
| robots | `robots/` | lab Google Drive (`offroad-robots.zip`) | optional: Jackal / Warthog USDs with sensors and ROS 2 graphs |
| characters | `assets/packs/animals`, `assets/characters` | lab Google Drive (`offroad-characters.zip`) | optional: [easter eggs](worlds/generate.md#3-easter-eggs) |
| megascans | `assets/packs/megascans` | Megascans *African Slate Quarry* kit from [Fab](https://www.fab.com) (FBX + JPG) | only to rebuild `assets/lib` from source |

The **bold** packs are required to open a world. An entry with an empty `url` in `assets/sources.yaml` has not
been published yet: `fetch-assets` says so and names the folder to fill by hand.

## Publishing the lab packs (maintainers)

```bash
pixi run pack-assets                 # dist/offroad-{library,characters,worlds,robots}.zip
```

Upload each zip to Google Drive, share it as *Anyone with the link*, and paste the link into the matching
`url:` in `assets/sources.yaml`. Then commit. Drive links are downloaded with `gdown`, which handles Drive's
large-file confirmation page.

## Rebuilding the library from source

`assets/lib` is built from the vegetation, CC0 and Megascans packs. You only need to do this to add assets:

```bash
source tools/usd_env.sh
python3 tools/fetch_cc0.py                                  # CC0 models / textures / HDRIs
$ISAAC_SIM_PATH/python.sh tools/convert_fbx.py assets/packs/megascans assets/lib/rocks_ms/geo
kpy tools/normalize_assets.py                               # metre scale, pivots, 2K textures
kpy tools/build_asset_lib.py                                # wrappers + collision proxies
```

`tools/asset_registry.py` lists every prototype with its source, class, collider and footprint. To add a plant,
give it an entry there, then use its name in a world config's `species:`.

## Licences

The asset packs keep their own licences: the NVIDIA Omniverse licence for the Vegetation pack, CC0 for Poly
Haven, and the Fab Standard License for Megascans. The code in this repository is Apache-2.0.
