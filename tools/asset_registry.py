"""Central registry of every prototype used by the off-road worlds.

Each entry:  name -> dict(src=..., cls=..., phys=..., [scale=(lo,hi)], [concave=True])
  src   : 'veg:<rel path under Assets/Vegetation>'  (cm assets, referenced in place, scale 0.01 baked)
          'lib:<name>'                             (normalized/decimated geometry in assets/lib/*/geo)
  cls   : collision / scatter class
          tree          static, trunk capsule collider (fitted to bark/trunk points)
          shrub_solid   static, low convex hull (woody, robot-blocking bush)
          shrub_woody   static, convex collider around the stem core only (woody / rigid bush: a vehicle brushes
                        the outer foliage but is stopped by the stems)
          shrub_soft    visual only (herbaceous plant, tall grass)        -> robot can push through (no collider)
          groundcover   visual only, scattered with PointInstancers (grass, ferns, litter, pebbles, small roots)
          rock          static, convex hull collider (convexDecomposition if concave=True)
          log           static, convex hull / decomposition collider
          debris        DYNAMIC rigid body, convex hull collider (branches, loose stones)
  phys  : physics material key (see physics_materials in generate_world.py)
  scale : default uniform random scale range applied at scatter time (world configs may override)
"""

VEG = {
    # ---- broadleaf / tropical trees -------------------------------------------------------------
    "American_Beech": dict(src="veg:Trees/American_Beech.usd", cls="tree", phys="wood", scale=(1.6, 2.3)),
    "Largetooth_Aspen": dict(src="veg:Trees/Largetooth_Aspen.usd", cls="tree", phys="wood", scale=(1.3, 1.8)),
    "Gray_Birch": dict(src="veg:Trees/Gray_Birch.usd", cls="tree", phys="wood", scale=(2.0, 3.0)),
    "Red_Maple": dict(src="veg:Trees/Red_Maple.usd", cls="tree", phys="wood", scale=(1.4, 2.0)),
    "Sugar_Maple": dict(src="veg:Trees/Sugar_Maple.usd", cls="tree", phys="wood", scale=(1.2, 1.7)),
    "Black_Oak": dict(src="veg:Trees/Black_Oak.usd", cls="tree", phys="wood", scale=(0.8, 1.1)),
    "Scarlet_Oak": dict(src="veg:Trees/Scarlet_Oak.usd", cls="tree", phys="wood", scale=(1.1, 1.5)),
    "Shumard_Oak": dict(src="veg:Trees/Shumard_Oak.usd", cls="tree", phys="wood", scale=(1.2, 1.6)),
    "White_Ash": dict(src="veg:Trees/White_Ash.usd", cls="tree", phys="wood", scale=(1.3, 1.8)),
    "Honey_Locust": dict(src="veg:Trees/Honey_Locust.usd", cls="tree", phys="wood", scale=(1.1, 1.5)),
    "Hawthorn": dict(src="veg:Trees/Hawthorn.usd", cls="tree", phys="wood", scale=(0.7, 1.1)),
    "Common_Apple": dict(src="veg:Trees/Common_Apple.usd", cls="tree", phys="wood", scale=(0.9, 1.3)),
    "Siberian_Crab_Apple": dict(src="veg:Trees/Siberian_Crab_Apple.usd", cls="tree", phys="wood", scale=(0.8, 1.2)),
    "Elm_Sapling": dict(src="veg:Trees/Elm_Sapling.usd", cls="tree", phys="wood", scale=(1.0, 1.6)),
    "Dogwood": dict(src="veg:Trees/Dogwood.usd", cls="tree", phys="wood", scale=(1.0, 1.5)),
    "Japanese_Flame": dict(src="veg:Plant_Tropical/Japanese_Flame.usd", cls="tree", phys="wood", scale=(1.0, 1.5)),
    "Cuban_Royal_Palm": dict(src="veg:Plant_Tropical/Cuban_Royal_Palm.usd", cls="tree", phys="wood", scale=(1.2, 1.9)),
    "Hurricane_Palm": dict(src="veg:Plant_Tropical/Hurricane_Palm.usd", cls="tree", phys="wood", scale=(1.3, 2.0)),
    "Golden_Malay_Palm": dict(src="veg:Plant_Tropical/Golden_Malay_Palm.usd", cls="tree", phys="wood", scale=(1.2, 1.8)),
    "Travelers_Palm": dict(src="veg:Plant_Tropical/Travelers_Palm.usd", cls="tree", phys="wood", scale=(1.0, 1.4)),
    "Australian_Tree_Fern": dict(src="veg:Plant_Tropical/Australian_Tree_Fern.usd", cls="tree", phys="wood", scale=(1.0, 1.6)),
    "Japanese_Fiber_Banana": dict(src="veg:Plant_Tropical/Japanese_Fiber_Banana.usd", cls="tree", phys="wood", scale=(1.0, 1.5)),
    # ---- conifers -------------------------------------------------------------------------------
    "Douglas_Fir": dict(src="veg:Trees/Douglas_Fir.usd", cls="tree", phys="wood", scale=(1.6, 2.6)),
    "Eastern_Hemlock": dict(src="veg:Trees/Eastern_Hemlock.usd", cls="tree", phys="wood", scale=(1.8, 2.8)),
    "Yellow_Pine": dict(src="veg:Trees/Yellow_Pine.usd", cls="tree", phys="wood", scale=(0.6, 0.9)),
    "White_Pine": dict(src="veg:Trees/White_Pine.usd", cls="tree", phys="wood", scale=(1.2, 2.5)),
    "Red_Cedar": dict(src="veg:Trees/Red_Cedar.usd", cls="tree", phys="wood", scale=(1.2, 2.2)),
    # ---- shrubs ---------------------------------------------------------------------------------
    "Acacia": dict(src="veg:Shrub/Acacia.usd", cls="shrub_solid", phys="wood", scale=(1.0, 2.0)),
    "Barberry": dict(src="veg:Shrub/Barberry.usd", cls="shrub_woody", phys="wood", scale=(0.9, 1.5)),
    "Juniper": dict(src="veg:Shrub/Juniper.usd", cls="shrub_solid", phys="wood", scale=(1.0, 2.0)),
    "Cedar_Shrub": dict(src="veg:Shrub/Cedar_Shrub.usd", cls="shrub_solid", phys="wood", scale=(1.0, 1.8)),
    "Yew": dict(src="veg:Shrub/Yew.usd", cls="shrub_solid", phys="wood", scale=(0.9, 1.5)),
    "Boxwood": dict(src="veg:Shrub/Boxwood.usd", cls="shrub_solid", phys="wood", scale=(0.9, 1.6)),
    "Privet": dict(src="veg:Shrub/Privet.usd", cls="shrub_woody", phys="wood", scale=(0.9, 1.4)),
    "Burning_Bush": dict(src="veg:Shrub/Burning_Bush.usd", cls="shrub_woody", phys="wood", scale=(0.8, 1.2)),
    "Hibiscus": dict(src="veg:Shrub/Hibiscus.usd", cls="shrub_woody", phys="wood", scale=(0.9, 1.4)),
    "Forsythia": dict(src="veg:Shrub/Forsythia.usd", cls="shrub_woody", phys="wood", scale=(0.7, 1.1)),
    "Vibernum": dict(src="veg:Shrub/Vibernum.usd", cls="shrub_woody", phys="wood", scale=(1.0, 1.6)),
    "Oleander": dict(src="veg:Shrub/Oleander.usd", cls="shrub_woody", phys="wood", scale=(0.9, 1.3)),
    "Honey_Myrtle": dict(src="veg:Plant_Tropical/Honey_Myrtle.usd", cls="shrub_solid", phys="wood", scale=(1.0, 1.6)),
    "Buddha_Belly_Bamboo": dict(src="veg:Plant_Tropical/Buddha_Belly_Bamboo.usd", cls="shrub_woody", phys="wood", scale=(1.0, 1.6)),
    "Crane_Lily": dict(src="veg:Plant_Tropical/Crane_Lily.usd", cls="shrub_soft", phys="wood", scale=(1.0, 1.5)),
    "Agave": dict(src="veg:Plant_Tropical/Agave.usd", cls="shrub_woody", phys="wood", scale=(0.8, 1.5)),
    "Dagger": dict(src="veg:Plant_Tropical/Dagger.usd", cls="shrub_woody", phys="wood", scale=(0.8, 1.3)),
    "Pampas_Grass": dict(src="veg:Shrub/Pampas_Grass.usd", cls="shrub_soft", phys="grass", scale=(0.7, 1.1)),
    "Fountain_Grass_Short": dict(src="veg:Shrub/Fountain_Grass_Short.usd", cls="shrub_soft", phys="grass", scale=(0.6, 1.0)),
    "Prairie_Dropseed": dict(src="veg:Shrub/Prairie_Dropseed.usd", cls="shrub_soft", phys="grass", scale=(0.5, 0.9)),
    # ---- added after vegetation research (ecologically matched species per world) --------------
    # W1 East-Asian subtropical forest
    "Windmill_Palm": dict(src="veg:Plant_Tropical/Windmill_Palm.usd", cls="tree", phys="wood", scale=(2.2, 3.5)),     # Trachycarpus fortunei
    "Kousa_Dogwood": dict(src="veg:Trees/Kousa_Dogwood.usd", cls="tree", phys="wood", scale=(1.8, 2.6)),            # Cornus kousa
    "Japanese_Maple": dict(src="veg:Trees/Japanese_Maple.usd", cls="tree", phys="wood", scale=(1.3, 1.9)),          # Acer palmatum
    "Magnolia": dict(src="veg:Shrub/Magnolia.usd", cls="shrub_woody", phys="wood", scale=(1.2, 1.8)),
    "Hydrangea": dict(src="veg:Shrub/Hydrangea.usd", cls="shrub_woody", phys="wood", scale=(1.0, 1.4)),
    "Daphne": dict(src="veg:Shrub/Daphne.usd", cls="shrub_woody", phys="wood", scale=(1.0, 1.5)),
    "Holly": dict(src="veg:Shrub/Holly.usd", cls="shrub_solid", phys="wood", scale=(1.4, 2.4)),                    # Ilex (evergreen)
    "Japanese_Painted_Fern": dict(src="veg:Plant_Tropical/Japanese_Painted_Fern.usd", cls="groundcover", phys="grass", scale=(1.0, 1.8)),
    # W3/W4 North American understory
    "Service_Berry": dict(src="veg:Trees/Service_Berry.usd", cls="tree", phys="wood", scale=(0.5, 0.8)),           # Amelanchier
    "Blue_Berry_Elder": dict(src="veg:Trees/Blue_Berry_Elder.usd", cls="shrub_woody", phys="wood", scale=(0.6, 0.9)),  # Sambucus
    "Lupin": dict(src="veg:Shrub/Lupin.usd", cls="groundcover", phys="grass", scale=(0.5, 0.8)),                   # prairie forb
    # W5 Karoo (naturalised Agave americana)
    "Century": dict(src="veg:Shrub/Century.usd", cls="shrub_woody", phys="wood", scale=(2.0, 3.0)),
    # ---- ground cover (PointInstancer, no physics) ----------------------------------------------
    "Switchgrass": dict(src="veg:Shrub/Switchgrass.usd", cls="groundcover", phys="grass", scale=(0.5, 1.0)),
    "Grass_Short_A": dict(src="veg:Shrub/Grass_Short_A.usd", cls="groundcover", phys="grass", scale=(0.8, 1.3)),
    "Grass_Short_B": dict(src="veg:Shrub/Grass_Short_B.usd", cls="groundcover", phys="grass", scale=(0.8, 1.4)),
    "Grass_Short_C": dict(src="veg:Shrub/Grass_Short_C.usd", cls="groundcover", phys="grass", scale=(0.8, 1.4)),
    "fallcluster1": dict(src="veg:Debris/fallcluster1.usd", cls="groundcover", phys="soil", scale=(1.0, 2.0)),
    "fallcluster2": dict(src="veg:Debris/fallcluster2.usd", cls="groundcover", phys="soil", scale=(1.0, 2.0)),
    "oakfall1": dict(src="veg:Debris/oakfall1.usd", cls="groundcover", phys="soil", scale=(1.0, 1.5)),
    "rock_small_01": dict(src="veg:Rocks/rock_small_01.usda", cls="groundcover", phys="rock", scale=(0.5, 1.2)),
    "rock_small_04": dict(src="veg:Rocks/rock_small_04.usda", cls="groundcover", phys="rock", scale=(0.5, 1.2)),
    "rock_small_08": dict(src="veg:Rocks/rock_small_08.usda", cls="groundcover", phys="rock", scale=(0.5, 1.2)),
    "rock_small_12": dict(src="veg:Rocks/rock_small_12.usda", cls="groundcover", phys="rock", scale=(0.5, 1.2)),
}


def _lib(names, cls, phys, scale=(0.8, 1.2), **kw):
    return {n: dict(src=f"lib:{n}", cls=cls, phys=phys, scale=scale, **kw) for n in names}


LIB = {}
# Megascans slate quarry scans: boulders / slabs / scree
LIB.update(_lib(["ms_xbkgcc1", "ms_xbkgcfh", "ms_xbkgdbu", "ms_xb5gbjo", "ms_xb5sabi", "ms_xbkndde", "ms_xbkndhe",
                 "ms_xblhegj", "ms_xbmgcgy", "ms_xbrgfar", "ms_xbrgfep", "ms_xbrgfjp", "ms_xbsleem", "ms_xbteejw",
                 "ms_xckjajs"], "rock", "rock", (0.8, 1.6)))
LIB.update(_lib(["ms_xbnjbc3", "ms_xbrdfck", "ms_xcdeajb", "ms_xcghcfe", "ms_xckifaf", "ms_xckjagi"], "rock", "rock",
                (0.9, 1.5), concave=True))
LIB.update(_lib(["ms_xbnhajp", "ms_xbtefbk", "ms_xcbfbjy", "ms_xcbefda", "ms_xbslbci", "ms_xbtgah3", "ms_xccibem",
                 "ms_xcbfdim"], "rock", "rock", (0.8, 1.3)))  # flat slabs (low obstacles / steps)
LIB.update(_lib(["ms_xb5ebhf", "ms_xb5lch2", "ms_xb5hdjg", "ms_xb5ecaf", "ms_xb5gfgm"], "groundcover", "gravel",
                (0.8, 1.3)))  # scree / gravel patches (decals, no collider: < 10 cm relief)
LIB.update(_lib(["ms_xbsfcgu", "ms_xbsfdip", "ms_xbsfefc", "ms_xbsgdeh", "ms_xbsgdgh", "ms_xbsgfgp", "ms_xbshfee",
                 "ms_xbsiceg", "ms_xbshdih"], "debris", "rock", (0.8, 1.3)))  # 15-35 cm loose stones (dynamic)
# Poly Haven
LIB.update(_lib(["boulder_01", "namaqualand_boulder_02", "namaqualand_boulder_03", "namaqualand_boulder_04",
                 "namaqualand_boulder_05", "namaqualand_boulder_06"], "rock", "rock", (0.8, 2.2)))
LIB.update(_lib(["rock_moss_set_01_rock01", "rock_moss_set_01_rock02", "rock_moss_set_01_rock03",
                 "rock_moss_set_01_rock04", "rock_moss_set_01_rock05", "rock_moss_set_01_rock06",
                 "rock_moss_set_02_rock07", "rock_moss_set_02_rock08", "rock_moss_set_02_rock09",
                 "rock_moss_set_02_rock10", "rock_moss_set_02_rock11", "rock_moss_set_02_rock12",
                 "rock_moss_set_02_rock13"], "rock", "rock", (0.6, 1.3)))
LIB.update(_lib(["namaqualand_cliff_01", "rock_face_01", "rock_face_02"], "rock", "rock", (0.8, 1.4), concave=True))
LIB.update(_lib(["namaqualand_boulders_01_a", "namaqualand_boulders_01_b", "namaqualand_rocks_01_a",
                 "namaqualand_rocks_01_b", "namaqualand_rocks_01_c", "namaqualand_rocks_01_d", "rock_07"],
                "debris", "rock", (0.8, 1.4)))
LIB.update(_lib(["namaqualand_stones_01_a", "namaqualand_stones_01_b", "namaqualand_stones_01_c",
                 "namaqualand_stones_01_d", "namaqualand_stones_01_e", "rock_09", "stone_01"], "groundcover", "rock",
                (0.8, 1.5)))
LIB.update(_lib(["dead_tree_trunk", "dead_tree_trunk_02", "dead_quiver_trunk"], "log", "wood", (0.8, 1.6)))
LIB.update(_lib(["tree_stump_01", "tree_stump_02"], "log", "wood", (0.7, 1.2)))
LIB.update(_lib(["dry_branches_medium_01_a", "dry_branches_medium_01_b", "dry_branches_medium_01_c",
                 "dead_quiver_branch_01", "dead_quiver_branch_02"], "debris", "wood", (0.8, 1.6)))
LIB.update(_lib(["root_cluster_01", "root_cluster_02_a", "pine_roots_a", "pine_roots_b", "single_root"], "log", "wood",
                (0.8, 1.3), concave=True))
LIB.update(_lib(["root_cluster_02_b", "root_cluster_02_d", "root_cluster_02_f"], "groundcover", "wood", (0.8, 1.3)))
LIB.update(_lib(["fern_02_a", "fern_02_b", "fern_02_c", "fern_02_d"], "groundcover", "grass", (0.8, 1.6)))
LIB.update(_lib(["wild_rooibos_bush_a", "wild_rooibos_bush_b", "wild_rooibos_bush_c"], "shrub_woody", "wood", (1.0, 2.0)))
LIB.update(_lib(["shrub_02_a", "shrub_02_b", "shrub_02_c", "shrub_02_d"], "shrub_woody", "wood", (0.8, 1.4)))
LIB.update(_lib(["shrub_03_a", "shrub_03_b", "shrub_04_c", "shrub_04_d"], "groundcover", "grass", (1.0, 2.0)))
LIB.update(_lib(["ms_wk1ncbxja_VarC_LOD2", "ms_wk1ncbxja_VarE_LOD2", "ms_wk1ncbxja_VarA_LOD2"], "shrub_woody", "wood",
                (0.8, 1.3)))
LIB.update(_lib(["ms_uddmcgbia_VarA_LOD1", "ms_uddmcgbia_VarF_LOD1"], "groundcover", "grass", (0.8, 1.5)))

REGISTRY = {**VEG, **LIB}
