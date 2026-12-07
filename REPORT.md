# Off-road worlds — report

Six worlds for autonomous off-road navigation in Isaac Sim 6.2. Units are 1 unit = 1 m, Z-up.
See `README.md` for how to load them and add robots.

| | World | Height (m) | Slope p50 / p95 | Trees/ha | Canopy | Static obstacles | Dynamic bodies | Ground cover | FPS* |
|---|---|---|---|---|---|---|---|---|---|
| W1 | Dense Subtropical Forest - Wet, Overcast | -2.3 … 1.9 | 5° / 11° | 610 | 65 % | 2373 | 162 | 9,881 | not run |
| W2 | Open Woodland / Grassland - Dry Summer Afternoon | -1.0 … 2.2 | 4° / 8° | 26 | 32 % | 289 | 88 | 5,477 | not run |
| W3 | Rocky Mountain Foothills - Clear Morning | -1.8 … 2.2 | 5° / 12° | 124 | 41 % | 907 | 172 | 3,880 | not run |
| W4 | Mixed Forest Trail - Foggy, Low Light | -2.4 … 1.6 | 5° / 11° | 669 | 88 % | 1566 | 193 | 7,912 | not run |
| W5 | Dense Rocky Scrubland - Variable Cloud, Windy | -1.1 … 2.7 | 5° / 11° | 0 | 0 % | 1256 | 240 | 5,747 | not run |
| W6 | Subalpine Conifer Forest - Winter Snow, Frozen Ponds | -2.3 … 2.5 | 5° / 12° | 580 | 75 % | 1034 | 140 | 63 | not run |

\* Not yet re-measured after the water and density changes; run `tools/build_world.sh configs/<world>.yaml` without `--no-bench`. Measured with a 1280×720 RTX camera, an OS1-128 RTX LiDAR and physics running, flying along the routes for 60 s
on an RTX A4500. The hidden default viewport was disabled (see README).

## Collision setup (all worlds)
- **Terrain:** static triangle-mesh colliders, one per chunk, contact offset 0.02 m, rest offset 0. Each face gets
  the physics material of its dominant ground layer (mud, wet soil, soil, dry soil, sand, gravel, grass or rock).
- **Trees:** a static capsule around the trunk. Canopies and low branches are visual only.
- **Boulders, rocks over 0.6 m, outcrops:** static convex hulls; concave formations use convex decomposition.
- **Solid shrubs** (juniper, holly, yew, boxwood, acacia): a static shrunk convex hull.
- **Soft vegetation** (leafy shrubs, bamboo, tall grasses, ferns): no collision, so robots drive through.
- **Dynamic rigid bodies:** fallen logs (600 kg/m³), rocks under 0.6 m (2600 kg/m³), branches and small stones.
  All have convex-hull colliders, mass from volume × density, sleep thresholds set, and poses pre-settled with PhysX.
- **Not simulated:** stumps and root plates (static), and grass, litter and pebbles under 15 cm (PointInstancers).
- **Water:** open water is visual only, and faces under it use mud friction. W6 ice is a static triangle mesh with the ice material.
- **Physics scene:** TGS solver, GPU dynamics, CCD, 60 Hz. Friction combine mode is average.

## Known limitations
- Vegetation does not sway in the wind; the assets have no wind support.
- RTX LiDAR is not attenuated by fog.
- The asset library limits how exact the species can be, so some are stand-ins from the same genus or family:
  - Australian tree fern (*Cyathea*) stands in for *Alsophila*.
  - White pine stands in for limber pine.
  - Eastern red cedar stands in for Rocky Mountain juniper.
  - The *Acacia* asset is scaled up to represent sweet-thorn thickets.

## W1 — Dense Subtropical Forest - Wet, Overcast

**Plant community.** East-Asian subtropical moist evergreen forest (south China / southern Japan): broadleaf evergreen + windmill palm canopy, tree ferns and wild banana in moist ravines, bamboo clumps, fern-dominated understory (ferns are a dominant understory component in subtropical Chinese evergreen broadleaf forest).

**Dimensions.** 120 m × 120 m navigable area (0.25 m terrain grid, 460,800 triangles in 64 chunks). It is surrounded by a 40 m visual skirt plus a 400 m low-resolution horizon ring, and invisible collision walls sit at ±60 m.

**Terrain.** Height range -2.3 to 1.9 m. Slope: median 4.8°, 95th percentile 11.1°, max 35°.
Ground layers (share of area): forest_floor 75 %, mud 12 %, wet_grass 13 %, moss_bank 0 %. Wetness is 0.6.

**Asset counts.**

| Group | Count |
|---|---|
| Static Trees | 866 |
| Static Rocks | 32 |
| Static Logs | 18 |
| Static SoftVegetation | 1419 |
| Static Shrubs | 38 |
| Dynamic Logs | 5 |
| Dynamic Small | 157 |
| Ground cover (PointInstancers, no physics) | 9,881 |
| Decorative skirt trees (visual only) | 320 |
| Unique obstacle prototypes | 29 |
| Trees per ha / canopy cover | 609.7 / 64.7 % |

**Lighting.**
- HDRI sky: `kloofendal_overcast_puresky`, dome intensity 1100.
- Sun: intensity 500, 6800 K, angular size 4.0°, elevation 55.0°, azimuth 200.0°.
- RTX fog: start 15.0 m, end 350.0 m, density 0.18.

**Water.** 3 ponds (144 m² / 0.6 m deep, 93 m² / 0.8 m deep, 72 m² / 0.8 m deep) and 18 puddles; 428 m² in total. Open water has no collider; ponds are marked occupied in the nav map.

**Navigation.**
- Spawn: 10 m × 10 m pad at (-42, -40), yaw 40°.
- Goals: 6, all verified reachable for a 0.4 m-radius robot.
- Route lengths: 121 m, 100 m, 101 m, 65 m, 65 m, 68 m (straight-line distance: 118, 94, 94, 62, 58, 63 m).
- Dynamic bodies: 162 pre-settled with PhysX (mean drop 0.17 m, 0 removed).

## W2 — Open Woodland / Grassland - Dry Summer Afternoon

**Plant community.** Midwestern oak savanna / open oak woodland (10-30 % canopy, grass-dominated): black and scarlet oak groves, hawthorn / honey locust / aspen at grove edges, eastern red cedar encroaching, native prairie bunchgrasses (switchgrass, prairie dropseed); granite glacial erratics.

**Dimensions.** 120 m × 120 m navigable area (0.25 m terrain grid, 460,800 triangles in 64 chunks). It is surrounded by a 40 m visual skirt plus a 400 m low-resolution horizon ring, and invisible collision walls sit at ±60 m.

**Terrain.** Height range -1.0 to 2.2 m. Slope: median 3.7°, 95th percentile 8.2°, max 32°.
Ground layers (share of area): dry_soil 34 %, dry_grass 62 %, gravel 1 %, cracked 3 %. Wetness is 0.0.

**Asset counts.**

| Group | Count |
|---|---|
| Static Trees | 37 |
| Static Rocks | 77 |
| Static Logs | 5 |
| Static SoftVegetation | 143 |
| Static Shrubs | 27 |
| Dynamic Logs | 2 |
| Dynamic Small | 86 |
| Ground cover (PointInstancers, no physics) | 5,477 |
| Decorative skirt trees (visual only) | 160 |
| Unique obstacle prototypes | 26 |
| Trees per ha / canopy cover | 25.7 / 32.1 % |

**Lighting.**
- HDRI sky: `qwantani_afternoon_puresky`, dome intensity 1000.
- Sun: intensity 2000, 5200 K, angular size 0.53°, elevation 52.0°, azimuth 235.0°.
- RTX fog: start 60.0 m, end 900.0 m, density 0.08.

**Water.** 1 ponds (120 m² / 0.8 m deep) and 3 puddles; 144 m² in total. Open water has no collider; ponds are marked occupied in the nav map.

**Navigation.**
- Spawn: 10 m × 10 m pad at (-44, -43), yaw 45°.
- Goals: 6, all verified reachable for a 0.4 m-radius robot.
- Route lengths: 124 m, 106 m, 106 m, 68 m, 69 m, 70 m (straight-line distance: 122, 98, 98, 68, 66, 67 m).
- Dynamic bodies: 88 pre-settled with PhysX (mean drop 0.22 m, 0 removed).

## W3 — Rocky Mountain Foothills - Clear Morning

**Plant community.** Rocky Mountain foothill ponderosa pine - Douglas-fir woodland. Historical (fire-maintained) density ~120-210 trees/ha (>12.7 cm DBH), lower on dry rocky ground, trees in small even-aged groups (<0.5 ha); Rocky Mountain juniper / limber pine on rocky outcrops; bunchgrass understory; serviceberry shrubs.

**Dimensions.** 120 m × 120 m navigable area (0.25 m terrain grid, 460,800 triangles in 64 chunks). It is surrounded by a 40 m visual skirt plus a 400 m low-resolution horizon ring, and invisible collision walls sit at ±60 m.

**Terrain.** Height range -1.8 to 2.2 m. Slope: median 5.2°, 95th percentile 12.0°, max 39°.
Ground layers (share of area): compact_soil 59 %, grass 40 %, gravel 2 %, rock 0 %. Wetness is 0.0.

**Asset counts.**

| Group | Count |
|---|---|
| Static Trees | 173 |
| Static Rocks | 234 |
| Static Logs | 7 |
| Static Shrubs | 64 |
| Static SoftVegetation | 429 |
| Dynamic Rocks | 85 |
| Dynamic Logs | 4 |
| Dynamic Small | 83 |
| Ground cover (PointInstancers, no physics) | 3,880 |
| Decorative skirt trees (visual only) | 220 |
| Unique obstacle prototypes | 32 |
| Trees per ha / canopy cover | 124.3 / 41.2 % |

**Lighting.**
- HDRI sky: `syferfontein_18d_clear_puresky`, dome intensity 900.
- Sun: intensity 2000, 4300 K, angular size 0.53°, elevation 17.0°, azimuth 100.0°.
- RTX fog: start 50.0 m, end 800.0 m, density 0.1.

**Water.** 2 ponds (52 m² / 0.7 m deep, 44 m² / 0.7 m deep) and 5 puddles; 133 m² in total. Open water has no collider; ponds are marked occupied in the nav map.

**Navigation.**
- Spawn: 10 m × 10 m pad at (-40, -44), yaw 50°.
- Goals: 6, all verified reachable for a 0.4 m-radius robot.
- Route lengths: 126 m, 105 m, 108 m, 65 m, 69 m, 68 m (straight-line distance: 120, 96, 99, 62, 65, 66 m).
- Dynamic bodies: 172 pre-settled with PhysX (mean drop 0.13 m, 0 removed).

## W4 — Mixed Forest Trail - Foggy, Low Light

**Plant community.** north-eastern hemlock - northern hardwood forest (eastern hemlock with sugar/red maple, beech, yellow/grey birch, white pine emergent, aspen in gaps); hobblebush (Viburnum), Canada yew, serviceberry understory; wood-fern layer; abundant coarse woody debris and exposed roots. Closed canopy (~450 trees/ha + saplings).

**Dimensions.** 120 m × 120 m navigable area (0.25 m terrain grid, 460,800 triangles in 64 chunks). It is surrounded by a 40 m visual skirt plus a 400 m low-resolution horizon ring, and invisible collision walls sit at ±60 m.

**Terrain.** Height range -2.4 to 1.6 m. Slope: median 4.7°, 95th percentile 11.2°, max 40°.
Ground layers (share of area): forest_floor 84 %, grassy 3 %, gravel 0 %, mud 14 %. Wetness is 0.4.

**Asset counts.**

| Group | Count |
|---|---|
| Static Trees | 866 |
| Static Rocks | 30 |
| Static Logs | 29 |
| Static SoftVegetation | 588 |
| Static Shrubs | 53 |
| Dynamic Rocks | 1 |
| Dynamic Logs | 9 |
| Dynamic Small | 183 |
| Ground cover (PointInstancers, no physics) | 7,912 |
| Decorative skirt trees (visual only) | 320 |
| Unique obstacle prototypes | 23 |
| Trees per ha / canopy cover | 669.4 / 87.5 % |

**Lighting.**
- HDRI sky: `kloofendal_misty_morning_puresky`, dome intensity 650.
- Sun: intensity 250, 5200 K, angular size 6.0°, elevation 22.0°, azimuth 120.0°.
- RTX fog: start 2.0 m, end 80.0 m, density 0.9.

**Water.** 2 ponds (82 m² / 1.0 m deep, 110 m² / 0.8 m deep) and 20 puddles; 348 m² in total. Open water has no collider; ponds are marked occupied in the nav map.

**Navigation.**
- Spawn: 10 m × 10 m pad at (-44, -40), yaw 35°.
- Goals: 6, all verified reachable for a 0.4 m-radius robot.
- Route lengths: 124 m, 100 m, 99 m, 66 m, 68 m, 68 m (straight-line distance: 120, 93, 91, 65, 64, 64 m).
- Dynamic bodies: 193 pre-settled with PhysX (mean drop 0.16 m, 0 removed).

## W5 — Dense Rocky Scrubland - Variable Cloud, Windy

**Plant community.** South-African Karoo / Namaqualand rocky shrubland. Low (<60 cm) dwarf shrubs dominate in dense patches alternating with bare gravel; few tall shrubs; sweet-thorn (Vachellia karroo) thickets only along drainage lines; naturalised Agave americana; quiver-tree deadwood; granite boulders and outcrops (klipkoppe).

**Dimensions.** 120 m × 120 m navigable area (0.25 m terrain grid, 460,800 triangles in 64 chunks). It is surrounded by a 40 m visual skirt plus a 400 m low-resolution horizon ring, and invisible collision walls sit at ±60 m.

**Terrain.** Height range -1.1 to 2.7 m. Slope: median 5.0°, 95th percentile 10.9°, max 29°.
Ground layers (share of area): dry_soil 56 %, gravel 32 %, sand 12 %, rock 0 %. Wetness is 0.0.

**Asset counts.**

| Group | Count |
|---|---|
| Static Shrubs | 55 |
| Static Rocks | 271 |
| Static Logs | 14 |
| Static SoftVegetation | 916 |
| Dynamic Rocks | 108 |
| Dynamic Logs | 3 |
| Dynamic Small | 129 |
| Ground cover (PointInstancers, no physics) | 5,747 |
| Decorative skirt trees (visual only) | 120 |
| Unique obstacle prototypes | 28 |
| Trees per ha / canopy cover | 0.0 / 0.0 % |

**Lighting.**
- HDRI sky: `kloofendal_48d_partly_cloudy_puresky`, dome intensity 900.
- Sun: intensity 2000, 5600 K, angular size 0.53°, elevation 48.0°, azimuth 300.0°.
- RTX fog: start 60.0 m, end 900.0 m, density 0.1.
- Moving cloud shadows: 45 % coverage at 9.0 m/s, heading 35.0°. The loop repeats every 44.4 s, and sun intensity flickers ±15 % while the timeline plays.

**Water.** 1 ponds (109 m² / 0.5 m deep) and 2 puddles; 121 m² in total. Open water has no collider; ponds are marked occupied in the nav map.

**Navigation.**
- Spawn: 10 m × 10 m pad at (-42, -42), yaw 45°.
- Goals: 6, all verified reachable for a 0.4 m-radius robot.
- Route lengths: 124 m, 103 m, 104 m, 66 m, 67 m, 72 m (straight-line distance: 120, 96, 96, 65, 62, 64 m).
- Dynamic bodies: 240 pre-settled with PhysX (mean drop 0.14 m, 0 removed).

## W6 — Subalpine Conifer Forest - Winter Snow, Frozen Ponds

**Plant community.** Rocky Mountain subalpine spruce-fir forest in winter (Engelmann spruce ~70 % of the overstory, subalpine fir dominating the understory, lodgepole/limber pine on drier ground; common juniper shrubs). Mature stands ~400-550 trees/ha (SDI ~224 at ~25 cm QMD). Stand-ins from the asset library: Eastern hemlock (narrow-crowned spruce stand-in), Douglas-fir (subalpine fir stand-in), white pine (limber/lodgepole stand-in). Ground under 0.3-1 m of snow: no herbs or grass visible; deadfall, stumps and boulders poke through.

**Dimensions.** 120 m × 120 m navigable area (0.25 m terrain grid, 460,800 triangles in 64 chunks). It is surrounded by a 40 m visual skirt plus a 400 m low-resolution horizon ring, and invisible collision walls sit at ±60 m.

**Terrain.** Height range -2.3 to 2.5 m. Slope: median 4.9°, 95th percentile 11.5°, max 33°.
Ground layers (share of area): fresh_snow 70 %, wind_snow 19 %, dirty_snow 5 %, rock_snow 6 %. Wetness is 0.0.

**Asset counts.**

| Group | Count |
|---|---|
| Static Trees | 809 |
| Static Rocks | 82 |
| Static Logs | 18 |
| Static Shrubs | 125 |
| Dynamic Logs | 13 |
| Dynamic Small | 127 |
| Ground cover (PointInstancers, no physics) | 63 |
| Decorative skirt trees (visual only) | 320 |
| Unique obstacle prototypes | 16 |
| Trees per ha / canopy cover | 579.9 / 75.0 % |

**Lighting.**
- HDRI sky: `snow_field_puresky`, dome intensity 700.
- Sun: intensity 700, 6200 K, angular size 3.0°, elevation 20.0°, azimuth 160.0°.
- RTX fog: start 25.0 m, end 400.0 m, density 0.3.

**Water.** 3 frozen ponds (186 m² / 0.7 m deep, 164 m² / 0.9 m deep, 143 m² / 0.8 m deep) and 10 puddles; 569 m² in total. Ice sheets collide, with ice friction (μ 0.10 / 0.07).

**Navigation.**
- Spawn: 10 m × 10 m pad at (-42, -42), yaw 45°.
- Goals: 6, all verified reachable for a 0.4 m-radius robot.
- Route lengths: 121 m, 102 m, 103 m, 64 m, 65 m, 66 m (straight-line distance: 120, 95, 96, 64, 62, 64 m).
- Dynamic bodies: 140 pre-settled with PhysX (mean drop 0.20 m, 0 removed).
