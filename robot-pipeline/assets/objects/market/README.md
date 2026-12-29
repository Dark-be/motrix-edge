# Stocked market fixture

Five horizontally aligned five-level shelf bays contain 50 independently simulated items from six textured product models. This is a local manipulation fixture, not a complete supermarket environment.

## Source

[Indoor Assets](http://gitlab.mp/baichuan.zheng1/indoor-assets), pinned commit `51e7c406baab5e00690e2f8b0c7cd9928456d6d6`:

-   `assets/indoor_scene/jiazi_shelf_33_01`: five-level shelf, approximately 0.8 × 0.32 × 1.8 m.
-   `assets/goods/drink_pepsi`, `drink_sprite`, `drink_wahaha`, `drink_tea_green`, `food_aoliao`, `food_lays_pack`.

Original MJCF, metadata, file paths and SHA-256 checksums are retained under [source](mjcf/market/resources/src/indoor_assets/source/). Meshes and textures are unchanged, with asset-name prefixes added to filenames to prevent collisions. Rights remain with the source owners; this internal snapshot does not grant redistribution rights. The source catalog includes many more shelf variants and 37 product types.

## Assembly

Run `python robot-pipeline/scripts/build_market_scene.py` from the repository root to regenerate [market.xml](mjcf/market/market.xml) without network access. Source MJCF defaults are expanded into each geom, names are prefixed, and shelf free joints are removed. Shelf fronts face the robot along world -X. Products are placed above actual collision support surfaces using source bounding boxes and a 2 mm settling gap.

Textures and visual meshes are separate from the original primitive collision decomposition. Collision geometry is hidden; robot/environment and product contacts remain enabled. The product masses/densities and simplified contacts are source defaults, not measured retail-product parameters. In particular, package collisions may differ from the full bag outline. The gripper and robot self-collision limitations remain as documented in the [robot asset notes](../../robots/rm_mobile/README.md).

## Layout

The Piper-style model bundle lives under [mjcf/market](mjcf/market/), with `market.xml` and `NOTICES` beside `resources/`. Source XML/metadata, meshes and textures are grouped under `resources/src/indoor_assets/`. Manifest local paths are relative to that source-package directory.

## Aisle layout

Five bays are centered at world Y = -1.68, -0.84, 0, 0.84, 1.68 m, all at X = +1.35 m. The row spans about 4.16 m; its front faces -X, leaving the robot-side aisle clear for travel along Y. Each level holds two items in a single front row. Drinks and Oreo cups are spaced 0.24 m apart near the bay center, leaving clearance from the uprights even with the default 5 cm placement jitter. The wider Lays packets remain 0.36 m apart to avoid overlapping each other. Bays 0–3 contain Pepsi, Sprite, Wahaha and green tea respectively; bay 4 separates Oreo cups and Lays packets by level. This reduces occlusion and makes product search depend on travel between bays. It does not add autonomous exploration or obstacle avoidance.

These positions are nominal slots in the reproducible asset. The default simulation adds a uniformly sampled horizontal offset within a 5 cm radius to each product when the world opens; height and orientation stay unchanged. The offset fits the shelf support and preserves spacing. Set `robot.simulation.scene_seed` in the robot profile or pass a seed to `robot.reset_scene` to reproduce a layout. Without a configured seed, each start and reset draws a new one.
