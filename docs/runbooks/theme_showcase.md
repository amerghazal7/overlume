# Theme showcase — palette-iteration harness (2026-09-16)

A fast, repeatable single-frame capture that exercises the **whole** theme
palette at once, for judging "which candidate theme looks best" by eye. Built
for the ref-2 palette-iteration loop: edit a theme YAML, re-run, look at the
PNG — no rebuild of the renderer itself needed (YAML is read at runtime), no
golden comparison to keep in sync (this test never asserts pixel content, it
only reports — same convention as `EnvSourceCapture.*` in
`test_environment_stream.cpp`).

Opt-in and env-gated, same shape as every other manual capture in this repo:
never runs under a plain `ctest`/`ci_visual_mode.sh` invocation, never needs
network or a token.

## Re-render command

From the repo root, after building `test_theme_showcase` once
(`cmake --build overlume/build --target test_theme_showcase`):

```bash
cd overlume/build

# A shipped theme (assets/themes/*.yaml) -- OVERLUME_SHOWCASE_THEME_DIR defaults
# to the shipped dir, so it can be omitted here:
OVERLUME_SHOWCASE=1 OVERLUME_SHOWCASE_THEME=dark_adas \
OVERLUME_SHOWCASE_OUT=/tmp/showcase_dark_adas.png \
    ./test_theme_showcase --gtest_filter='ThemeShowcase.Capture'

# A future candidate variant, kept in a scratch directory of your own
# (there is no assets/theme_variants/ in the repo right now -- the ref-2
# candidates that lived there were promoted into assets/themes/ on
# 2026-09-16 and the directory was deleted so the promoted content
# couldn't silently drift from a leftover copy). OVERLUME_SHOWCASE_THEME_DIR
# still works for this the same way -- point it at wherever you keep the
# next round of candidate YAMLs:
OVERLUME_SHOWCASE=1 OVERLUME_SHOWCASE_THEME=my_candidate \
OVERLUME_SHOWCASE_THEME_DIR=/path/to/your/candidate/dir \
OVERLUME_SHOWCASE_OUT=/tmp/showcase_my_candidate.png \
    ./test_theme_showcase --gtest_filter='ThemeShowcase.Capture'
```

Iterating on a candidate: edit the variant's YAML in place, re-run the same
command (no rebuild) — `theme.cpp`'s loader reads it fresh every run. stderr
logs `mean_luminance`/`non_background_fraction` for the render as a sanity
check that the capture actually produced content.

Env contract (also documented in the test file's own header comment):

| Var | Meaning | Default |
|---|---|---|
| `OVERLUME_SHOWCASE` | `1` enables the capture; unset -> `GTEST_SKIP()` | unset |
| `OVERLUME_SHOWCASE_THEME` | theme name (yaml stem) to load | `dark_adas` |
| `OVERLUME_SHOWCASE_THEME_DIR` | directory to load `<theme>.yaml` from | shipped `assets/themes/` |
| `OVERLUME_SHOWCASE_OUT` | output PNG path | `/tmp/theme_showcase_<theme>.png` |

## What the scene contains

One 1280×960 frame, elevated 3/4 chase-cam pose (behind/above the ego,
looking forward-and-across along the road toward the buildings ahead —
echoing the light-theme reference image's own framing — a vendor capture not
redistributed with this repository), containing:

- **Baked environment buildings** — `tests/fixtures/environment_test_town_0`,
  the same fixture every other environment test in this suite uses.
- **Road** — surface polygon, left/right lane boundaries, centerline,
  a crosswalk, and both road edges, hand-built the same way
  `test_map_elements.cpp` builds individual `MapElement`s (no existing helper
  assembles a whole cross-section at once).
- **Ego** — the shipped clay-box fallback (`palette.ego`); no dedicated ego
  glTF ships in this repo, so this IS the real default appearance, not a
  test-only stand-in.
- **TrackedObjects** — one of every class (`CAR`/`TRUCK_VAN`/`BUS`/
  `PEDESTRIAN`/`CYCLIST`/`UNKNOWN`), reused verbatim from `golden.hpp`'s
  `make_mixed_class_objects()`, translated into this scene's frame. One
  `CRITICAL`-severity `AlertPolygon` (hand-built — no existing helper
  produces that severity) straddles the `CAR`, so the hazard/coral accent
  appears.
- **All three ribbon roles** (`BEHAVIOR`/`GLOBAL`/`LOCAL`) — hand-built,
  NOT `golden.hpp`'s `make_three_role_ribbons()` (round-2 gate finding,
  blocking): that helper stacks all three roles into one shared corridor
  with the ego sitting exactly on it, so the ego-proximity clip
  (`polyline.cpp`'s `compute_polyline_clip()`, which runs per-ribbon)
  collapsed BEHAVIOR — the shortest, narrowest role — down to a stub
  sitting entirely under the ego's own clay box, 0 visible pixels.
  This test instead lays the three roles out as separate lateral lanes,
  each starting just behind the ego and running well past it, so every
  role keeps a long, unoccluded run to judge.
- **The ground grid** — reused verbatim from `make_two_layer_grids()` (two
  OGM layers, dynamic + gradient).

Every reused helper's own coordinates are defined relative to a local
`(0,0,0)` origin; this test translates all of them by one shared offset so
they land together with the (un-movable, already baked-in-map-frame)
buildings in a single frame — see the test file's own `kSceneOrigin` comment.

## The ref-2 candidates: promoted 2026-09-16

The `light_ref2`/`dark_ref2` candidates this harness was built to judge are
no longer candidates — the user approved both by eye and they are now the
shipped `assets/themes/light_clay.yaml` and `dark_adas.yaml` themselves
(this pass also re-shot every golden the re-palette legitimately changed and
fixed the handful of theme-test guards it tripped; see the promotion
commit). `assets/theme_variants/` was deleted with the promotion — the
showcase now renders the shipped themes directly (the `OVERLUME_SHOWCASE_THEME_DIR`
example above still applies to whatever directory holds the *next* round of
candidates).

One decision from that round is worth restating since it's easy to miss by
reading the YAML alone: an earlier revision of this same re-palette made
BOTH hero ribbons azure, on the reading that "same vibes" meant one shared
accent across light/dark. The user looked at it rendered and decided
otherwise — `dark_adas.yaml` keeps its green hero
(`palette.ribbon_core`/`ribbon_glow` = `[0.12, 0.55, 0.42]`,
`hud.accent_color` tracks it), `light_clay.yaml` keeps its blue. Don't
unify these two without seeing that decision again.

## Light-ground fills: `objects.opacity` and `alerts.opacity`

A translucent fill blends toward whatever is under it, and a light ground
both dominates the blend and sits on the tone mapper's compressed shoulder,
so the same opacity reads far weaker on `light_clay` than on `dark_adas`.
The 2026-12 light refresh measured this on a top-down swatch board (each
fill's Oklab distance from its ground) and compensates per theme:
`objects.opacity` is 0.25 on `dark_adas` and 0.45 on `light_clay`, and the
alert fills, once fixed at 0.18/0.35/0.45 in code, are now the theme token

```yaml
alerts: { opacity: [0.5, 0.7, 0.75] }  # info, warning, critical
```

(absent = the dark defaults `[0.18, 0.35, 0.45]`; values clamp to 0..1, a
non-finite entry keeps its default; blended across theme transitions).
Tints alone cannot do it: with the old alert alphas even gamut-edge tints
left light_clay's warning fill at an Oklab distance of 0.04 from the ground.

## Named gap: object_tint judging at reduced opacity

`objects.opacity` below 1.0 (VM-078) means every `TrackedObject` renders at
that strength against its background, so the six per-class `object_tints`
are diluted the same way in this capture. A sentinel render (each tint set
to a pure primary) confirms hue carries through the render path correctly;
the dilution is a real, expected side effect of the shipped opacity value,
not a bug in this harness. If a future palette review needs to judge
`object_tints` at full strength, capture a second frame with
`OVERLUME_SHOWCASE_THEME_DIR` pointed at a scratch copy of the candidate theme
with `objects.opacity` set to `1.0` — do **not** change the shipped/
candidate YAML's own opacity value for this.

## Named gap: vegetation

ref-2 shows mint-green park/vegetation patches. There is **no** `vegetation`
palette token in the schema, and none was added in this pass — a token needs
a rendering consumer (park polygons), and it isn't clear the map data this
codebase renders from has that geometry at all. Out of scope here; recorded
so it isn't silently missing from the palette conversation.

## OGM colour ramps (`ogm:` block)

Each OGM layer is coloured from its own ramp, keyed by layer:
`dynamic` (profile role `dynamic_ogm`) and `geometric` (role
`gradient_ogm`, e.g. the robot's `/perception/geometric_costmap`).

```yaml
ogm:
  dynamic:
    ramp:
      - { value: 1,   color: [0.05, 0.30, 0.08], alpha: 0.35 }
      - { value: 100, color: [0.10, 0.45, 0.15], alpha: 1.0 }
  geometric:
    ramp:
      - { value: 1,   color: [0.718, 0.431, 0.120], alpha: 0.35 }
      - { value: 100, color: [1.000, 0.567, 0.073], alpha: 1.0 }
```

- `value` is the decoded cell value, 1–100 (OccupancyGrid 0–100; for
  `encoding: costmap` rows it is `cost × 100 / 254`, so lethal 254 → 100).
  Stops may be listed in any order; values are clamped to 0–100.
- Colour and alpha (optional, default 1.0) interpolate linearly between
  stops. Cells below the first stop or above the last are transparent, so a
  ramp starting at `value: 50` hides low costs. Free (0) and unknown cells
  are always transparent.
- Colours are linear RGB like every other palette entry — "dark" in linear
  terms is much lower than it looks (0.1 already reads as a dark tone).
- `smoothing` (bool, default `true`) reconstructs the grid with a cubic B-spline in the
  material, so a coarse grid reads as a continuous surface instead of hard squares; a single
  occupied cell stays fully visible. `smoothing: false` restores the nearest-cell look exactly.
  The token sits next to the layers: `ogm: { smoothing: false, dynamic: ... }`.
  The soft threshold that keeps lone cells visible also dilates occupied areas by about a
  quarter cell: a block's border is fully opaque at its true edge and fades out over the next
  half cell, a single free cell inside an occupied area is filled in, and a one-cell-wide free
  corridor renders about 78% opaque. This is conservative for obstacles; on very coarse grids
  where free gaps matter, set `smoothing: false`. The grid quad still spans exactly the grid
  extent, so occupied border cells end in a straight cut as with nearest sampling.
- A theme without the block gets the pre-ramp look: ground → `alert.warning`.
- Pick ramps that contrast with the theme's ground: lighter than the ground
  on `dark_adas`, darker on `light_clay`, and at least 0.25 Oklab away from it
  (`ThemeOgmRamp.RampsContrastWithTheirThemeGround` enforces this for the
  shipped themes). Dynamic is green in both shipped themes — a mid green on
  `dark_adas`, a deep green on `light_clay` — because one identical dark green
  cannot contrast with both grounds. Geometric is amber in both for the same
  reason (it rendered near-white on `dark_adas` before 2026-12).

## Terrain heightfield (`height_grid:` block)

Colours the `height_grid` terrain (profile adapter `height_grid`, e.g. the
offroad stack's `/debug_ogm_2`) by height above the nominal ground under the
ego. All keys are optional; a theme without the block gets a two-stop ramp,
`palette.ground` at 0.0 m to `alert.warning` at 2.5 m.

```yaml
height_grid:
  ramp:
    - { height_m: -1.0, color: [0.02, 0.10, 0.40] }    # dips
    - { height_m:  0.0, color: [0.055, 0.055, 0.078] } # = palette.ground
    - { height_m:  0.5, color: [0.06, 0.22, 0.05] }
    - { height_m:  1.5, color: [0.55, 0.20, 0.02] }
    - { height_m:  2.5, color: [0.35, 0.04, 0.02] }
  unknown_color: [0.055, 0.055, 0.078]  # default palette.ground
  roughness: 0.9
  ground_bias_m: -0.05
```

| Key | Default | Meaning |
|---|---|---|
| `ramp` | ground at 0.0 m → `alert.warning` at 2.5 m | Colour by height (m); linear between stops, clamped outside them, stops sorted by height. |
| `unknown_color` | `palette.ground` | Cells the producer has no height for, drawn flat at ground level. |
| `roughness` | 0.9 | Lit-material roughness of the terrain. |
| `ground_bias_m` | −0.05 | Added to every vertex; keeps flat terrain just under the cost grids (+0.010 / +0.015 m) so height noise does not speckle through them. |

- Colours are linear RGB. Pale stops wash out once lit and sRGB-encoded:
  the first shipped ramps (0.55–0.95) were indistinguishable on
  `light_clay`, so both shipped themes now step through saturated hues
  (blue → ground → green → orange → red-brown) at the heights above.
- Keep the 0.0 m stop equal to `palette.ground`: inside its footprint the
  terrain replaces the clay ground, and a matching colour keeps the seam
  invisible.
- Cross-fades blend the stops pairwise when both themes have the same number
  of stops; otherwise the ramp switches at the midpoint.

