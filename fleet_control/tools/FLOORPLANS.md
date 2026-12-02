# Floorplans in Fleet Control

Fleet Server reads a display catalog next to its Map Registry. The operations
page uses the existing building and floor selectors. Open **평면도 · 원본 SLAM 조회**
to switch between display and linked SLAM images. The visitor page defaults to
the floorplan of its selected floor. Existing Registry previews, live-map
controls, destination checks, and mapping SAVE routes remain independent.

## Offline import

1. Copy the Map Registry database and its bundle store to an offline fixture.
   Use SQLite backup for a live database so committed WAL data is included.
2. For an architectural PDF with vector content, review the page and the
   physical drawing bounds. Extract via Poppler and ImageMagick.
   `python3 fleet_control/tools/extract_floorplan.py DOCUMENT.pdf PAGE OUTPUT --crop X Y WIDTH HEIGHT`
   emits the original drawing vectors as SVG and a browser PNG. The crop uses
   PDF points from the upper left. Review optional color, black-markup, and
   annotation-mask filters against the source before use. This extractor drops
   PDF raster objects and is intended for vector plans.
3. Put a reviewed `catalog.json` beside the PNGs named `<floor_id>.png`.
   Run `PYTHONPATH=fleet_control/server python3 fleet_control/tools/register_floorplans.py OFFLINE_DATA catalog.json`.
   The tool checks linked Map Registry bundle integrity and registers missing
   floor records through the Registry before installing display assets and the
   catalog. Imports target an offline copy. Back up an existing display catalog
   before replacement.
4. Use existing operator credentials for the dashboard. Use an existing
   visitor-link token for the guide page. Set visitor display access only for
   floors approved for that audience. Keep any private catalog outside static
   web assets and Git history.

## Catalog schema 1

```json
{
  "schema_version": 1,
  "floors": {
    "synthetic_f1": {
      "new_floor": {"building_id": "synthetic", "level_name": "1F"},
      "image_sha256": "<sha256 of synthetic_f1.png>",
      "visitor_visible": true,
      "visitor_slam_visible": false,
      "rooms": ["Demo room A"],
      "slam_versions": [],
      "alignment": null
    }
  }
}
```

Use an existing facility and building, or supply `new_buildings` with
`building_id`, `facility_id` and `name`. For an existing floor omit
`new_floor`. `slam_versions` lists exact Registry versions. An explicit
link can associate a room-level scan with its building floor for display.
For a SLAM-only display floor omit `image_sha256` and set
`slam_display_version` to a linked version. Visitor access is opt-in and
SLAM preview access for visitors requires a second opt-in. The optional
`source` object can record asset provenance for local review.

A reviewed alignment binds a display PNG and exact immutable Registry bundle.
Supply `reviewed: true`, `image_sha256`, `map_version_id`, `bundle_sha256`,
`max_error_m`, and `points` containing `{"map":[x,y],"pixel":[u,v]}`.
Use at least three non-collinear fit points and a final independent check
point. The fit reports pixel scale, rotation, RMS and maximum error in metres,
and check error. Its matrix maps ROS metres (+Y up) to pixels (+Y down).
Registry metadata retains the occupancy resolution, origin and yaw. A changed
display image or bundle requires a new alignment review. Operator overlays
require matching map version, confirmed localization and fresh pose. A path
also needs a matching version and frame from its producer. The display
transform is used only for rendering.

Track these stages independently: a valid floorplan asset, a Registry SLAM
version, reviewed alignment, localization verification, and a real navigation
trial. Use the existing Registry and robot evidence for the last two, and
the existing guide destination and goal-check gates for selectable goals.
The floorplan contains no occupancy or route authority. A room label is a
historical drawing annotation. RMF can use a separately reviewed Traffic
Editor drawing and navigation graph through the existing adapter and coordinate
transform, with its own binding and acceptance checks.

## Validation

`python3 -m unittest discover -s fleet_control/tests -p test_floorplans.py`
creates a synthetic catalog and SLAM bundle without school data. It tests a
nonzero ROS map origin and yaw, rotated pixel alignment and independent
residual rejection, PNG and bundle integrity, operator and visitor permissions,
and rejection of requests for absent destinations. It uses loopback HTTP.

## Open-RMF and onboard navigation

The existing laptop Dispatcher, Traffic Schedule and Fleet Adapter use the
Mission Manager API. The Robot Agent forwards admitted goals to onboard Nav2.
The adapter publishes robot state, level, pose and battery and follows
Mission Manager terminal outcomes. Its sample graph and coordinate transform
are in `fleet_control/rmf_adapter/config/fleet.json`.
[Open-RMF Traffic Editor](https://github.com/open-rmf/rmf_traffic_editor)
can export a graph from a separately reviewed drawing. The display catalog
contains no RMF graph or lane approval.

The integration sequence is load the exact Registry map, start Map Server
and AMCL onboard, wait for the operator's initial pose, confirm localization
and the AMCL `map→odom` transform, activate Nav2, then evaluate new missions.
A robot awaiting its initial pose should be idle. RMF bids and movement must
be tied to the approved graph's building, floor and map version. Both RMF
and the dashboard use the current Fleet lease. The public baseline's
legacy RMF MissionClient omits the required `lease_epoch` field and must
use the compatible runner and client together before operational use.
Do not infer task completion from a navigation or API acceptance response.
Test accepted, succeeded, failed, canceled, and disconnected outcomes.

Visitor tokens only access their own requests. The existing guide service
dispatches through the Mission Manager under the enabled operator's lease
after map, localization and goal checks. Admin provisions visitor links.
With the service open, individual requests may auto-dispatch under that
lease. Keep it closed when active per-request review is required. No
cross-floor transit or elevator control is defined here.

## Offline occupancy feasibility

Poppler can preserve architectural PDF vectors, and a reviewed walls-only
raster can be encoded as PGM with a Nav2 YAML. A drawing background, a door
symbol, and an unobserved region provide no evidence for a free cell. Use
trinary mode and check the decoded grid. With `negate: 0`, `free_thresh:
0.19` retains gray 205 as unknown because its occupancy probability is
`50 / 255`. This also avoids Map Saver defaults that can decode gray 205
as free. Keep a drawing-derived draft isolated and UNVERIFIED until it has
independent metric control points and successful localization and navigation
validation. [Nav2 Humble map decoding](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/src/map_io.cpp)

Field navigation clients should distinguish the current loaded map's
`navigation.localized`, its verification, and
`state.nav2.action_server_ready`. Check readiness before requesting motion
and retain the Agent and Mission Manager checks. A client-side check is
subject to a map-switch race. Bind the intended Registry version at mission
admission if the integration supports changing maps while commands may
arrive. This branch does not register any new navigable areas.

### Regression results

- Synthetic floorplan tests (2), Registry tests (44 with the existing
  map-identity comparison module on the test path), visitor guide tests (7),
  Safety Context synchronization tests (5), and the web map UI suite passed.
- Web mapping session tests ran 26 cases (19 passed and 7 environment-dependent
  skips). Map area tests ran 5 cases (4 passed and 1 skipped). The unchanged
  mapping panel assertion still expects a command list without RECONCILE.
- The baseline RMF runner policy harness passed 33 mock checks. Separate
  compatible-candidate tests covered mock arrival and both RMF and web
  cancellation, along with visitor admission and outcome tests. Operational
  installation and real robot movement were outside this run.

## 3D display layer

A floor may set `"model3d": {"sha256":"<hex SHA-256>", "visitor_visible":true}`
in the display catalog. Put `<floor_id>.3d.json` next to the catalog.
Visitor access also requires the parent floor's visibility and a valid visitor
session. The existing floor selector and display menu open the model. The
dashboard and visitor use the same renderer. Only floors with validated
assets offer the 3D choice.

Scene format, with synthetic numbers:

```json
{
  "label": "Sample corridor",
  "basis": "synthetic",
  "height_m": 2.6,
  "floor": [0, 0, 3, 7],
  "walls": [[0, 0, 0, 7], [3, 0, 3, 7]]
}
```

Coordinates are local X/Z in metres with Y up. Wall entries are X/Z endpoint
pairs. The floor array bounds the display patch. Basis can be `drawing`,
`slam`, or `synthetic`. The renderer uses simple walls with schematic
height and thickness. Unobserved geometry stays out of the model. This format
has no occupancy, transform attestation, navigation authority or target
coordinates. 3D pose/path overlays require reviewed alignment and are
currently unavailable. The 2D overlay uses the existing alignment contract.

Three.js (MIT, pinned at 0.183.2) is served from the Fleet origin and loaded
only when 3D is selected. No remote viewer runtime is needed. To regenerate
the vendored ESM build from the repository root:

```sh
deps=$(mktemp -d)
npm install --prefix "$deps" --ignore-scripts --no-audit --no-fund three@0.183.2 esbuild@0.27.3
NODE_PATH="$deps/node_modules" "$deps/node_modules/.bin/esbuild" fleet_control/tools/three-display-entry.mjs \
  --bundle --minify --format=esm --legal-comments=eof \
  --outfile=fleet_control/server/fleet_server/static/vendor/three-display.js
```

A deployment that serves visitor assets from an explicit allowlist needs the
same-origin `floorplan-3d.js` and `vendor/three-display.js` static resources.
Keep school drawings, panoramas and their derived assets out of commits until
the rights holder's approval is established.

## Campus overview

Place `campus.json` next to the existing Floorplan Catalog. The dashboard
and visitor page open the same SVG overview. Select a marker or directory
entry, then use the indoor-view button where the currently accessible floor
catalog contains the linked building. The selected floor uses the existing
2D, 3D, and SLAM controls. Campus selection uses read-only requests.

See [campus-example.json](campus-example.json) for synthetic data. `point`
is a normalized SVG position in `[0,1]` with the origin at the top left.
The optional `label_offset` is a normalized callout offset for nearby markers.
`building_id` and optional `entry_floor_id` reference existing Registry IDs.
Entries with no matching accessible floors stay in the campus overview.

A locally authorized PNG can be placed at `campus.png`. Add an
`illustration` object with its SHA-256 and an `image_point` per applicable
marker. The illustration view uses those image-specific positions.
Set `illustration.visitor_visible` only for an approved visitor audience.
The API serves the image on the same origin using existing role and session
checks. Keep school images and data requiring permission outside Git and
the static asset tree. Illustrated perspectives and campus coordinates
never become ROS map coordinates.

## Integrated display scenes

The enclosing catalog stays at version 1. An optional `complex` object lists a
`buildings` dictionary keyed by Registry building ID, a `connections` array,
and a display datum. A building can provide its name, short code, color,
`connection_floor_id`, and a display-only `campus_pose` with
`offset_x_m`, `offset_z_m`, and `yaw_deg`. A connection uses
`from_building`, `from_floor`, `from_local`, `to_building`, `to_floor`,
`to_local`, `label`, and `elevation_z_m`. The endpoints are local X/Z pairs
in display metres. Optional width and height describe the rendering.

The per-floor scene accepts the original five fields and the optional version
2 geometry illustrated in [spatial-example.json](spatial-example.json).
Outline vertices use X/Z pairs, corridors and room rectangles use
`[x0,z0,x1,z1]`, and doors use `[x0,z0,x1,z1,kind]` with an optional text
label. Vertical position comes from `elevation_z_m`. `floor_to_floor_m`
describes the assumed vertical spacing.

With Pillow and a Noto Sans CJK font installed, generate PNG/JSON/catalog files
in a new local directory. The generator extracts display wall outlines and
door gaps from the reviewed input and computes asset hashes.

```bash
export PYTHONPATH=fleet_control/server
python3 fleet_control/tools/build_spatial_models.py fleet_control/tools/spatial-example.json /tmp/floor-demo-assets
```

Create a facility with ID `demo` in an isolated Map Registry, then pass the
generated catalog to `register_floorplans.py`. Its existing importer resolves
or creates the buildings and floors, checks asset hashes, and retains optional
complex metadata. Keep school-specific source specifications and output in a
local data directory.

The extra read-only endpoints are
`/api/v1/map-registry/floorplans/building/{building_id}/model3d` and
`/api/v1/map-registry/floorplans/complex/model3d`. The existing visitor link
uses the matching `/api/v1/visitor/floorplans/` paths. A visitor needs both
the floor and its 3D model to be visible. Aggregated responses omit private
floors and bridges touching those floors. A corrupt model is unavailable and
cannot contribute a bridge endpoint. Review any PNG independently as it can
contain visible text from its drawing.

3D camera and scene coordinates are display-only. The 2D pose/path overlay
continues to require the existing reviewed alignment and matching map version
and frame. The new renderer does not draw live robot markers. Connections
have no effect on RMF lanes, destinations, occupancy grids, or mission rights.
