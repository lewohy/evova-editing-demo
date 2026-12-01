# EVOVA Editing Demo — Agent Guide

The demo has two scenes. Each one shows that a collider generated from a raw 3DGS `.ply` is wrong
(phantom hits from floaters, pass-through from holes), and that after cleaning the `.ply` in EVOVA and regenerating the collider,
the same motion meets the object's surface. Before and After differ only in the input `.ply`.

- Drive scene: on a scripted two-lane road, a vehicle drives in the left lane past a 3DGS car parked in the right lane.
  The background is visual only. When `data/drive/road.usdz` exists (made in another tool, a Three.js USDZ export),
  Reset references it (`evova_sim/background.py`, placed by `drive_scene.BACKGROUND`): it turns the file's Y-up,
  Z-forward axes to the scene's Z-up, X-forward axes, puts the file's road top at height 0, and fixes the export in the
  scene without changing the file (material bindings that point outside the referenced `/Root`, flat colors kept only
  in `displayColor`, and the sky hemisphere casting shadows over everything). A new export saved under the same name is
  picked up by the next Reset.
  Without the file, Reset builds a road in code (`evova_sim/road.py`: asphalt, curbs, brick sidewalks, plain ground,
  street lamps) from Isaac Sim asset-server materials, so that needs the network. Both use the same lights, a plain
  sky dome and a weak sun: a strong distant light washes out the ground textures, so the scene has no default light.
  The raw car has floaters that reach into the left lane, so its collider stops the vehicle; with the edited collider the
  vehicle passes and brakes a few meters after the car (`drive_scene.DRIVE_PASS_END_M`). To keep the run short, the
  vehicle starts already moving at 50 km/h and speeds up to the panel speed (80 km/h) in a fixed gear
  (`vehicle_drive.DRIVE_GEAR`): the automatic gearbox starts in first gear and takes 2 s per shift.
  Isaac Sim applies `timeline.stop()` on the next update and then restores the stage values from before Play, so the
  start state (position, velocity, gear) is written after that update.
- Robot scene: in a warehouse, a Franka arm sorts a pile of 3DGS objects into bins (glass, can, plastic, textile), glass first.
  The warehouse is `data/robot/factory.usdz`, another Three.js USDZ export referenced the same way as the drive scene's
  road (`robot_scene.BACKGROUND`). The robot, the bins and the pile stand on a workbench (`robot_scene.build_table`) beside
  the end of the roller conveyor that leaves the main conveyor's end at 90 degrees (the conveyor end touches the
  bench's side), turned so the scene's cameras look into the building. The bench top is at height 0, where the collision plane is, so the robot scene's
  values stay the same and only the factory is lowered by the bench height (`TABLE_HEIGHT_M`).
  Sunlight passes through the factory roof and draws the trusses as stripes on the floor, so meshes higher than 4 m
  (roof, trusses, ceiling lamps) cast no shadows. With the background the scene's gray floor is hidden
  (the ground plane still collides); without the file the scene shows the gray floor as before, with no bench.
  The bins are the KLT asset scaled 1.7x in width and length so a boot and a glove fit side by side, and their mesh
  collides as is (the asset approximates it by its bounding box, which made the hand stop on the rim). The robot
  puts each object so the middle of its footprint lands on a spot in the bin, turning it so it fits inside the walls.
  Glass is fragile, so it needs a correct collider. Each object is its own 3DGS with its own collider. `Sort` finds a grasp
  on each object's collider of the shown variant (`evova_sim/grasp.py`), so a wrong raw collider gives a wrong grasp.
  It grips the whole cross-section near the top when it fits between the fingers, and otherwise a part of it that the
  open fingers and the hand can reach without touching anything else.
  It lowers the open gripper there, grasps the object, and puts it in its bin. The finger width where the fingers stop is
  compared with where they should stop on the real object, the same object's edited 3DGS surface (read from its `.ply`).
  With raw colliders, floaters above an object make the robot grasp them instead (nothing to lift), floaters on its sides
  make the grip too loose so it slips and falls (glass breaks), and missing see-through glass lets the fingers close past
  the surface (glass breaks). With edited colliders every object reaches its bin. The grasp search and the motion have no
  randomness, so the same 3DGS and colliders give the same result every run. Each object (3DGS and collider) is a
  kinematic body that follows the hand while held.
  A pile is a folder of `.ply` files, one per object, all in the same coordinates, with a `pile.json` that gives each object's
  label, category, whether it is fragile, and optional per-object collider settings (format in
  `evova_sim/sample_splat.py`; Build and the grasp check use them instead of the scene's defaults).
  Until a captured pile exists, `evova_sim/sample_splat.py` (panel: Sample row) writes a raw/edited sample pile:
  glass bottles and a jar built as solids of revolution, and cans and a plastic bottle from Isaac Sim's YCB assets,
  with one raw flaw per object. The hand is about 20 cm long along the finger direction, so the sample keeps tall objects
  out of the space the hand and forearm sweep for their neighbors.
  `evova_sim/capture_pile.py` (panel: Sample row) makes `captured_pile` from objects captured one at a time
  (`Footwear_02.ply`, `Glove_02_winter.ply`, `tea.ply` in `data/robot/edited/`). Each capture has its own units and axes,
  so it stands each object up, scales its longest side to the real length, places it in the pile, and rotates the
  gaussians' orientation and spherical harmonics with it. These captures are clean, so they are the edited
  variant. Raw is the same originals with noise added in EVOVA, saved under the same names in `data/robot/raw/`;
  the placement always comes from the clean original, so raw lands exactly on edited. Without them raw is a copy.
  At real size the boot (28 cm) and the lying glove are wider than the gripper opens (7.6 cm), so the grasp search
  takes a part of them (a strip near the boot's collar, an edge of the glove). The alpha collider bridges concave spots
  between sparse points, so with the scene's alpha it is over 1 cm too thick on the boot's thin collar, and the
  see-through tea bottle has almost no gaussians above the default opacity. Their `pile.json` entries therefore set
  their own collider settings (`"collider": {"alpha_m": ...}` or `{"opacity_min": ...}`); with them all three reach
  their bins on edited.
  Some `.ply` files store opacity as a 0 to 1 `opacity_linear` instead of a logit `opacity`; `splat_target` converts it.
  Build makes a pile's colliders one after another, each starting an interval after the previous one (panel slider,
  0.5 to 1 s) so several grow at once; each finished collider gets a band of light that sweeps up its wires once.
  Shift+Build moves the camera to a view of the whole pile from a side the objects do not block
  (`robot_scene.object_view`), then slowly orbits it until the last collider is attached (the director's `tour` step)
  and stays there. A plain Build click leaves the camera alone.
  Do not delete and rewrite `.usdc` files that the open stage has loaded: Isaac Sim can crash when it loads a new file at
  the same path. Open another stage first, then rewrite them and open the scene again.
  Isaac Sim's 3DGS renderer draws a flat splat only from its local -Z side, so surface splats face inward.
  When a 3DGS `.usdc` is referenced again after its prim was deleted in the same stage, the renderer draws its gaussians
  black or flat gray until the stage is reopened. So Reset keeps the loaded 3DGS prims (parked under the ground) and
  Load reuses them instead of referencing the file again.

## Layout

- `isaac/`: scripts that run **inside Isaac Sim** (stage setup, vehicle control, capture).
- `evova_sim/`: reusable modules for Isaac Sim (for example `splat_collider`: build a collider for any 3DGS splat prim).
  `evova_sim/scene_panel.py` is the control panel shared by both scenes (3DGS and collider rows, Reset, camera buttons).
  `evova_sim/drive_scene.py` and `evova_sim/robot_scene.py` define each scene: its scene file, data folder, slot (`Site`),
  camera scenario set, the `build()` that Reset runs, and the scene's own panel row (`Controls`).
  `evova_sim/loader.py` reloads every module from disk in dependency order. Add new modules to `loader.MODULES` so Reload picks them up.
  Collider sizes (alpha, voxel, downsample) are per scene in its `Site`, because the defaults fit car-sized objects.
  Collider display settings (color, wire width, build-animation glow color) are per scene in `scenes/<scene>_display_settings.json` (panel: `Display...`).
  Camera scenarios per panel button live in `scenes/<scene>_camera_scenarios.json` (format in `evova_sim/camera_scenarios.py`).
  Edit them in the `EVOVA Camera` window (Ctrl+Right-click a framed panel button). Script calls in a scenario
  refer to names registered in `director.scripts` (`scene_panel.py` and each scene's `Controls.scripts`).
  The panel's `Record` button (`evova_sim/recorder.py`) records each variant on its own: it splits the scene's
  `RECORD_STEPS` at each Load button, and for each part reopens the saved scene file (unsaved changes are dropped),
  deactivates the other variant's 3DGS prims in the session layer before the first frame is drawn, resets the scene,
  then presses that part's buttons with their camera scenarios and renders the run frame by frame into
  `data/recordings/<scene>_<variant>_<time>.mp4`. At the end it reopens the scene file once more.
  This keeps only one variant's 3DGS on the GPU: a parked 3DGS still uses GPU memory, and with both on the 8 GB work
  PC the 3DGS rendered black and then disappeared while recording. A 3DGS that was deactivated and activated again in
  the same stage also renders black, so only reopening the file brings the other variant back.
  Frames are not recorded while a Load button runs, so the video starts on the loaded 3DGS. It is not real time: each
  frame moves the timeline (with auto update off, so physics steps follow it) and `demo_clock` forward by 1/30 s, then
  hands the whole Isaac Sim window (viewport, panels and other windows) to the encoder, at the window's size; for a
  1080p video, make the window full screen (F11) and arrange the windows first. Viewport guides and the HUD are hidden
  while recording. A slow GPU only makes recording take longer (about 0.2 s per 1080p frame
  on the 8 GB work PC). Anything timed while the timeline is stopped (animations, camera moves, waits) must read
  `demo_clock.now()`, not `time.time()`, or it plays at the wrong speed in recordings.
- `exts/evova.demo/`: thin Isaac Sim extension. On startup it opens `scenes/drive.usda` (if no scene is open) and shows its panel.
  The `EVOVA` menu opens `Drive Scene Demo` or `Robot Scene Demo` (a missing scene file is built as Reset would and saved).
  `EVOVA > Reload` reloads `evova_sim` and reshows the panel of the open scene, so code edits apply without restarting Isaac Sim.
  Keep logic in `evova_sim/`, not in the extension.
- `tools/`: scripts that run **outside Isaac Sim**.
  `tools/launch_isaac.bat` starts Isaac Sim with the extension and the code server (`isaacsim.code_editor.python_server`, port 8226); it asks for the Isaac Sim folder once and links it as the
  `isaac-sim` junction (`-ChangePath` asks again). `.bat`/`.ps1` files stay ASCII with CRLF line endings,
  because Windows PowerShell 5.1 misreads non-ASCII text in BOM-less UTF-8 files.
- `scenes/`: Isaac Sim scene files (`.usda`): `drive.usda`, `robot.usda`, and `drive_vehicle.usda`
  (the Vehicle Wizard output that the drive scene's Reset copies in).
- `data/`: `data/<scene>/raw/` and `data/<scene>/edited/` hold each scene's `.ply` files (or pile folders of
  them) and generated `.usdc` and `.align.json` files; `data/drive/road.usdz` is the drive
  scene's background; `data/assets/` holds other assets such as the vehicle model.
  Only the sources are in git: `.ply`, `.align.json`, `pile.json`, the background and `data/assets/`, with the large
  files in git LFS (`.gitattributes`). Generated `.usdc` files are ignored and are made again on Load (3DGS) and
  Build (colliders); other folders under `data/` (recordings, captures) stay local. After cloning, run
  `git lfs install` once and `git lfs pull` if the `.ply` files are small pointer files. A replaced `.ply` keeps its
  old version in LFS storage too (GitHub's free plan has 10 GiB of storage and 10 GiB of downloads a month).
  The panel's 3DGS list shows both single `.ply` files and pile folders; a pile loads every object and Build makes a
  collider for each.
- `services/gss/`: git submodule [lewohy/gss](https://github.com/lewohy/gss), a GPU server that reconstructs 3DGS from photos or video
  (camera alignment and training) and returns `.ply`, `.usd`, `.usdz` and COLMAP results. Its Docker image, compose file and
  server code live in that repo; this repo only talks to it over HTTP. Run `git submodule update --init` after cloning.
  Commit changes inside the submodule to its own repo, then commit the new submodule pointer here.
  In Isaac Sim, the panel's `GSS...` button opens the `EVOVA GSS` window (`evova_sim/gss_window.py`, client in
  `evova_sim/gss_client.py`): it uploads photos or videos in chunks, follows the job, and downloads the `.ply` into the
  open scene's `data/<scene>/raw/`. The server URL, token and unfinished job ids live in the git-ignored `gss.local.json`;
  never commit the token.
- `.claude/skills/`: Isaac Sim 6.2 skills vendored from the Isaac Sim install. Load one only when the task matches its `description`.
- `.isaac-ref/`: local reference copy of the Isaac Sim install's `skills/`, `AGENTS.md` and `.vscode/`. Git-ignored; do not edit.

## Files and paths

- Use only ASCII letters, digits, `-` and `_` in file and folder names, with no spaces. This applies to the whole path, including parent folders.
  Isaac Sim, USD and CUDA-based 3DGS tools can fail to open non-ASCII paths on Windows, and their error messages are garbled too.
- Scene files go in `scenes/` as text `.usda`, so git diffs stay readable and the files can be read without Isaac Sim.
- Heavy data (3DGS scenes, collision meshes) goes in separate binary files (`.usdz`, `.usdc`) that scene files reference.
  Keep it out of `.usda` scene files.

## Replacing a raw or edited 3DGS

General rules for both scenes:

- A `.ply` is converted to `<name>_splat.usdc` only when that file is missing (`splat_target.prepare`). A new `.ply` saved
  under an old name keeps showing the old 3DGS until its `_splat.usdc` is deleted.
- Delete or overwrite these files only while another scene is open (`EVOVA > Drive Scene Demo` or `Robot Scene Demo`
  for the other scene), then open the scene again. Isaac Sim can crash when the open stage reloads a rewritten file.
- Collider files (`<name>_splat_collider_<digest>.usdc`) need no cleanup: the digest comes from the collider mesh,
  so a new 3DGS gets a new file on the next Build. Old ones are only leftovers and can be deleted.
- After replacing, Load the variant and Build. Save the scene (`scenes/<scene>.usda`) only to keep a newly chosen file
  name, because the scene stores the loaded name of each variant.

Drive scene (one `.ply` per variant in `data/drive/raw/` or `data/drive/edited/`):

- Both variants use the same alignment, kept in the current raw and edited files' `.align.json`
  (`..._li_noised2.align.json` and `..._li_floor_removed.align.json`, identical). Without a file, Load uses the raw
  alignment loaded earlier in the session (edited only), and otherwise estimates one from the gaussians and saves it.
  Floaters move that estimate, so a variant loaded without a file can land off the other one.
- Replace raw only: put the noisy `.ply` in `data/drive/raw/`. Under a new name, copy the current raw `.align.json`
  to `<new name>.align.json`. Under the same name, delete its `_splat.usdc` instead. Choose it in the raw dropdown
  and Load.
- Replace edited only: the same steps in `data/drive/edited/`, copying the same `.align.json`, so edited stays at the
  same position as raw.

Robot scene (`captured_pile`, one folder per variant, `data/robot/<variant>/captured_pile/`):

- The pile's objects (`boot.ply`, `glove.ply`, `tea_bottle.ply`) are already placed in pile coordinates.
  Make captured pile places them from the captures in `data/robot/edited/` (`Footwear_02.ply`, `Glove_02_winter.ply`,
  `tea.ply`), always using the clean edited capture for the placement. It writes only a variant folder that does not
  exist yet; for an existing folder it rewrites `pile.json` and leaves the `.ply` files alone.
- Replace raw only, from a `.ply` in pile coordinates (for example noise added in EVOVA to
  `edited/captured_pile/boot.ply`): overwrite `raw/captured_pile/<object>.ply` and delete `<object>_splat.usdc` next to it.
- Replace raw only, from a noisy capture in the capture's own coordinates (noise added to `Footwear_02.ply`): save it
  under the capture's name in `data/robot/raw/`, delete the folder `data/robot/raw/captured_pile/`, and press
  Make captured pile. Only raw is written, placed the same as edited.
- Replace edited only, in pile coordinates: overwrite `edited/captured_pile/<object>.ply` and delete its `_splat.usdc`.
  It must stay at the same place as raw. The edited `.ply` is also the real surface that Sort's grip check compares
  against, so a new edited file changes what counts as a correct grip.
- Replace a clean capture in `data/robot/edited/`: its placement can change, so both variants must be made again.
  Delete both `captured_pile` folders and press Make captured pile. Raw is then made from the noisy captures in
  `data/robot/raw/`, or copied from edited when they are missing, so first move raw `.ply` files that exist only in
  `raw/captured_pile/` out of the way and put them back after (delete their `_splat.usdc` again).

## Two Python runtimes

- `isaac/` code runs on Isaac Sim's bundled Python 3.12. `omni.*` and `pxr` come from Isaac Sim, not from uv.
- `tools/` code runs on the uv environment (`uv run ...`). Add its dependencies with `uv add`.
- Never install packages into Isaac Sim's bundled Python.
- Keep `.python-version` and `requires-python` on the same minor version as Isaac Sim's Python.

## Isaac Sim

- Version 6.2.0 on Windows. The install stays outside the repo, in a short path such as `C:\isaac-sim-standalone-6.2.0-windows-x86_64`:
  its internal paths are deep, and the long project path in front of them can pass the Windows 260-character path limit.
  The repo also syncs through Syncthing, which should not carry the install.
- `isaac-sim/` at the project root is a git-ignored directory junction to the install, made by `tools/launch_isaac.bat`.
  Project files refer to Isaac Sim only through it, never by absolute path; when the install moves, run the launcher with `-ChangePath`.
  The launcher starts Isaac Sim from the junction's real target, not through the junction, so the app runs from the short path.
  In the agent sandbox the junction shows up as a broken link; use `.isaac-ref/` for reference files instead.
- `.vscode/settings.json` lists Isaac Sim module paths under `python.analysis.extraPaths` as `${workspaceFolder}/isaac-sim/...`.
  After an Isaac Sim upgrade, copy the list again from the install's `.vscode/settings.json`, because extension versions change.
- The work PC has 8 GB VRAM, below the 10 GB minimum. Keep scenes small; final recording should use a bigger GPU.
  In the robot scene with both raw and edited `captured_pile` loaded (about 6.9 GB), a 1080p recording drew no gaussians
  for the large raw objects (boot, glove). With only one variant loaded (about 5.3 GB) it drew them all.
- With a large 3DGS in the stage (the drive scene's car), any structural change (defining, activating or referencing a
  prim, anywhere in the stage) stalls the next frame for about 0.5 s; attribute changes do not. Keep such changes to
  few frames, and have animations limit how much time one frame may advance (as `collider_animation.MAX_FRAME_S` does).
- Do not run long NumPy calls that hold the GIL (for example `np.unique(axis=0)`) on a background thread: the UI freezes
  just as if they ran on the main thread.

### Running code in the live app

- The VS Code extension and the code-editor server listen on port 8226 of the Windows host.
- From the user's machine use `127.0.0.1:8226`. From the agent sandbox use `host.docker.internal:8226`, for example:
  `printf '<code>' | socat - TCP:host.docker.internal:8226,shut-down`
- The response is JSON with `status` and `output`.
- Say what a scene-changing call will do before sending it. Read-only checks need no notice.

## Writing `isaac/` scripts

- Put the work in a `main()` function and call it at the end. The code server shares globals between runs, so top-level names leak into later runs.
- Anything that must outlive a run (windows, physics subscriptions, viewport overlays) is stored on `builtins` and cleaned up at the start of the next run.
- Prefer idempotent scene scripts: set fixed values instead of multiplying current ones, and reuse prim paths so a re-run does not duplicate prims.
- Write printed output and UI labels in English. Isaac Sim's console and Script Editor break or truncate Korean text. Comments may be Korean.
- Vehicles are PhysX Vehicles (Vehicle Wizard). Control them through `PhysxVehicleControllerAPI` (accelerator, brake, steer), not joint drives.
- Fixed names, paths and tuning values are module-level constants at the top of the script.

## Checks

- Lint: `uv run ruff check`
- Format: `uv run ruff format --check` (apply with `uv run ruff format`)
- Ruff skips the `isaac-sim` junction, the vendored `.claude/skills/` and `.isaac-ref/`, and the `services/` submodules (they follow their own repo rules).

## Commits

- The title is a type prefix and a short Korean summary ending in a noun form (`…추가`, `…수정`, `…구현`).
- Use one of these types (Conventional Commits):
  - `feat`: a new script, tool or behavior visible in the demo (for example a new control window or capture step).
  - `fix`: a bug fix.
  - `refactor`: a code change that keeps behavior the same.
  - `perf`: a performance improvement.
  - `style`: formatting or import order only, with no code change.
  - `test`: adding or changing tests.
  - `docs`: documentation only, including AGENTS.md and README.md.
  - `build`: dependencies and the Python environment: `pyproject.toml`, `uv.lock`, `.python-version`.
  - `ci`: CI workflow setup.
  - `chore`: other upkeep that touches neither scripts nor the build, such as editor settings, `.gitignore` or vendored skills.
  - `revert`: reverting an earlier commit.
- Fit every change into one of these types as far as possible. Use another prefix only when none of them really fits.
- The body is a `-` list of the details, separated from the title by a blank line. Without it, git reads the whole message as the title.
- Split changes into units. Each commit must pass `ruff check` and `ruff format --check` on its own, and the scripts in it must run without needing a later commit.
