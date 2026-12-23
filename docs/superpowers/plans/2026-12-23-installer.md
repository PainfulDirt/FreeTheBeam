# Universal installer Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `sh install.sh` sets up FreeTheBeam on a K1 with Simple AF, on a
Klipper host or on a helper computer. It can also upgrade, uninstall and
check an install.

**Architecture:** A stdlib Python package `installer/ftb/` works in four
stages:

1. detect the machine;
2. ask the questions, with detected defaults;
3. generate the config files as pure functions;
4. apply a recorded `Plan` of file, link and service actions.

The record makes `uninstall` and `upgrade` exact. The tests run
everything against fake roots.

**Tech Stack:** Python 3.8+ stdlib, unittest, POSIX sh. jinja2 is used
only in tests, when installed.

**Spec:** `docs/superpowers/specs/2026-12-23-installer-design.md`

## Global Constraints

- Python 3.8 compatible: no `str.removeprefix`, no `dict | dict`, no
  `list[int]` at runtime, no `match`.
- Standard library only at runtime.
- Every path goes through `Env.root` (`--root`). The tests never touch the
  real `/`.
- The installer never sends anything to the LiDAR module. The only module
  traffic is Moonraker running `LIDAR_STATUS` / `LIDAR_SETUP_CHECK`.
- No Klipper restart while `print_stats.state` is `printing` or `paused`.
- Every changed file is backed up to `<config>/freethebeam/backup/<stamp>/`
  before the change.
- Mount geometry: `scan_z = round(26.5 - h, 1)`, `offset_z = scan_z`;
  `h <= 0` is refused; a `scan_z` under 2 or over 10 is warned about;
  coverage under 60 % is warned about.
- Generated files live in `<config>/freethebeam/`. `printer.cfg` gets
  exactly `[include freethebeam/freethebeam.cfg]`, before the SAVE_CONFIG
  marker.
- K1 init script `/etc/init.d/S57freethebeam`. Host units `lidar-direct`
  and `lidar-helper` run the code from the checkout.
- Tests run as `cd installer/tests && python3 -m unittest discover -s .`.

## Review Focus

1. A `printer.cfg` with CRLF endings, no final newline, or a SAVE_CONFIG
   block: the include goes in before the marker, and every other byte stays
   as it was (Task 1).
2. An existing `lidar.py` link into another checkout (the development K1):
   without `--replace` nothing is written and the reason is printed
   (Task 6).
3. A user edit to `lidar.cfg` followed by `upgrade`: the file stays as it is
   and the new version is written as `lidar.cfg.new` (Task 7).
4. `install` run twice: one include line, one exclude line per plugin, no
   duplicate asvc lines (Task 7).
5. A config without `[stepper_x]` (a missing include) when run with
   `--yes`: a clear error that names the section, not a traceback (Task 3).

---

### Task 1: Klipper config reader and include editor

**Files:** Create `installer/ftb/__init__.py`, `installer/ftb/klipcfg.py`,
`installer/tests/test_klipcfg.py`.

**Interfaces (produces):**
- `read_config(path) -> Config`. `Config.sections` is an ordered
  `{name: {option: value}}`, merged the way Klipper merges it:
  - options are lowercase, and a later value wins;
  - inline `#`/`;` comments after whitespace are stripped;
  - indented continuation lines are joined with `\n`.
- `Config.origin`: `{name: first file}`; `Config.files`: the files read;
  `Config.missing`: includes that weren't found;
  `Config.saved`: the sections of the `#*#` block.
- `[include]` is resolved relative to the including file, with globs
  sorted. The SAVE_CONFIG block is not read as config.
- `Config.get(section, option, default=None)`,
  `Config.has(section) -> bool`. Section names compare case-insensitively,
  and `gcode_macro` names compare in upper case.
- `Config.macros() -> set[str]`: upper-case macro names.
- `add_include(text, line) -> str`:
  - the line goes before the `#*# <---` marker, else at the end;
  - it keeps CRLF if the file uses it;
  - it adds a newline before the line if the file has none at the end;
  - it does nothing if the line is there already.
- `remove_line(text, line) -> str`: removes exactly that line and the one
  blank line that `add_include` put in.
- `split_sections(text) -> [(name|None, chunk)]`. Each chunk carries its
  leading comments, and `"".join(chunks) == text`.

- [ ] Step 1: tests:
  - `test_includes_and_globs`: `printer.cfg` includes `a.cfg` and
    `sub/*.cfg` (b, c); `Config.files` is in that order, and `c`'s
    `x_offset: 5  # note` gives `"5"`;
  - `test_merge_later_wins`;
  - `test_gcode_multiline`;
  - `test_save_config_block_saved_not_sections`: `#*# [probe]` /
    `#*# z_offset = 1.2` → `saved["probe"]["z_offset"] == "1.2"` and
    `"probe"` not in sections;
  - `test_add_include_before_marker`, `test_add_include_crlf`,
    `test_add_include_no_newline`, `test_add_include_idempotent`;
  - `test_remove_line_roundtrip`: `remove_line(add_include(t, l), l) == t`
    for the three shapes above;
  - `test_split_roundtrip`;
  - `test_missing_include_listed`.
- [ ] Step 2: run; fails with ImportError.
- [ ] Step 3: implement.
- [ ] Step 4: run; passes.
- [ ] Step 5: commit "installer: Klipper config reader".

### Task 2: Detection

**Files:** Create `installer/ftb/detect.py`, `installer/tests/fakeroot.py`
(the builders), `installer/tests/test_detect.py`.

**Interfaces:**
- Consumes `read_config`.
- `detect(root="/", home=None, instance=None, env=None) -> Env`.
  `Env` is a dataclass with these fields:
  - `root`, `target` (`"k1"`, `"k1_stock"`, `"host"` or `"unknown"`),
    `user`, `home`;
  - `klipper_dir`, `plugin_dir`, `flavour` (`"kalico"` when
    `klippy/plugins` exists, else `"klipper"`);
  - `printer_data`, `config_dir`, `printer_cfg`, `moonraker_conf`, `asvc`;
  - `config` (a Config or None), `virtual_pins` (`extras/virtual_pins.py`
    exists);
  - `usb` (a list of CH343 1a86:55d3 serials), `k1_laser` (`creality-laser`
    in by-id);
  - `numpy` (bool), `systemd` (bool), `klipper_unit` (str or None);
  - `existing` (`{plugin name: "ours" | "other:<target>" | "file"}`, filled
    in later by the targets);
  - `instances` (the printer_data candidates), `problems` (list[str]).
- `Env.path(p) -> str`: `p` under the root.
- `k1`: `<root>/usr/data/pellcorp` and `<root>/usr/data/klipper`.
  `k1_stock`: `<root>/usr/data/creality` or `<root>/usr/apps`, without
  pellcorp. `host`: a Klipper checkout under `home` and a
  `printer_data` folder.
- Two or more `printer*_data` folders without `instance`: the target is
  still `host`, and `problems` has "several printer_data folders: give
  --instance NAME".
- Config helpers, each taking a Config:
  - `travel(cfg) -> (xmin, xmax, ymin, ymax)`; it raises
    `DetectError("no [stepper_x] position_max in the config ...")` when
    that is missing;
  - `kinematics(cfg) -> str`;
  - `touch_default(cfg) -> str`;
  - `zero_ref(cfg) -> (x, y) | None`;
  - `home_xy(cfg) -> (x, y) | None`;
  - `mesh_limits(cfg) -> ((x0, y0), (x1, y1)) | None`.

- [ ] Step 1: tests, with `fakeroot.k1(tmp)` and `fakeroot.pi(tmp)`:
  - `test_k1_simple_af`: k1, kalico, `plugin_dir` ends with
    `klippy/plugins`, virtual_pins, `k1_laser`;
  - `test_pi_mainline`: host, klipper, `klippy/extras`, the
    `usb == ["5A1F012345"]`, klipper_unit `klipper`;
  - `test_k1_stock_refused_target`;
  - `test_two_instances_problem`;
  - `test_touch_default_order`: load_cell over probe over none, with
    bltouch and beacon as probe;
  - `test_travel_missing_raises`;
  - `test_zero_ref_and_home_xy`.
- [ ] Steps 2-4: fail, implement, pass.
- [ ] Step 5: commit "installer: detection".

### Task 3: Presets, geometry and the questions

**Files:** Create `installer/ftb/presets.py`, `installer/ftb/ask.py`,
`installer/tests/test_presets.py`, `installer/tests/test_ask.py`.

**Interfaces:**
- `PRESETS: {name: dict}`.
  - k1max: `x_offset -36, y_offset -21.2, x_dir -1, mesh_min (5,5),
    mesh_max (270,265), twist_y 145, ytwist_x (100,200), touch load_cell,
    scan_z 3, camera True`.
  - ender3v3se: `mesh_min (5,5), mesh_max (215,215), touch gcode
    NOZZLE_TOUCH / nozzle_touch:last_touch_z`, mount asked.
  - generic: everything asked.
- `laser_area(travel, offset, mesh_min=None, mesh_max=None)`: the
  `Lidar._laser_area` formula with `axis = travel`.
- `coverage(area, travel) -> float`.
- `scan_z_for(h) -> float`; it raises `ValueError` when `h <= 0`.
- `class Asker(answers=None, interactive=True, inp=input, out=print)`:
  - `.ask(key, text, default, kind="str"|"float"|"int"|"bool"|"choice"|"pair", choices=None, help=None)`;
    the answer is stored in `.answers[key]`;
  - non-interactive: a given answer, else the default;
  - a bad value raises `AskError(key)` when non-interactive, and is asked
    again when interactive.
- `collect(env, asker) -> dict`: the full answer set. The keys are
  `target`, `printer`, `x_offset`, `y_offset`, `x_dir`, `scan_z`,
  `offset_z`, `camera`, `touch`, `touch_gcode`, `touch_result`,
  `mesh_min`, `mesh_max`, `twist_y`, `ytwist_x`, `zero_ref` (None or a
  pair), `helper` (`"local"`, `"remote"`, `"same_host"` or `"none"`),
  `helper_ip`, `hooks` (bool), `update_manager` (bool), `webcam` (bool),
  `restart` (bool), `driver_serial`.
  - On a geometry warning `collect` prints it. A coverage under 60 % is
    asked about once (`accept_coverage`).

- [ ] Step 1: tests:
  - `test_laser_area_matches_plugin`: for the K1 and SMALL cases of
    `klipper/tests/fake_klipper.py`, `laser_area` equals
    `make_lidar(...)._laser_area(3.0)` (the fixture is imported through
    sys.path);
  - `test_scan_z_for`: 23.5 → 3.0, 20 → 6.5, 0 → ValueError;
  - `test_asker_noninteractive_defaults`;
  - `test_asker_reask_on_bad_float`;
  - `test_collect_k1_all_defaults`: helper local, hooks True, the K1
    preset values;
  - `test_collect_pi_mount_answers`: `x_offset 30, y_offset 0, h 20.5`
    → `scan_z 6.0`, `x_dir 1` → `camera False`;
  - `test_collect_missing_stepper_clear_error`: `DetectError` names
    `[stepper_x]`.
- [ ] Steps 2-4: fail, implement, pass.
- [ ] Step 5: commit "installer: presets, geometry, questions".

### Task 4: Generated files

**Files:** Create `installer/ftb/generate.py`,
`installer/tests/test_generate.py`.

**Interfaces:**
- Consumes `Env` and the answers dict.
- `files(env, a, repo) -> dict[str, str]`: the paths relative to
  `freethebeam/` mapped to their text, for `freethebeam.cfg`, `lidar.cfg`,
  `macros.cfg`, `hooks.cfg` (k1 with hooks only), `moonraker.conf` (when
  `update_manager` is on) and `next-steps.txt`.
  `user.cfg` comes from `user_cfg()`, and is written only when missing.
- `macros_cfg(env, example_text) -> (text, skipped)`:
  - drops the sections that the user's config (outside `freethebeam/`)
    already defines;
  - drops the `[output_pin ...]` switches whose pin is `virtual_pin:`
    when there are no virtual pins;
  - `skipped` lists the dropped sections.
- `hooks_cfg(env) -> (text, manual)`:
  - `manual` is a list of `(macro, line, file)` for the hooks that the
    user has defined already;
  - the hooks are:
    - `_SAF_START_PRINT_START`: `_LIDAR_PRINT_START`;
    - `_SAF_START_PRINT_BEFORE_BED_MESH`: `_LIDAR_PREFLIGHT {rawparams}`
      and `_LIDAR_SOAK`;
    - `_START_PRINT_BED_MESH`: SAF's macro with `BED_MESH_CALIBRATE`
      replaced by `_LIDAR_START_PRINT_MESH ADAPTIVE=...`;
    - `_SAF_START_PRINT_AFTER_BED_MESH`: `FILAMENT_APPLY ...` and
      `_LIDAR_PRINT_SCAN {rawparams}`;
    - `_SAF_END_PRINT_START`: `_LIDAR_PRINT_END`;
    - `_SAF_ON_CANCEL`: `_LIDAR_PRINT_CANCEL`.
  - Each one is generated only when the user's config has no macro of
    that name.
- `lidar_cfg(env, a) -> str`:
  - the `[lidar]` options from the answers. `service` is
    `127.0.0.1:7131` + `service_local: True` (local),
    `<ip>:7131` (remote) or `127.0.0.1:7132` (same host);
  - on k1, `[gcode_shell_command k1_lidar_start]` with the checkout's path
    and `LIDAR_DRIVER`;
  - `[save_variables] filename: <config>/variables.cfg` when the config
    has none;
  - `[exclude_object]` when missing;
  - `[virtual_pins]` when the extension is there and the section is not;
  - `[bed_mesh] zero_reference_position` when `zero_ref` is set and
    `[bed_mesh]` exists.
- `moonraker_conf(env, a, repo) -> str`:
  - `[update_manager freethebeam]` with `type: git_repo`, `path: <repo>`,
    `origin: https://github.com/PainfulDirt/FreeTheBeam.git`,
    `primary_branch: main`, and `managed_services: klipper` (+
    `lidar-direct lidar-helper` on a host);
  - no webcam here: a config-defined webcam is read-only in Moonraker,
    and the driver's `--webcam` switch toggles a database entry (Task 5
    `add_webcam`).
- `next_steps(env, a, manual, skipped) -> str`: the hook lines (manual), the
  slicer START_PRINT line with `PRINT_MIN/PRINT_MAX/FILAMENT_*`, the
  layer-change G-code, and the first calibrations in order.

- [ ] Step 1: tests:
  - `test_files_parse`: every `.cfg` reads back with `read_config` with
    no missing includes;
  - `test_lidar_cfg_loads_into_plugin`: the `[lidar]` section from
    `lidar_cfg` loads into `lidar.Lidar` through
    `klipper/tests/lidar_fixture.py` / `fake_klipper.py`, and
    `x_offset`, `x_dir` and `scan_z` read back;
  - `test_macros_skip_user_defined`;
  - `test_macros_no_virtual_pins`;
  - `test_hooks_only_free`: the K1 fake defines `_SAF_ON_CANCEL`, so it
    is in `manual` and not in the text;
  - `test_hooks_render` (jinja2, skipped without it):
    `_SAF_START_PRINT_AFTER_BED_MESH` renders
    `_LIDAR_PRINT_SCAN BED_TEMP=60`;
  - `test_zero_ref_override_only_with_bed_mesh`;
  - `test_moonraker_host_services`.
- [ ] Steps 2-4: fail, implement, pass.
- [ ] Step 5: commit "installer: generated config".

### Task 5: Moonraker client

**Files:** Create `installer/ftb/moonraker.py`,
`installer/tests/test_moonraker.py`.

**Interfaces:**
- `class Moonraker(url="http://127.0.0.1:7125", timeout=5)`:
  - `.status() -> dict | None`: `{"klippy_state", "print_state"}`, None
    when unreachable;
  - `.idle() -> bool | None`;
  - `.gcode(script, timeout=60) -> list[str]`: the console lines that
    the script printed, from `/server/gcode_store` after the call's
    start time;
  - `.wait_ready(timeout=90) -> bool`;
  - `.add_webcam(name, url)`: POST `/server/webcams/post`, service
    `mjpegstreamer-adaptive`, stream and snapshot URL
    `http://<ip>:8081/snapshot`; `.remove_webcam(name)`;
    `.webcams() -> list[str]`.

- [ ] Step 1: tests against an `http.server` fake in a thread:
  - `test_status_unreachable_none`;
  - `test_idle_printing_false`;
  - `test_gcode_returns_new_lines`;
  - `test_wait_ready`;
  - `test_webcam_add_remove`.
- [ ] Steps 2-4: fail, implement, pass.
- [ ] Step 5: commit "installer: moonraker client".

### Task 6: Plan of actions

**Files:** Create `installer/ftb/actions.py`,
`installer/tests/test_actions.py`.

**Interfaces:**
- `class Plan(env, dry_run=False, out=print, stamp=None, tools=None)`;
  `tools` is `{"systemctl": [...], "udevadm": [...], "sh": [...]}`.
  - `.write(path, text, mode=0o644, managed=True) -> "written" | "same" | "kept"`:
    - a managed file whose sha differs from the recorded one, and from
      the new text, is "kept": the new text goes to `path + ".new"`;
    - an existing file is backed up first.
  - `.link(src, dst, replace=False)`: a `dst` that exists and is not a
    link to `src` raises `PlanError` unless `replace`. With `replace` it
    is backed up.
  - `.add_line(path, line, where="end"|"include")` and
    `.remove_line(path, line)`: backed up, recorded, idempotent.
  - `.run(cmd)`: through `tools`; dry-run only prints.
  - `.mkdir(path)`, `.remove(path)` (backed up).
  - `.record`: a list of dicts. `.save(path)`. `.hashes`: `{path: sha256}`.
- `undo(env, record, out=print, tools=None)`: reverse order. It removes
  links only when they still point at the recorded src, and lines only
  when they are the exact recorded line; files written as new are
  removed, files changed by edits are reverted by line.

- [ ] Step 1: tests:
  - `test_link_foreign_refused`;
  - `test_link_replace_backs_up`;
  - `test_write_kept_on_user_edit`;
  - `test_add_line_idempotent`;
  - `test_dry_run_writes_nothing` (walk the tree, it is unchanged);
  - `test_undo_restores_tree`;
  - `test_record_saved_after_each_action`: the record on disk after a
    failure is partial.
- [ ] Steps 2-4: fail, implement, pass.
- [ ] Step 5: commit "installer: plan of actions".

### Task 7: Targets and the CLI

**Files:** Create `installer/ftb/targets.py`, `installer/ftb_install.py`,
`install.sh`, `get.sh`, `installer/tests/test_install_k1.py`,
`installer/tests/test_install_host.py`.

**Interfaces:**
- `install(env, a, plan, repo, replace=False)`: links, `.git/info/exclude`,
  the generated files, the include, the moonraker include, and per target:
  - k1: init script, `helper-ip`;
  - host: udev rule (from `host/60-creality-lidar.rules`), units, asvc,
    daemon-reload / enable / restart.

  It writes `install.json` (`version`, `answers`, `record`, `hashes`).
- `upgrade(env, repo, plan)`: loads `install.json` and runs `install`
  non-interactively.
- `uninstall(env, plan)`.
- `check(env, mr) -> list[(item, ok, text)]`.
- `helper(env, printer_ip, plan, repo)`: runs `sh helper/install.sh IP`
  (dry-run prints it).
- CLI: `ftb_install.py [install|upgrade|uninstall|check|helper IP]
  [--yes] [--answers F] [--dry-run] [--root D] [--home D] [--instance N]
  [--replace] [--moonraker URL] [--no-restart] [--preset NAME]`.
  - The exit codes are 0 ok, 1 refused (reason printed), 2 error.
  - After the install, if idle and `restart`: restart Klipper, wait
    ready, show `LIDAR_STATUS` + `LIDAR_SETUP_CHECK`.

- [ ] Step 1: tests:
  - `test_k1_install_yes`: the files exist, `printer.cfg` has one include
    before the marker, the links point at the repo, `S57freethebeam` runs
    `lidar-start.sh`, `install.json` has the answers;
  - `test_k1_install_twice_no_dupes`;
  - `test_k1_foreign_link_refused`: exit 1, the tree is unchanged;
  - `test_k1_upgrade_keeps_user_edit`;
  - `test_k1_uninstall_restores`: the tree is the same as before, except
    `backup/` and `freethebeam.removed-*`;
  - `test_host_install`: the udev rule has the serial, the
    `lidar-direct.service` ExecStart points into the repo, the asvc has
    both services, the fake systemctl got `enable`;
  - `test_host_dry_run_changes_nothing`;
  - `test_cli_stock_k1_refused`;
  - `test_install_sh_runs` (`sh install.sh --help` exits 0).
- [ ] Steps 2-4: fail, implement, pass.
- [ ] Step 5: commit "installer: targets and CLI".

### Task 8: CI, docs, 1.0.0 preparation, checks on the real printer

**Files:** Modify `.github/workflows/tests.yml`, `README.md`,
`CHANGELOG.md`, `docs/install-*.md`, `klipper/lidar.py` (VERSION),
`driver/lidar_serial.py`. Create `docs/install.md`.

- [ ] Add CI steps: the installer tests, and `sh -n install.sh get.sh`.
- [ ] `docs/install.md`:
  - the one-command install for each target, the questions explained,
    upgrade/uninstall/check, and what is written where;
  - the old guides become "manual install";
  - the README Install section points to it.
- [ ] CHANGELOG `[1.0.0] - unreleased`, VERSION `1.0.0`; all suites pass.
- [ ] On the K1, with `--dry-run --yes`: the development printer's
  foreign links are detected and refused with the reason; the rest of the
  plan is shown. On the Pi: `helper 192.168.1.28 --dry-run`.
- [ ] Commit; whole-branch review by a fresh reviewer.
