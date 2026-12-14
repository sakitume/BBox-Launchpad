# Z Setup Guide: the Toolhead Z Switch

This guide explains what a toolhead Z switch does for BBox Launchpad and how to set one up with the **Setup > Z Switch** page. The page adds the switch, tests it, calibrates it and checks your configuration for you, so this guide mostly tells you what each step is for and what to expect.

> **Do you need this guide?** If your printer homes Z to a max endstop and you have no toolhead Z switch, you don't need to change anything: BBox Launchpad works exactly as it always has. Everything here is opt-in.

- [Part 1: What the switch does](#part-1-what-the-switch-does)
- [Part 2: Setting it up](#part-2-setting-it-up)
- [Part 3: Reference](#part-3-reference)

---

# Part 1: What the switch does

On a BBox Rocket printer the bed moves in Z. Some builds put a small microswitch on the toolhead, next to the nozzle, which the rising bed presses. Launchpad calls this the **toolhead Z switch** and configures it as a Klipper `[probe]`.

With the switch, `G28 Z` still homes the bed down to the max endstop, which is always safe. **`BT_REFINE_Z`** then probes the switch at one spot on the bed and corrects Z by the difference from a height you calibrated once. The result is as accurate as the switch, not just the endstop. The same switch can probe a bed mesh.

**The switch only works with no tool mounted.** With a tool on, the nozzle hangs below the switch, so the rising bed would meet the nozzle first. Launchpad is built around that:

- It checks for a tool before every use of the switch, using the tool-detect sensor and its own record of the mounted tool (see [3.3](#33-tool-presence-rules)).
- It unloads a known tool automatically where that's safe. Otherwise it refuses and tells you how to recover.
- It applies the same check to Klipper's probing commands (`BED_MESH_CALIBRATE`, `PROBE` and others).

| Term | Meaning |
| :--- | :--- |
| **Max endstop** | The Z endstop at the bottom of the bed's travel. Homing to it can't collide with anything. |
| **The spot** | The one bed position (in bed coordinates) where the switch is used for refinement, calibration and the mesh's zero point. |
| **S** | The Z height at which the switch triggers, stored as `[probe] z_offset`. It is **negative**: the bed has to rise past where T0's nozzle would touch it. Typically -1 to -4 mm. |
| **Offsets** | `[probe] x_offset` / `y_offset`: the switch's position minus T0's nozzle. Launchpad subtracts them so you always give bed positions. |
| **Refinement** | `BT_REFINE_Z`: probe the switch after a max-endstop home and correct Z by the difference from S. |

**Two modes.** With a switch and `z_switch_mode: 'max_refine'` Launchpad uses the switch as above. Everything else is **plain**: Z homes to the max endstop and Launchpad adds nothing. A `[probe]` that is an ordinary probe (a Voron's QGL probe, a Klicky) is left alone unless you opt in. The page's **Use [probe] as Z switch** / **Stop using [probe] as Z switch** buttons make that choice, and `BT_CHECK_CONFIG` prints the mode on its `Z switch:` line.

**Use the switch if you have one.** Homing stays safe, a mounted known tool is simply unloaded first, and if the tool sensor ever fails in the dangerous direction (see [3.5](#35-limitations)) the result is a slow probe-speed bump, not a homing-speed collision. Z homing *onto* the switch is not supported.

---

# Part 2: Setting it up

Open **Setup > Z Switch**. The top shows the status (is there a `[probe]`, is the switch on, what mode, where Z homes) and any problems it found. Below that are the steps. Every step can be reopened, and the printer checks each value again before it is saved. Most saves need a Klipper restart, and the page offers it.

## Before you start

The calibration wizard shows these as a checklist and stays locked until they are met:

- **Klipper v0.13 or newer.**
- **The Z switch is on** (step 1 below).
- **Z homes to a real max endstop** (`[stepper_z] endstop_pin`).
- **Homing moves Y before X,** so the toolhead never drags across docked tools. If it doesn't, the **Checklist** page has a fix ("Y homes first").
- **T0's dock is calibrated** (the **Docks** page), and you tick that T0 can safely dock and undock.

You also want a **tool-detect sensor that fails safe**: wired normally-closed between the signal pin and GND with the pull-up `^` and no `!`, so a broken wire reads "tool present" and Launchpad refuses to probe. **Setup > Sensors** has a wizard that writes this and checks it. Mount each tool and look at the switch lever: it should be pressed well past its switching point, not just barely.

## Step 1: the switch itself

- **No `[probe]` yet:** use **Add a toolhead Z switch**. Pick the pin, say whether the switch is normally closed (recommended: a broken wire then reads "triggered" at once and probing stops) or normally open, enter the **offsets**, and tick that this is a toolhead switch that only the bed presses, with no tool mounted. Launchpad shows you the change before it writes it: the `[probe]` goes in `bt_config/bt_customize.cfg` and a `z_offset` of 0 goes in `printer.cfg` for Klipper to fill in later. The pin must not be used by anything else (for example a `[filament_switch_sensor]` from bench tests). Within about 1 mm on the offsets is fine.
- **You already have a `[probe]`:** use **Use [probe] as Z switch**. Launchpad leaves the lines of a `[probe]` you wrote yourself where they are, and sets any new values in `bt_config/bt_customize.cfg`.
- **Switch test:** with **no tool mounted**, it reads the switch once released and once pressed with `QUERY_PROBE`. Nothing moves. If the readings are the wrong way round, **Fix polarity** flips the `!` for you.

## The calibration wizard

**2. Offsets and spot.** Enter the offsets and choose the spot: a clean, flat area near the bed center that both the switch and T0's nozzle can reach, clear of clips and magnet edges. The page shows where the toolhead will go (the spot minus the offsets) and refuses a spot the toolhead can't reach, or one that would take it past the dock entrance. **Keep the same spot from now on:** S is only exact where it was calibrated, so if you move the spot, calibrate again.

**3. Z travel.** The switch triggers below Z 0, so `[stepper_z] position_min` must be about -5 or lower, or Klipper reports "No trigger". This step sets it. A negative `position_min` doesn't let a print crash the nozzle: slicers never command a negative Z, and Launchpad only goes there while probing with no tool mounted. If you have a `[bed_mesh]`, its `zero_reference_position` must be the spot, and the page shows what it is now.

**4. Check repeatability (optional).** Probes the switch about ten times at the spot. Expect a range of a few microns. Over about 10 µm points at a loose switch or a dirty spot. Needs no tool mounted.

**5. Calibrate.** Launchpad homes, probes the switch, loads T0 and puts its nozzle over the spot. Lower the nozzle (**Lower** / **Raise** buttons) until a sheet of paper just drags, then **Accept** (or **Abort** to cancel with nothing changed). The report shows the new `z_offset`. Unload T0 if you like, then **Save and restart**. If the paper test shows the max endstop's `position_endstop` is off, a tick-box offers to **Update Z endstop position** in the same save. Leave it ticked unless you set `position_endstop` another way.

**6. Tune the max endstop.** Calibration re-zeroes Z only until the next `G28 Z`. After that Z comes from `position_endstop` again, and if that is off, every print starts with the same large correction. **Home Z and measure** homes and measures once. Run it at least 3 times. If the results agree to within 0.05 mm, **Use ... as position_endstop** saves their average. If it is already within 50 µm, it says "No change needed". What's left is the endstop's own home-to-home variation, which refinement removes. (Only the first `BT_REFINE_Z` after a `G28 Z` measures the endstop. Repeats without re-homing show the switch's repeatability.)

**7. Refine in every print.** If your `PRINT_START` (or `START_PRINT`) doesn't already call `BT_REFINE_Z`, the Checklist's **Print macros** row says so. Press **Add lines…** and Launchpad proposes the call after `G28` and the bed wait, and you confirm the exact change before it is written. To add it yourself instead, this goes after `G28` and after the bed has heated:

```
G28
{% if printer.configfile.settings.probe is defined %}
    BT_REFINE_Z
{% endif %}
```

The `probe is defined` check keeps the call off a printer with Launchpad but no switch, where `BT_REFINE_Z` would raise "no [probe] section". If your start macro is shared with printers that don't have Launchpad at all, add `{% if 'BT_REFINE_Z' in printer.gcode.commands %}` around the call too. If `BT_REFINE_Z` refuses (an unknown tool, or a correction over the limit), the error **stops the print start**. That is intended: a print shouldn't start on a Z height that was rejected. During a print nothing re-homes Z and tool changes never touch the Z height, so the refined Z holds. Any `G28 Z` outside a print (manual homing, or the idle-timeout park) goes back to the unrefined endstop Z until the next refinement.

**8. Bed mesh (optional).** The switch can probe a normal `[bed_mesh]`. Enter `mesh_min` / `mesh_max` (where the **switch** touches the bed, so the toolhead travels to that point minus the offsets, and must stay in front of the dock area) and the number of points. **Add [bed_mesh]…** writes it with `zero_reference_position` set to the spot, so the mesh reads 0 exactly where Z is calibrated. **Run the bed mesh** homes, refines Z and probes every point with no tool mounted (a 5x5 mesh takes a few minutes), and **Save and restart** keeps it as the `default` profile. To mesh in every print, call `BED_MESH_CALIBRATE ADAPTIVE=1` in your start macro after `BT_REFINE_Z` (adaptive needs `[exclude_object]` and object labels from your slicer), or load the saved one with `BED_MESH_PROFILE LOAD=default`.

## Check it works

- `BT_CHECK_CONFIG` shows `Z switch: max_refine` and no Z-switch errors. (Before calibration it warns the Z minimum may be too high and the position is not set; both clear as you go.)
- With a tool mounted, `PROBE` is refused ("Unload it first"), and `BT_REFINE_Z` unloads the known tool and then refines.
- Several runs of `G28 Z` + `BT_REFINE_Z`: the first correction after each home agrees, and after step 6 it says "No change needed".
- After refinement, a paper test with T0 at Z=0 over the spot gives the same drag as during calibration.

---

# Part 3: Reference

## 3.1 Commands

| Command | What it does |
| :--- | :--- |
| `BT_REFINE_Z` | Needs all axes homed. Unloads a known tool if one is mounted, probes the switch at the spot and shifts Z by S minus the measurement (refusing above `z_refine_max_correction`). The first refinement after a home also suggests a `position_endstop`. Accepts `[probe]` overrides such as `SAMPLES=5`. |
| `BT_CALIBRATE_Z_SWITCH` | Probes the switch, loads T0, starts a paper test (`TESTZ` / `ACCEPT` / `ABORT`), then sets `[probe] z_offset` for `SAVE_CONFIG` and re-zeroes Z on T0. The wizard runs this. |
| `BT_SAVE_Z_ENDSTOP` | Stages a `position_endstop` for `SAVE_CONFIG`. The wizard runs this. |
| `BT_HOME_Z` | The Z step for a `[homing_override]`: a plain `G28 Z`. Nothing to do unless your override already calls it. |
| `BT_SAFE_Z_LIFT HEIGHT=<mm> [SPEED=<mm/s>]` | For a `[homing_override]`: lifts Z before homing, as `[safe_z_home]`'s `z_hop` does, without `[force_move]`. Needs Klipper from 2025-01-21 and refuses, without moving, on an older one. The generated override calls it only if you chose a lift. |
| `BT_FORCE_TOOL_STATE TOOL=<n>` | Tells Launchpad which tool is mounted (`TOOL=-1` = none). Used to recover from the tool-presence errors below. |
| `BT_CHECK_CONFIG` | Includes the `Z switch:` line and the Z switch checks. |

`BT_REFINE_Z`, `BT_CALIBRATE_Z_SWITCH` and the guarded commands raise a real error when they refuse, so the macro that called them (your `PRINT_START`) stops too.

## 3.2 Variables

In `[gcode_macro _BT_VARIABLES]`. The wizard sets the first three. The rest are for hand-editing in `bt_config/bt_customize.cfg` (the **Z switch (max_refine)** block in `bbox_toolchanger/bt_customize_examples.cfg` shows the layout).

| Variable | Default | Meaning |
| :--- | :--- | :--- |
| `z_switch_mode` | `'off'` | `'max_refine'` turns the Z switch features on for a `[probe]`; `'off'` treats it as an ordinary probe. (`'auto'` is the old name of `'max_refine'` and still works.) Read at startup. |
| `z_switch_x`, `z_switch_y` | 10000 (= unset) | The spot, in bed coordinates. |
| `z_switch_retract` | 5.0 | mm above the trigger height to approach from, and to lift to afterward. |
| `z_switch_z_speed` | 10 | mm/s for those Z moves. Probing itself uses `[probe] speed`. |
| `z_refine_max_correction` | 0.5 | The largest correction `BT_REFINE_Z` applies. |
| `z_refined` | 0 | Read-only status: 1 after a refinement or calibration, cleared by any Z home. |
| `idle_park_z` | `'home'` | What `[idle_timeout]` does with the bed. `'none'` leaves it where it is (see [3.5](#35-limitations)). |

## 3.3 Tool-presence rules

The same rules apply everywhere the switch is used. Launchpad also remembers the last known tool (`bt_last_tool`) to word these errors.

| Tool sensor | Launchpad's `current_tool` | `BT_REFINE_Z`, `BT_CALIBRATE_Z_SWITCH`, `BED_MESH_CALIBRATE` | `PROBE` and other manual probes |
| :--- | :--- | :--- | :--- |
| empty | none | proceed | proceed |
| present | T*n* | **T*n* unloaded**, then proceed | refused: "Unload it first" |
| present | none | refused, with a last-known-tool hint | refused, with the hint |
| empty | T*n* | refused: removed by hand, or has the sensor failed? Check by eye, then `BT_FORCE_TOOL_STATE TOOL=-1` | same |

The last row deliberately stops instead of guessing: "empty sensor but Launchpad says T*n*" is exactly what a failed sensor looks like. If you removed a tool by hand, `BT_FORCE_TOOL_STATE TOOL=-1` tells Launchpad. If Launchpad doesn't know which tool is on, `BT_FORCE_TOOL_STATE TOOL=<n>` does.

**Guarded commands** (with the switch on, for each that exists in your config): `BED_MESH_CALIBRATE` unloads a known tool automatically (Z must be homed). `PROBE`, `PROBE_ACCURACY`, `PROBE_CALIBRATE`, `SCREWS_TILT_CALCULATE`, `Z_TILT_ADJUST` and `QUAD_GANTRY_LEVEL` are refused with a known tool mounted, because they are manual diagnostics and Launchpad won't move a tool without being asked. They show `(BBox tool-guarded)` in their help text, and macros that wrap them with `rename_existing` stay guarded. Use the wizard rather than Klipper's own `PROBE_CALIBRATE` to calibrate this switch.

## 3.4 Troubleshooting

| Symptom | Cause and fix |
| :--- | :--- |
| `QUERY_PROBE` reads backwards | Use **Fix polarity** on the page's Switch test. |
| `No trigger on probe after full movement` | `position_min` isn't low enough (step 3), the spot puts the switch off the bed, or there is a wiring fault. |
| `BT_REFINE_Z: correction ... exceeds z_refine_max_correction` | S was never calibrated (step 5), the switch has moved, or there's debris under it. If it is the **same** large value after every `G28 Z`, the max endstop is off: the message includes the suggested `position_endstop` (step 6). |
| The first `BT_REFINE_Z` after `G28 Z` is always about 0.1 to 0.3 mm, repeats about 1 µm | Normal until `position_endstop` is tuned (step 6). |
| `SAVE_CONFIG ... conflicts with included value` | A value `SAVE_CONFIG` writes (`z_offset`, `position_endstop`) is set in an included file. The **Checklist** page's "Saved values" row has a **Fix**. |
| `BT_CALIBRATE_Z_SWITCH: a calibration is already waiting for its paper test` | Finish the open one with Accept, or Abort. |
| Paper test after refinement doesn't match calibration | Was the spot moved since calibrating? If so, recalibrate. Check for debris on the switch or bed, and that the bed was at the same temperature as when calibrating. |
| `BT_CHECK_CONFIG`: `Z switch: off, so [probe] is an ordinary probe` | You have a `[probe]` but haven't opted in. Use **Use [probe] as Z switch**. |
| `BT_CHECK_CONFIG`: `[stepper_z] homes on the [probe] switch` | See [3.5](#35-limitations). Home Z to a max endstop instead. |
| `BT_CHECK_CONFIG`: the Z switch position is not set, or the mesh zero point differs from it | Step 2 (spot) and step 3 (mesh zero point). |

## 3.5 Limitations

- **Switch on means `[probe]` is the toolhead switch.** A different probe that does work with a tool mounted (a Klicky-style probe, say) would be blocked by the guards: leave the switch off for it. Probes with their own config sections (BLTouch, eddy-current probes) are **not** affected.
- **Z homing onto the switch isn't supported.** If `[stepper_z] endstop_pin` is `probe:z_virtual_endstop`, Launchpad treats the printer as plain and adds no tool check to `G28 Z`, so with a tool mounted the bed rises into the nozzle. `BT_CHECK_CONFIG` warns about it. If you keep it, set `variable_idle_park_z: 'none'`: otherwise `[idle_timeout]` runs `G28 Z`, which raises the bed onto the switch unattended.
- **One case can't be caught:** a tool-detect sensor that has failed reading "empty" while Launchpad's own record also says no tool (for example after a power cycle with a tool left on). With the switch on, that is a slow probe-speed bump during refinement. Fail-safe wiring makes it unlikely.
- **Refinement corrects a single Z value** at the spot. Bed tilt and shape are the mesh's job.
- **Calibration uses a paper test** with T0. Your tool Z offsets stay relative to T0 as before, and none of this changes them.
