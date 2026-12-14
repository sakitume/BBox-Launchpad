# Example PRINT_START and PRINT_END

This page shows the print start and end macros that BBox Launchpad writes for you, and what each line is for. Read it to see what a toolchanger needs from these two macros, or to compare them with your own.

- Launchpad writes this pair only when your printer has **neither** a start macro nor an end macro. Press **Add print macros…** (Setup, **Toolchanger** tab, under **Print macros**; the Checklist's **Print macros** row offers it too).
- If you already have your own, Launchpad never writes over them. Use the list in [Part 3](#part-3-if-you-already-have-your-own-macros) to see what yours is missing.

- [Part 1: The example](#part-1-the-example)
- [Part 2: Why each line](#part-2-why-each-line)
- [Part 3: If you already have your own macros](#part-3-if-you-already-have-your-own-macros)
- [Part 4: The slicer side](#part-4-the-slicer-side)

---

## Part 1: The example

```ini
[gcode_macro PRINT_START]
gcode:
    {% set initial_tool = params.INITIAL_TOOL|default(0)|int %}
    {% set extruder_temp = params.EXTRUDER|default(210)|float %}
    {% set bed_temp = params.BED|default(0)|float %}
    M104 S{extruder_temp} T{initial_tool}
    {% if printer.configfile.settings.heater_bed is defined and bed_temp > 0 %}
        M190 S{bed_temp}
    {% endif %}
    G28
    {% if printer.configfile.settings.probe is defined and printer["gcode_macro _BT_VARIABLES"].z_switch_mode in ('max_refine', 'auto') %}
        BT_REFINE_Z
    {% endif %}
    {% if 'BT_PRIME_TOOLS' in printer.gcode.commands %}
        {% set used_tools = params.USED_TOOLS|default(([0] * initial_tool + [1]) | join(',')) %}
        BT_PRIME_TOOLS TOOLS={used_tools}
    {% endif %}
    M109 S{extruder_temp} T{initial_tool}
    T{initial_tool}

[gcode_macro PRINT_END]
gcode:
    BT_PRINT_END
    TURN_OFF_HEATERS
    M107
```

It does only what Launchpad needs. Yours probably does more (a bed mesh, a purge line, fans, a chamber). Add those to your own macro. Don't paste this beside your own macros: remove or comment out the old ones first, or Klipper merges the two silently.

---

## Part 2: Why each line

### PRINT_START

| Line | What it does | When it is skipped |
| :--- | :--- | :--- |
| The three `set` lines | Read what the slicer sent: `INITIAL_TOOL` (the first tool, default 0), `EXTRUDER` (its temperature, default 210) and `BED` (the bed temperature, default 0). | |
| `M104 S… T…` | Starts heating the **first tool** right away, so it heats while the bed does. The `T` matters: it names the tool whose heater is set, so the right one heats whichever tool is mounted. | |
| `M190 S…` | Heats the bed and waits. Bed heating is yours: Launchpad never changes it. | No `[heater_bed]`, or `BED` is 0. |
| `G28` | Homes the printer. On a toolchanger Y moves first, then X, then Z (the homing override, set up in Setup). | |
| `BT_REFINE_Z` | Re-measures Z on the toolhead Z switch for this print (see the [Z Setup Guide](z-setup-guide.md)). It goes after `G28`, and after the bed has heated, because a hot bed has moved. | No `[probe]`, or the Z switch isn't in use. |
| `BT_PRIME_TOOLS TOOLS=…` | Draws a purge line for each tool the print uses. `USED_TOOLS` comes from the slicer: one flag per tool, in order. If the slicer sends none, only the first tool is primed. | The Prime tools module isn't loaded. |
| `M109 S… T…` | Waits for the first tool to reach temperature. | |
| `T<n>` | Picks up the first tool. The last line of the macro: the print starts with it mounted and hot. | |

`PRINT_START` does **not** call `BT_PRINT_RESET`. The slicer's start G-code does that first (Part 4), because it also has to fill in the per-tool table afterward.

### PRINT_END

| Line | What it does |
| :--- | :--- |
| `BT_PRINT_END` | Docks the mounted tool, saves the tool-change statistics and resets the toolchanger's print state. It goes **first**, while the heaters are still on, so the tool is docked before it cools. |
| `TURN_OFF_HEATERS` | Turns the heaters off. |
| `M107` | Turns the part fan off. |

---

## Part 3: If you already have your own macros

Launchpad accepts either pair of names: `PRINT_START` / `PRINT_END`, or `START_PRINT` / `END_PRINT` (the ones Klipper's own documentation uses).

- **Use the other pair for this example:** write `START_PRINT` and `END_PRINT` in the two headers. **Add print macros…** offers the same choice. The rest is identical.
- **Keep your own names, call them PRINT_… from the slicer:** press **Add PRINT_START and PRINT_END aliases…**. Your own macros aren't edited by this button.

Check your own macros for these (the Checklist's **Print macros** row warns about each one that is missing):

- [ ] The start macro homes.
- [ ] It calls `BT_REFINE_Z` after `G28` and after the bed has heated, if the toolhead Z switch is in use.
- [ ] It calls `BT_PRIME_TOOLS` if the Prime tools module is on.
- [ ] It runs `M109` and then `T<n>` (the first tool).
- [ ] The end macro calls `BT_PRINT_END`, **before** `TURN_OFF_HEATERS`.

On the Setup page's **Toolchanger** tab, under **Print macros** (and on the Checklist's **Print macros** row), press **Add lines…**. It opens your macro with each missing line highlighted where it would go. Tick the lines you want, move any of them up or down, then press **Continue** to see the exact change before **Save**. Launchpad writes only lines it generates, marks each one with `# added by BBox`, and never deletes a line of yours: a line it changes (an `M104` or `M109` that gets a `T`) is turned off with a `#BBox# ` prefix and the new line is placed under it. **Remove Launchpad's lines…** undoes all of it in that macro, going by the marks: it also deletes any line of yours that happens to end in `# added by BBox`, and the preview lists every line before you confirm. **Show what to add…** is still there if you would rather add the lines yourself: it lists each one with a **Copy** button.

---

## Part 4: The slicer side

The macros only work with the right slicer text. **Copy the generated text rather than the example below.** On the **Toolchanger** tab, under **Print macros**, copy the **Machine start G-code** (OrcaSlicer syntax) into the slicer. It is written for the number of tools you have actually defined, and it uses `START_PRINT` if that is your macro's name.

The full text for the most tools Launchpad supports (16) is below, so you can see what it does, or use it directly. A tool line that doesn't apply to your slicer project (a tool number past the project's extruder count, or a tool the print doesn't use) is skipped by the slicer, so no edit is needed for a printer with fewer tools.

```
BT_PRINT_RESET
{if num_extruders > 0}{if is_extruder_used[0]}BT_SET_TOOL_INFO TOOL=0 INIT={nozzle_temperature_initial_layer[0]} RUN={nozzle_temperature[0]} TYPE='{filament_type[0]}'{endif}{endif}
{if num_extruders > 1}{if is_extruder_used[1]}BT_SET_TOOL_INFO TOOL=1 INIT={nozzle_temperature_initial_layer[1]} RUN={nozzle_temperature[1]} TYPE='{filament_type[1]}'{endif}{endif}
{if num_extruders > 2}{if is_extruder_used[2]}BT_SET_TOOL_INFO TOOL=2 INIT={nozzle_temperature_initial_layer[2]} RUN={nozzle_temperature[2]} TYPE='{filament_type[2]}'{endif}{endif}
{if num_extruders > 3}{if is_extruder_used[3]}BT_SET_TOOL_INFO TOOL=3 INIT={nozzle_temperature_initial_layer[3]} RUN={nozzle_temperature[3]} TYPE='{filament_type[3]}'{endif}{endif}
{if num_extruders > 4}{if is_extruder_used[4]}BT_SET_TOOL_INFO TOOL=4 INIT={nozzle_temperature_initial_layer[4]} RUN={nozzle_temperature[4]} TYPE='{filament_type[4]}'{endif}{endif}
{if num_extruders > 5}{if is_extruder_used[5]}BT_SET_TOOL_INFO TOOL=5 INIT={nozzle_temperature_initial_layer[5]} RUN={nozzle_temperature[5]} TYPE='{filament_type[5]}'{endif}{endif}
{if num_extruders > 6}{if is_extruder_used[6]}BT_SET_TOOL_INFO TOOL=6 INIT={nozzle_temperature_initial_layer[6]} RUN={nozzle_temperature[6]} TYPE='{filament_type[6]}'{endif}{endif}
{if num_extruders > 7}{if is_extruder_used[7]}BT_SET_TOOL_INFO TOOL=7 INIT={nozzle_temperature_initial_layer[7]} RUN={nozzle_temperature[7]} TYPE='{filament_type[7]}'{endif}{endif}
{if num_extruders > 8}{if is_extruder_used[8]}BT_SET_TOOL_INFO TOOL=8 INIT={nozzle_temperature_initial_layer[8]} RUN={nozzle_temperature[8]} TYPE='{filament_type[8]}'{endif}{endif}
{if num_extruders > 9}{if is_extruder_used[9]}BT_SET_TOOL_INFO TOOL=9 INIT={nozzle_temperature_initial_layer[9]} RUN={nozzle_temperature[9]} TYPE='{filament_type[9]}'{endif}{endif}
{if num_extruders > 10}{if is_extruder_used[10]}BT_SET_TOOL_INFO TOOL=10 INIT={nozzle_temperature_initial_layer[10]} RUN={nozzle_temperature[10]} TYPE='{filament_type[10]}'{endif}{endif}
{if num_extruders > 11}{if is_extruder_used[11]}BT_SET_TOOL_INFO TOOL=11 INIT={nozzle_temperature_initial_layer[11]} RUN={nozzle_temperature[11]} TYPE='{filament_type[11]}'{endif}{endif}
{if num_extruders > 12}{if is_extruder_used[12]}BT_SET_TOOL_INFO TOOL=12 INIT={nozzle_temperature_initial_layer[12]} RUN={nozzle_temperature[12]} TYPE='{filament_type[12]}'{endif}{endif}
{if num_extruders > 13}{if is_extruder_used[13]}BT_SET_TOOL_INFO TOOL=13 INIT={nozzle_temperature_initial_layer[13]} RUN={nozzle_temperature[13]} TYPE='{filament_type[13]}'{endif}{endif}
{if num_extruders > 14}{if is_extruder_used[14]}BT_SET_TOOL_INFO TOOL=14 INIT={nozzle_temperature_initial_layer[14]} RUN={nozzle_temperature[14]} TYPE='{filament_type[14]}'{endif}{endif}
{if num_extruders > 15}{if is_extruder_used[15]}BT_SET_TOOL_INFO TOOL=15 INIT={nozzle_temperature_initial_layer[15]} RUN={nozzle_temperature[15]} TYPE='{filament_type[15]}'{endif}{endif}
PRINT_START EXTRUDER={nozzle_temperature_initial_layer[initial_extruder]} BED={first_layer_bed_temperature[initial_extruder]} USED_TOOLS={is_extruder_used[0]},{is_extruder_used[1]},{is_extruder_used[2]},{is_extruder_used[3]},{is_extruder_used[4]},{is_extruder_used[5]},{is_extruder_used[6]},{is_extruder_used[7]},{is_extruder_used[8]},{is_extruder_used[9]},{is_extruder_used[10]},{is_extruder_used[11]},{is_extruder_used[12]},{is_extruder_used[13]},{is_extruder_used[14]},{is_extruder_used[15]} INITIAL_TOOL={initial_extruder}
```

Its order matters:

1. `BT_PRINT_RESET` clears the toolchanger's print state.
2. One `BT_SET_TOOL_INFO` line per tool the print uses, with its first-layer temperature, running temperature and filament type.
3. `PRINT_START EXTRUDER=… BED=… USED_TOOLS=… INITIAL_TOOL=…`:

| Value | Comes from the slicer's | Read by |
| :--- | :--- | :--- |
| `EXTRUDER` | first-layer nozzle temperature of the first tool | `M104` and `M109` |
| `BED` | first-layer bed temperature | `M190` |
| `USED_TOOLS` | one true or false for each tool the print uses | `BT_PRIME_TOOLS` |
| `INITIAL_TOOL` | the first tool of the print | `T<n>`, and the `T` on `M104` and `M109` |

If your start macro is `START_PRINT` and you added no alias, the text uses that name. Check that your macro reads `EXTRUDER` and `BED`, or add the alias (it can pass them on under the names your macro reads).

Put `PRINT_END` in the slicer's **Machine end G-code** (`END_PRINT` if that is your macro and you added no alias). An unknown name there leaves the heaters on and the tool mounted.

> **Warning: printing "By object" with more than one tool.** A tool change lifts Z only slightly (`z_safety_height`, 0.2 mm by default) before traveling to the dock. When objects are printed one at a time, a finished object can be much taller than the layer being printed, and the toolhead can hit it. The same applies to `BT_PRINT_END` if the last object printed is not the tallest. Print **By layer** when a print uses more than one tool.

The other OrcaSlicer printer settings for a toolchanger (change filament G-code, wipe tower, ooze prevention, travel) are not covered yet.
