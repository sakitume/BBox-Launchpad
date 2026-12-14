import os
import sys
import logging
import importlib

EXTRAS_DIR = os.path.dirname(__file__)
if EXTRAS_DIR not in sys.path:
    sys.path.append(EXTRAS_DIR)

import bbox_toolchanger_impl

class ToolMacroProxy:
    """Fake gcode_macro object Mainsail reads for per-tool color and active state.

    Registered as 'gcode_macro T0', 'gcode_macro T1', etc. so Mainsail's
    extruder panel finds it when it looks up gcode_macro {tool_name}.
    """
    def __init__(self, proxy, tool_index):
        self._proxy = proxy
        self._tool_index = tool_index

    def get_status(self, eventtime):
        try:
            status = self._proxy.impl.get_status(eventtime)
        except Exception:
            return {'active': False, 'color': '000000', 'colour': '000000'}

        colors = status.get('gate_color', [])
        current_tool = status.get('tool', -1)
        color = colors[self._tool_index] if self._tool_index < len(colors) else '000000'
        active = (current_tool == self._tool_index)
        return {'active': active, 'color': color, 'colour': color}


class BBoxToolChangerProxy:
    def __init__(self, config):
        self.config = config
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.impl = bbox_toolchanger_impl.ToolLogic(self.printer, config)
        
        # idle_timeout: "printing" resets the print's streak counter; "ready" saves the tool
        # change counts a paused or canceled print left in memory. Both handlers are the
        # proxy's and delegate to self.impl: Klipper can't unregister a handler, so one bound
        # to the impl would keep running the first instance's code after every BT_RELOAD.
        self.printer.register_event_handler("idle_timeout:printing", self._handle_idle_printing)
        self.printer.register_event_handler("idle_timeout:ready", self._handle_idle_ready)

        # Re-run sync_and_init_arrays once Klipper signals all objects are ready.
        # The first attempt in ToolLogic.__init__ silently fails on cold start
        # because save_variables is not yet initialized at extension load time.
        self.printer.register_event_handler("klippy:ready", self._handle_klippy_ready)

        # Z switch modes. Both handlers live here rather
        # than in the impl because Klipper can't unregister an event handler: one
        # registered by the impl would keep firing from the stale instance after every
        # BT_RELOAD. They delegate to self.impl, so the logic still hot-reloads.
        self.printer.register_event_handler("klippy:connect", self._handle_z_guards_connect)
        self.printer.register_event_handler("homing:home_rails_end", self._handle_home_rails_end)
        # Original handlers of the probe commands wrapped by the Z switch guards.
        self._z_guarded = {}

        # Register commands
        self.gcode.register_command("BT_TEST_TOOL", self.cmd_TEST_TOOL, 
                                    desc="Tests load/unloading of the specified tool (TOOL) for the specified number of times (COUNT)")
        self.gcode.register_command("BT_TEST_CYCLE", self.cmd_TEST_CYCLE, 
                                    desc="Cycles through all tools COUNT number of times. If SQUARE is provided performs a trace square at the specified speed after each tool change.")
        self.gcode.register_command("BT_TEST_CHANGE", self.cmd_BT_TEST_CHANGE,
                                    desc="One physical tool change for the cycle-test dialog; fails the command when the change fails. Usage: BT_TEST_CHANGE TOOL=N|-1 [SQUARE=<mm/min>] [MARGIN=<mm>]")
        self.gcode.register_command("BT_CHANGE_TOOL", self.cmd_CHANGE_TOOL, 
                                    desc="Change to tool specified by parameter TOOL. If TOOL is -1 then unload current tool if any")
        self.gcode.register_command("BT_LOAD_TOOL", self.cmd_LOAD_TOOL, 
                                    desc="Load the tool specified by paramer TOOL. Toolhead must be empty or this will fail")
        self.gcode.register_command("BT_UNLOAD_TOOL", self.cmd_UNLOAD_TOOL, 
                                    desc="Unload the current tool. Toolhead must have a tool inserted or this will fail")
        self.gcode.register_command("BT_RELOAD", self.cmd_RELOAD, 
                                    desc="Hot-reload logic from bbox_toolchanger_impl.py")
        self.gcode.register_command("BT_FORCE_TOOL_STATE", self.cmd_FORCE_TOOL_STATE, 
                                    desc="Manually set toolchanger state (TOOL=<n>, -1 = empty; T= also accepted)")
        self.gcode.register_command("BT_STATS", self.cmd_BT_STATS,
                                    desc="Display toolchanger stats")
        self.gcode.register_command("BT_SAVE_TOOL_OFFSET", self.cmd_BT_SAVE_TOOL_OFFSET,
                                    desc="Save X/Y offset for a physical tool. Usage: BT_SAVE_TOOL_OFFSET TOOL=1 X=0.640 Y=-0.740")
        self.gcode.register_command("BT_SAVE_TOOL_EDDY_BASELINE", self.cmd_BT_SAVE_TOOL_EDDY_BASELINE,
                                    desc="Save a tool's eddy offset vs T0 as its hybrid baseline. Usage: BT_SAVE_TOOL_EDDY_BASELINE TOOL=1 X=0.5385 Y=0.5089")
        self.gcode.register_command("BT_CALIBRATE_DOCK", self.cmd_BT_CALIBRATE_DOCK,
                                    desc="Capture dock bay position. Run after M84 + manual carriage positioning. Usage: BT_CALIBRATE_DOCK TOOL=N [TEST=1] [AUTO=1,2,4]")
        self.gcode.register_command("BT_FLUSH_STATS", self.cmd_BT_FLUSH_STATS,
                                    desc="Flush deferred toolchange stats to disk")
        self.gcode.register_command("BT_CHECK_CONFIG", self.cmd_BT_CHECK_CONFIG,
                                    desc="Report discovered extruder heaters, auto-managed bt_* heater fans, and any config problems")
        self.gcode.register_command("BT_CONFIG_WRITE", self.cmd_BT_CONFIG_WRITE,
                                    desc="Setup page writer: apply a batch of validated settings to bt_config files. Usage: BT_CONFIG_WRITE DATA=<base64 JSON>. Nothing is written unless every value passes.")
        self.gcode.register_command("BT_EXPORT_SETTINGS", self.cmd_BT_EXPORT_SETTINGS,
                                    desc="Write every user-chosen BBox Launchpad setting to bt_config/bt_settings_export.json (read-only; changes no config). Usage: BT_EXPORT_SETTINGS [NAME=<printer name>]")
        self.gcode.register_command("BT_IMPORT_SETTINGS", self.cmd_BT_IMPORT_SETTINGS,
                                    desc="Restore the settings of a BT_EXPORT_SETTINGS bundle. Everything the files accept is written in one all-or-nothing change; the rest is listed with the reason. Usage: BT_IMPORT_SETTINGS [FILE=<bundle>] [DRY_RUN=1] [SECTIONS=<parts>] [APPLY_SAVED=all|z_offset,position_endstop,pid] (restart needed)")
        self.gcode.register_command("BT_TEST_FAN", self.cmd_BT_TEST_FAN,
                                    desc="Spin bt_* heater fans with no heat, to check wiring. Usage: BT_TEST_FAN [TOOL=N | FAN=name] [SPEED=1.0] [DURATION=5] [STOP=1]")
        self.gcode.register_command("BT_HEATER_TEST", self.cmd_BT_HEATER_TEST,
                                    desc="Heat one tool to 60C and check its sensor rises and no other tool's does. Usage: BT_HEATER_TEST TOOL=N [SKIP=1] [STOP=1]")
        self.gcode.register_command("BT_SENSOR_BYPASS", self.cmd_BT_SENSOR_BYPASS,
                                    desc="Test without temperature sensors: turn the marked min_temp -273 block in bt_customize.cfg on or off. Usage: BT_SENSOR_BYPASS ENABLE=1|0 (restart needed)")
        self.gcode.register_command("BT_TOOL_PROTECTION", self.cmd_BT_TOOL_PROTECTION,
                                    desc="Turn Klipper's sensor protection on or off for one tool (T1 and up). Turning it on is refused while the sensor reads outside its limits. Usage: BT_TOOL_PROTECTION TOOL=n ENABLE=1|0 [PREVIEW=1] (restart needed)")
        self.gcode.register_command("BT_MIGRATE_TOOLS", self.cmd_BT_MIGRATE_TOOLS,
                                    desc="Move [extruderN], their multi_pin heaters, bt_* heater fans and verify_heater sections into bt_config/bt_tools.cfg. Usage: BT_MIGRATE_TOOLS [PREVIEW=1]")
        self.gcode.register_command("ZPROBE_TOOL_OFFSET", self.cmd_ZPROBE_TOOL_OFFSET,
                                    desc="Probe Z position of calibration switch on bed. Stores result in last_zprobe. Requires bt_zprobe.cfg.")

        self.gcode.register_command("BT_HOME_Z", self.cmd_BT_HOME_Z,
                                    desc="Home Z (G28 Z). Call from [homing_override] in place of G28 Z")
        self.gcode.register_command("BT_SAFE_Z_LIFT", self.cmd_BT_SAFE_Z_LIFT,
                                    desc="Raise Z before homing, like [safe_z_home] z_hop, without [force_move]. Call from [homing_override]. Usage: BT_SAFE_Z_LIFT HEIGHT=<mm> [SPEED=<mm/s>]")
        self.gcode.register_command("BT_REFINE_Z", self.cmd_BT_REFINE_Z,
                                    desc="Max-Z printers with a [probe] switch: correct Z by probing the switch at z_switch_x/y (call from PRINT_START after G28)")
        self.gcode.register_command("BT_CALIBRATE_Z_SWITCH", self.cmd_BT_CALIBRATE_Z_SWITCH,
                                    desc="Measure the [probe] switch's trigger height against a T0 paper test and set [probe] z_offset")
        self.gcode.register_command("BT_SAVE_Z_ENDSTOP", self.cmd_BT_SAVE_Z_ENDSTOP,
                                    desc="Stage [stepper_z] position_endstop for SAVE_CONFIG (max-endstop tuning from BT_REFINE_Z). Usage: BT_SAVE_Z_ENDSTOP VALUE=184.733")

        self.gcode.register_command("BT_SET_GATE_MAP", self.cmd_BT_SET_GATE_MAP,
                                    desc="BBox: update gate colors/material/name/temp")
        self.gcode.register_command("BT_SET_TOOL_MAP", self.cmd_BT_SET_TOOL_MAP,
                                    desc="BBox: update virtual-to-physical tool map")

        # Auto-register T0…T(N-1) based on x_locs length so adding a bay automatically
        # creates the corresponding T command after a restart — no bt_tools.cfg needed.
        var_macro = self.printer.lookup_object('gcode_macro _BT_VARIABLES')
        n_tools = len(var_macro.variables.get('x_locs', []))
        self._register_tool_commands(n_tools)

        # Register fake gcode_macro T0…TN objects so Mainsail's extruder panel
        # can read per-tool color and active state without real gcode_macro defs.
        self._tool_macro_proxies = []
        for i in range(n_tools):
            macro_proxy = ToolMacroProxy(self, i)
            self._tool_macro_proxies.append(macro_proxy)
            try:
                self.printer.add_object(f'gcode_macro T{i}', macro_proxy)
            except Exception as e:
                logging.warning(f"[BBox] Could not register gcode_macro T{i}: {e}")

    def _register_tool_commands(self, n_tools):
        for i in range(n_tools):
            def make_handler(tool_idx):
                def handler(gcmd):
                    self.gcode.run_script_from_command(f'BT_CHANGE_TOOL TOOL={tool_idx}')
                return handler
            self.gcode.register_command(
                f'T{i}',
                make_handler(i),
                desc=f'Select tool {i}'
            )

    def _handle_klippy_ready(self):
        """Called by Klipper once all objects (incl. save_variables) are ready.
        Re-runs sync_and_init_arrays so saved colors/maps are loaded from disk.
        """
        try:
            self.impl.sync_and_init_arrays()
        except Exception as e:
            logging.exception("BBox sync_and_init_arrays on klippy:ready failed")
            self.gcode.respond_info(f"[BBOX] WARNING: failed to load saved colors/map: {e}")

    def _handle_idle_printing(self, print_time):
        self.impl._handle_print_start(print_time)

    def _handle_idle_ready(self, print_time):
        # Raised from inside a Klipper timer: an exception here would shut Klipper down.
        try:
            self.impl.handle_idle_ready(print_time)
        except Exception:
            logging.exception("BBox: idle_timeout:ready handler failed")

    # --- Z switch modes ---------------------------------------------------
    # Unlike the other commands here, these must not swallow errors: they guard
    # homing and PRINT_START, and the macro that called them has to stop when they
    # refuse. Klipper turns any exception that isn't a command_error into a
    # firmware shutdown, so unexpected ones are converted rather than re-raised.

    def _run_strict(self, func, gcmd):
        try:
            func(gcmd)
        except self.printer.command_error:
            raise
        except Exception as e:
            logging.exception("BBox: %s failed", gcmd.get_command())
            raise gcmd.error("BBox Launchpad internal error in %s: %s" % (gcmd.get_command(), e))

    def cmd_BT_HOME_Z(self, gcmd):
        self._run_strict(self.impl.BT_HOME_Z, gcmd)

    def cmd_BT_SAFE_Z_LIFT(self, gcmd):
        self._run_strict(self.impl.BT_SAFE_Z_LIFT, gcmd)

    def cmd_BT_REFINE_Z(self, gcmd):
        self._run_strict(self.impl.BT_REFINE_Z, gcmd)

    def cmd_BT_CALIBRATE_Z_SWITCH(self, gcmd):
        self._run_strict(self.impl.BT_CALIBRATE_Z_SWITCH, gcmd)

    def cmd_BT_SAVE_Z_ENDSTOP(self, gcmd):
        self._run_strict(self.impl.BT_SAVE_Z_ENDSTOP, gcmd)

    def _handle_z_guards_connect(self):
        """Wrap the probing commands so none of them can drive the bed into a mounted
        nozzle. Only on printers using a Z switch mode; on any other printer this does
        nothing, so their probe commands are untouched. Done in Python rather than with
        a .cfg rename_existing, which fails config load on a printer lacking the command.
        A user macro that renames one of these commands still ends up guarded,
        whichever klippy:connect handler happens to run first."""
        try:
            names = self.impl.z_guarded_commands()
        except Exception:
            logging.exception("BBox: Z switch guard setup failed")
            return
        for name in names:
            orig = self.gcode.register_command(name, None)
            if orig is None:
                continue
            self._z_guarded[name] = orig
            self.gcode.register_command(name, self._make_z_guard(name, orig),
                                        desc="(BBox tool-guarded) " + name)
            logging.info("BBox: %s is now guarded against a mounted tool", name)

    def _make_z_guard(self, name, orig):
        def handler(gcmd):
            self._run_strict(lambda g: self.impl.z_guard_probe_command(name, g), gcmd)
            orig(gcmd)
        return handler

    def _handle_home_rails_end(self, homing_state, rails):
        try:
            self.impl.handle_home_rails_end(homing_state, rails)
        except Exception:
            logging.exception("BBox: home_rails_end handler failed")

    def cmd_BT_STATS(self, gcmd):
        self.impl.BT_STATS(gcmd)

    def cmd_BT_SAVE_TOOL_OFFSET(self, gcmd):
        # Strict, not log_exception: a refused or failed run must fail the call, so the sidecar, a
        # macro or bbox_eddy_calibrate does not carry on as if it had worked.
        self._run_strict(self.impl.BT_SAVE_TOOL_OFFSET, gcmd)

    def cmd_BT_SAVE_TOOL_EDDY_BASELINE(self, gcmd):
        self._run_strict(self.impl.BT_SAVE_TOOL_EDDY_BASELINE, gcmd)

    def cmd_BT_CALIBRATE_DOCK(self, gcmd):
        self._run_strict(self.impl.BT_CALIBRATE_DOCK, gcmd)

    def cmd_BT_FLUSH_STATS(self, gcmd):
        self.impl.BT_FLUSH_STATS(gcmd)

    def cmd_BT_CHECK_CONFIG(self, gcmd):
        # Deliberately still swallowing:
        # eleven Setup pages call this as a background refresh and two of them have no catch.
        try:
            self.impl.BT_CHECK_CONFIG(gcmd)
        except Exception as e:
            self.log_exception(e)

    def cmd_BT_CONFIG_WRITE(self, gcmd):
        # Strict, not log_exception: the sidecar needs the command to fail so Klipper's
        # message reaches the Setup page, and a refused write must say so.
        self._run_strict(self.impl.BT_CONFIG_WRITE, gcmd)

    def cmd_BT_EXPORT_SETTINGS(self, gcmd):
        self._run_strict(self.impl.BT_EXPORT_SETTINGS, gcmd)

    def cmd_BT_IMPORT_SETTINGS(self, gcmd):
        self._run_strict(self.impl.BT_IMPORT_SETTINGS, gcmd)

    def cmd_BT_HEATER_TEST(self, gcmd):
        self._run_strict(self.impl.BT_HEATER_TEST, gcmd)

    def cmd_BT_SENSOR_BYPASS(self, gcmd):
        self._run_strict(self.impl.BT_SENSOR_BYPASS, gcmd)

    def cmd_BT_TOOL_PROTECTION(self, gcmd):
        self._run_strict(self.impl.BT_TOOL_PROTECTION, gcmd)

    def cmd_BT_MIGRATE_TOOLS(self, gcmd):
        self._run_strict(self.impl.BT_MIGRATE_TOOLS, gcmd)

    def cmd_BT_TEST_FAN(self, gcmd):
        self._run_strict(self.impl.BT_TEST_FAN, gcmd)

    def cmd_ZPROBE_TOOL_OFFSET(self, gcmd):
        self._run_strict(self.impl.ZPROBE_TOOL_OFFSET, gcmd)

    def cmd_FORCE_TOOL_STATE(self, gcmd):
        self.impl.BT_FORCE_TOOL_STATE(gcmd)                                    

    # The five tool-change commands below fail the G-code call when a change fails.
    # A swallowed error made Moonraker, the
    # sidecar and any calling macro see success: a slicer's T<n> went on with the wrong tool.
    # A raise from a print line ends the print; BT_CHANGE_TOOL turns a failed change in a print
    # into a PAUSE itself, so only what it chooses to raise gets this far.
    def cmd_TEST_TOOL(self, gcmd):
        self._run_strict(self.impl.BT_TEST_TOOL, gcmd)

    def cmd_TEST_CYCLE(self, gcmd):
        self._run_strict(self.impl.BT_TEST_CYCLE, gcmd)

    def cmd_BT_TEST_CHANGE(self, gcmd):
        self._run_strict(self.impl.BT_TEST_CHANGE, gcmd)

    def cmd_CHANGE_TOOL(self, gcmd):
        self._run_strict(self.impl.BT_CHANGE_TOOL, gcmd)

    def cmd_LOAD_TOOL(self, gcmd):
        self._run_strict(self.impl.BT_LOAD_TOOL, gcmd)

    def cmd_UNLOAD_TOOL(self, gcmd):
        self._run_strict(self.impl.BT_UNLOAD_TOOL, gcmd)

    def cmd_RELOAD(self, gcmd):
        global bbox_toolchanger_impl
        try:
            self.impl.cleanup()
            importlib.reload(bbox_toolchanger_impl)
            self.impl = bbox_toolchanger_impl.ToolLogic(self.printer, self.config)
            gcmd.respond_info("✓ BBox toolchanger logic reloaded")
        except Exception as e:
            logging.exception("BBox toolchanger reload failed")
            gcmd.respond_info(f"CRITICAL: Reload failed! {str(e)}")
        
    def get_status(self, eventtime):
        return self.impl.get_status(eventtime)

    def cmd_BT_SET_GATE_MAP(self, gcmd):
        self.impl.BT_SET_GATE_MAP(gcmd)

    def cmd_BT_SET_TOOL_MAP(self, gcmd):
        self.impl.BT_SET_TOOL_MAP(gcmd)

    def log_exception(self, e):
        errStr = f"!! Toolchanger Error: {str(e)}"
        logging.exception(errStr)
        self.gcode.respond_info(errStr)

def load_config(config):
    return BBoxToolChangerProxy(config)