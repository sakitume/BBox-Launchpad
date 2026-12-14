import ast
import base64
import difflib
import hashlib
import time
import re
import sys
import json
import inspect
import os
import fnmatch
import glob
import logging
import math
import stat
import socket
import configparser
import contextlib

# Machine-written calibration data lives in its own file so bt_customize.cfg
# stays purely hand-edited. printer.cfg includes it *after* bt_customize.cfg
# via a glob (`[include bt_config/bt_tool_offsets*.cfg]`) - Klipper treats a
# plain missing include as fatal but silently tolerates a glob that matches
# nothing (configfile.py: `if not include_filenames and not glob.has_magic(...)`),
# which is what lets the file be created on demand rather than pre-shipped.
BT_TOOL_OFFSETS_FILENAME = 'bt_tool_offsets.cfg'

# Prefix stamped onto a tool_eddy_synced date when its paired XY offset is
# rewritten by something other than an eddy sync (a camera pass, a manual save).
# The measurement is still there and still worth showing, but the correction
# derived from it is no longer valid - see _save_offset_and_baseline.
BT_STALE_PREFIX = 'stale:'

BT_TOOL_OFFSETS_HEADER = '''# BBox Toolchanger - machine-written tool offset data.
#
# Created and maintained by BT_SAVE_TOOL_OFFSET / BT_SAVE_TOOL_EDDY_BASELINE.
# printer.cfg includes this file *after* bt_customize.cfg, so any variable set
# here overrides the same variable there. Keep hand-edited configuration in
# bt_customize.cfg and let this file hold only calibration results.
#
# variable_tool_offset_N:  [x, y, z] - the current effective offset for tool N.
# variable_tool_eddy_N:    [dx, dy]  - tool N's eddy offset vs T0 at the last
#                                      accepted sync (the camera+eddy baseline).
# variable_tool_eddy_z_N:  [contrast_hz, standoff_mm, far_gap_mm, rel_hz] - tool
#                                      N's eddy Z baseline, or [] if never captured.
#                                      A raw sensor reading, not a distance; stored
#                                      with the geometry it was taken at, without
#                                      which it means nothing. rel_hz is the
#                                      drift-corrected value the proposal actually
#                                      uses: contrast minus T0's contrast
#                                      interpolated to this tool's own measurement
#                                      time in the same round. Three-element
#                                      baselines predate bracketing and are refused,
#                                      not silently reused. See bt_base.cfg.
# variable_tool_eddy_synced: ISO date per tool, '' = no XY baseline captured.
# variable_tool_eddy_z_synced: the same for the Z baseline. Separate, because the
#                                      two halves pair with different instruments
#                                      (camera vs Z probe) and are invalidated by
#                                      different writes.
#
# Safe to delete: offsets fall back to bt_customize.cfg / [0, 0, 0] and can be
# recalibrated.

[gcode_macro _BT_VARIABLES]
'''

# Matches 'extruder' and 'extruder1'..'extruder99', but not heater_bed,
# chamber heaters, or any heater_generic.
_BT_EXTRUDER_RE = re.compile(r'^extruder\d*$')

# A dedicated per-tool hotend fan: [heater_fan bt_tool_fan_N] is driven only by
# tool N's heater, as opposed to the shared bt_* fans that watch every extruder.
_BT_TOOL_FAN_RE = re.compile(r'^bt_tool_fan_(\d+)$')

# Bounds for BT_TEST_FAN, so a typo can't leave a fan running indefinitely.
_BT_FAN_TEST_MAX_DURATION = 60.0


def _tool_fan_heater(n):
    """Heater a bt_tool_fan_N belongs to. Tool 0's heater is plain 'extruder'."""
    return 'extruder' if n == 0 else 'extruder%d' % (n,)

# Z switch modes. Worked out from the config, never
# stored, so the mode is only ever written in one place: [stepper_z] endstop_pin.
BT_Z_MODE_PLAIN = 'plain'          # no [probe]: today's behavior, everything inert
BT_Z_MODE_REFINE = 'max_refine'    # Z homes to max; BT_REFINE_Z fine-tunes
# z_mode() never returns BT_Z_MODE_MIN. It is kept for a proxy loaded before that mode was
# removed: its home_rails_begin handler reads it on every homing move, so without the name a
# BT_RELOAD that skipped the service restart would make every G28 fail.
BT_Z_MODE_MIN = 'min_switch'

# z_switch_mode values. The on-value is the name of the one mode it turns on;
# 'auto' is its old name and still means exactly the same.
BT_Z_SWITCH_ON = 'max_refine'
_BT_Z_SWITCH_OLD_ON = 'auto'

# Probing commands wrapped with the tool-presence guard in a Z switch mode, and
# what a *known* mounted tool does to each. BED_MESH_CALIBRATE is routinely part of
# PRINT_START, so it unloads the tool itself; the rest are manual diagnostics, where
# moving a tool without being asked would be a surprise.
_BT_Z_GUARD_UNLOADS = ('BED_MESH_CALIBRATE',)
_BT_Z_GUARD_ERRORS = ('PROBE', 'PROBE_ACCURACY', 'PROBE_CALIBRATE',
                      'SCREWS_TILT_CALCULATE', 'Z_TILT_ADJUST', 'QUAD_GANTRY_LEVEL')

# Placeholder for z_switch_x/y in bt_base.cfg, far outside any machine's travel
# (the same convention as x_locs / dock_y), so an unedited value is caught.
_BT_Z_SWITCH_PLACEHOLDER = 10000


def _bt_is_probe_pin(pin):
    """True for an endstop_pin naming a probe virtual endstop, e.g.
    'probe:z_virtual_endstop'. Pull-up/invert/pull-down modifiers are ignored."""
    return str(pin or '').strip().lstrip('^~!').strip().startswith('probe:')

# Options never copied from [extruder] down to [extruder1]..[extruderN].
#
# T1+ are heater-only extruders with no stepper of their own. Klipper only builds
# an ExtruderStepper when step_pin/dir_pin/rotation_distance is present
# (kinematics/extruder.py), so any stepper-owned option copied onto a heater-only
# section would go unread - and Klipper refuses to start on an unread option
# ("Option 'x' is not valid in section 'extruder1'"). Pins and gcode_id are
# excluded because they identify a specific tool.
#
# Note 'pressure_advance_smooth_time' is listed explicitly rather than matched as
# a *_smooth_time pattern: the heater's own 'smooth_time' is a different option
# that we do want to inherit.
_BT_NO_INHERIT = frozenset([
    # per-tool identity
    'heater_pin', 'sensor_pin', 'gcode_id',
    # stepper.PrinterStepper
    'step_pin', 'dir_pin', 'enable_pin', 'endstop_pin',
    'microsteps', 'rotation_distance', 'gear_ratio',
    'full_steps_per_rotation', 'step_pulse_duration',
    'position_endstop', 'position_min', 'position_max',
    'homing_speed', 'homing_positive_dir',
    # kinematics.extruder.ExtruderStepper
    'pressure_advance', 'pressure_advance_smooth_time',
])


# --- Configurator writer -----------------------------------------------------------
#
# BT_CONFIG_WRITE is the one door through which the sidecar's Setup pages change
# config files. Everything it may touch is listed here; anything not listed is refused.
# The sidecar's configurator/settings.json mirrors the *enforced* limits below (a test
# compares the two), so the UI can block a bad value before it is sent while this
# table stays the authority.

BT_ROLLBACK_MANIFEST_NAME = 'bt_config_rollback.json'
BT_ROLLBACK_CLEAR_DELAY = 60.0       # healthy seconds after klippy:ready
BT_MAX_TOOLS = 16                    # t0..t15_target in bt_base.cfg; keep in step
BT_XLOCS_PLACEHOLDER = 10000         # same convention as bt_base.cfg's x_locs / dock_y
BT_MAX_YUDX_RETRACT = 12             # retract_during_dock ceiling for the YUDX type
# The toolchanger types, in the order the Setup pages offer them. '' (the shipped
# default) is "not chosen": nothing may dock or pick up a tool. The type picks the built-in
# dock motion in bt_base.cfg's _BT_DO_LOAD_TOOL / _BT_DO_UNLOAD_TOOL.
BT_TOOLCHANGER_TYPES = ('bbox', 'yudx', 'cxchanger', 'custom')
_BT_TYPE_NAMES = {'bbox': 'BBox Rocket', 'yudx': 'YUDX', 'cxchanger': 'CxChanger',
                  'custom': 'Custom'}
_BT_BUILT_IN_MOTION = frozenset(['bbox', 'yudx', 'cxchanger'])   # all but your own macros
BT_DOCK_SIDES = ('min_y', 'max_y')   # which side of Y the docks are on; '' = not answered
BT_FAN_LOCATIONS = ('toolhead', 'on_tool')   # where the hotend fans are; '' = not answered
# How the warning about a user's own fan on T0's heater ends, by the answered fan location.
_BT_STOCK_FAN_ADVICE = {
    'toolhead': 'The Hotend Tools tab can convert it to the toolhead fan or to a dock fan.',
    'on_tool': "The Hotend Tools tab can convert it to the fan for all tools or to one tool's fan.",
    '': 'Say where your fans are on the Hotend Tools tab, which can then convert it.',
}

_BT_COOLING_NOT_SET_UP = (
    "  WARNING: BBox Launchpad couldn't tell how your hotends are cooled. Whether the fans are on "
    "the toolhead, on each tool or at the docks, set them up on the Hotend Tools tab.")
_BT_SIDE_NAMES = {'min_y': 'Y min', 'max_y': 'Y max'}
_BT_NO_TYPE_REFUSAL = ("Choose your toolchanger type first (Setup > Toolchanger). No tool "
                       "was moved.")
# Retired settings. A line left in a user's file is ignored: never exported, and
# skipped with a note on import.
_BT_RETIRED_VARS = frozenset(['dock_sequence'])
_BT_RETIRED_VAR_NOTE = ("The old dock motion setting in this file is no longer used. Choose "
                        "your toolchanger type on the Toolchanger tab.")
# Klipper's own header (configfile.py), not the shorthand "#*# <--- SAVE_CONFIG": the
# autosave block starts at the first line that begins with this exact text.
_BT_SAVE_CONFIG_MARKER = '#*# <---------------------- SAVE_CONFIG ---------------------->'


class BTConfigError(Exception):
    """A BT_CONFIG_WRITE request that was refused. The message names the setting."""


class BTPinConflict(BTConfigError):
    """A request refused for a pin: used twice, or on a chip the config doesn't have.
    `sections` names the sections involved, the one being written first, so the importer
    can tell which of its items to leave out."""

    def __init__(self, message, sections):
        super(BTPinConflict, self).__init__(message)
        self.sections = tuple(sections)


def _bt_spec(kind, **kw):
    kw['kind'] = kind
    return kw


# kind: 'int' | 'float' | 'flag' (0 or 1) | 'enum' | 'macro' (a macro name or '').
# min / max are inclusive, min_open is a strict lower bound. restart: the value is read
# once at klippy:connect, so it is written to the file only and never applied live.
# target: 'customize' = bt_customize.cfg, 'prime' = wherever the include walker finds
# the macro (the user-owned bt_prime_tools.cfg).
_BT_V = '_BT_VARIABLES'
_BT_CONFIG_VARS = {
    (_BT_V, 'feed_fast'):    _bt_spec('int', min=60, comment='mm_s'),
    (_BT_V, 'feed_slow'):    _bt_spec('int', min=60, comment='mm_s'),
    (_BT_V, 'travel_spd'):   _bt_spec('int', min=60, comment='mm_s'),
    (_BT_V, 'accel_toolchange'): _bt_spec('int', min_open=0),
    (_BT_V, 'z_safety_height'):  _bt_spec('float', min=0),
    (_BT_V, 'restore_after_toolchange_x'): _bt_spec('flag'),
    (_BT_V, 'restore_after_toolchange_y'): _bt_spec('flag'),
    (_BT_V, 'restore_after_toolchange_z'): _bt_spec('flag'),
    (_BT_V, 'fan_scale'):    _bt_spec('float', min_open=0, max=1),
    (_BT_V, 'toolchanger_type'): _bt_spec('enum', choices=('',) + BT_TOOLCHANGER_TYPES),
    (_BT_V, 'dock_side'): _bt_spec('enum', choices=('',) + BT_DOCK_SIDES),
    (_BT_V, 'dock_custom_load'):   _bt_spec('macro'),
    (_BT_V, 'dock_custom_unload'): _bt_spec('macro'),
    # retract <= 12 under YUDX and delta < retract are cross-field rules,
    # checked against the merged state in _cfg_check_cross_fields.
    (_BT_V, 'retract_during_dock'):        _bt_spec('float', min=0),
    (_BT_V, 'unretract_during_dock_delta'): _bt_spec('float', min=0),
    (_BT_V, 'unretract_over_nozzle_stop'): _bt_spec('flag'),
    (_BT_V, 'method0_retract_length'):     _bt_spec('float', min=0),
    (_BT_V, 'method0_unretract_length'):   _bt_spec('float', min=0),
    (_BT_V, 'dock_safe_y'):  _bt_spec('float', nonzero=True),
    (_BT_V, 'dock_dodge_y'): _bt_spec('float'),
    (_BT_V, 'dock_shift_x'): _bt_spec('float'),
    (_BT_V, 'dock_pitch_x'): _bt_spec('float', nonzero=True),
    (_BT_V, 'tool_detect'):  _bt_spec('enum', choices=('sensor', 'none')),
    (_BT_V, 'z_switch_mode'): _bt_spec('enum', choices=('off', BT_Z_SWITCH_ON), restart=True),
    # "within travel" is added with the Z switch wizard.
    (_BT_V, 'z_switch_x'): _bt_spec('float'),
    (_BT_V, 'z_switch_y'): _bt_spec('float'),
    (_BT_V, 'idle_park_z'): _bt_spec('enum', choices=('home', 'none')),
    (_BT_V, 'hotend_fan_location'): _bt_spec('enum', choices=('',) + BT_FAN_LOCATIONS),
    (_BT_V, 'toolhead_fan_external'): _bt_spec('flag'),
    (_BT_V, 'docked_fan_external'): _bt_spec('flag'),
    # The user's ticked statement that their own [homing_override] homes Y before X.
    (_BT_V, 'homing_y_first_confirmed'): _bt_spec('flag'),
}
for _n in ('x_min', 'x_max', 'y_min', 'y_max', 'speed', 'min_temp'):
    _BT_CONFIG_VARS[('_BT_WIPE_VARIABLES', _n)] = _bt_spec('float', target='customize')
_BT_CONFIG_VARS[('_BT_WIPE_VARIABLES', 'enabled')] = _bt_spec('flag', target='customize')
_BT_CONFIG_VARS[('_BT_WIPE_VARIABLES', 'passes')] = _bt_spec('int', target='customize')
for _n in ('probe_x', 'probe_y', 'travel_z', 'calibrate_temp'):
    _BT_CONFIG_VARS[('_BT_NOZZLE_PROBE_VARIABLES', _n)] = _bt_spec('float', target='customize')
# How the nozzle moves around the probe (a bigger ball needs a bigger spread) and how it samples.
# Limits keep a typo from sending the nozzle somewhere silly: they are not tuning advice.
_BT_NP = '_BT_NOZZLE_PROBE_VARIABLES'
_BT_CONFIG_VARS[(_BT_NP, 'spread')] = _bt_spec('float', min_open=0, max=30, target='customize')
_BT_CONFIG_VARS[(_BT_NP, 'lower_z')] = _bt_spec('float', min=0, max=5, target='customize')
_BT_CONFIG_VARS[(_BT_NP, 'lift_z')] = _bt_spec('float', min_open=0, max=10, target='customize')
_BT_CONFIG_VARS[(_BT_NP, 'final_lift_z')] = _bt_spec('float', min=0, max=30, target='customize')
_BT_CONFIG_VARS[(_BT_NP, 'travel_speed')] = _bt_spec('float', min_open=0, max=200, target='customize')
_BT_CONFIG_VARS[(_BT_NP, 'speed')] = _bt_spec('float', min_open=0, max=10, target='customize')
_BT_CONFIG_VARS[(_BT_NP, 'lift_speed')] = _bt_spec('float', min_open=0, max=50, target='customize')
_BT_CONFIG_VARS[(_BT_NP, 'samples')] = _bt_spec('int', min=1, max=20, target='customize')
_BT_CONFIG_VARS[(_BT_NP, 'samples_tolerance')] = _bt_spec('float', min=0, max=1, target='customize')
_BT_CONFIG_VARS[(_BT_NP, 'samples_tolerance_retries')] = _bt_spec('int', min=0, max=20, target='customize')
_BT_CONFIG_VARS[(_BT_NP, 'samples_median')] = _bt_spec('flag', target='customize')
del _BT_NP
for _n in ('start_x', 'max_x', 'purge_y', 'row_step_y', 'park_x', 'park_y', 'park_z'):
    _BT_CONFIG_VARS[('_BT_PRIME_VARIABLES', _n)] = _bt_spec('float', target='prime')
_BT_CONFIG_VARS[('_BT_PRIME_VARIABLES', 'enabled')] = _bt_spec('flag', target='prime')
# The purge line itself (bt_prime_tools.cfg). Set by hand today; allow-listed so
# BT_IMPORT_SETTINGS can restore them. The limits only stop a silly value
# (a typo of 10x), they are not tuning advice; BT_CHECK_CONFIG still checks the geometry.
_BT_PRIME = '_BT_PRIME_VARIABLES'
_BT_CONFIG_VARS[(_BT_PRIME, 'extrude_amt')] = _bt_spec(
    'float', min_open=0, max=200, target='prime')
_BT_CONFIG_VARS[(_BT_PRIME, 'fallback_temp')] = _bt_spec(
    'float', min=100, max=400, target='prime')
_BT_CONFIG_VARS[(_BT_PRIME, 'gap')] = _bt_spec('float', min=0, max=200, target='prime')
_BT_CONFIG_VARS[(_BT_PRIME, 'line_length')] = _bt_spec(
    'float', min_open=0, max=500, target='prime')
_BT_CONFIG_VARS[(_BT_PRIME, 'wipe_dist')] = _bt_spec('float', min=0, max=100, target='prime')
del _BT_PRIME
del _n
for _spec in _BT_CONFIG_VARS.values():
    _spec.setdefault('target', 'customize')
del _spec

_BT_MACRO_NAME_RE = re.compile(r'^[A-Za-z_][A-Za-z0-9_]*$')


def _bt_coerce_var(macro, name, value):
    """Validate `value` against the allow-list entry for (macro, name) and return it as
    the Python value that will be written. Raises BTConfigError naming the setting."""
    spec = _BT_CONFIG_VARS.get((macro, name))
    if spec is None:
        raise BTConfigError(
            "%s.%s is not a setting the configurator may write. (x_locs, dock_y and the "
            "tool offsets are written only by calibration.)" % (macro, name))
    kind = spec['kind']
    if kind == 'enum':
        if not isinstance(value, str) or value not in spec['choices']:
            raise BTConfigError("%s: must be one of %s (got %r)" % (
                name, ", ".join(repr(c) for c in spec['choices']), value))
        return value
    if kind == 'macro':
        if not isinstance(value, str) or (value != '' and not _BT_MACRO_NAME_RE.fullmatch(value)):
            raise BTConfigError("%s: must be a macro name or empty (got %r)" % (name, value))
        return value
    if kind == 'flag':
        if isinstance(value, bool):
            return int(value)
        if isinstance(value, (int, float)) and value in (0, 1):
            return int(value)
        raise BTConfigError("%s: must be 0 or 1 (got %r)" % (name, value))
    # Numbers. bool is an int subclass in Python; a JSON true is not a number here.
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise BTConfigError("%s: must be a number (got %r)" % (name, value))
    if not math.isfinite(value):
        raise BTConfigError("%s: must be a finite number (got %r)" % (name, value))
    if kind == 'int':
        if float(value) != int(value):
            raise BTConfigError("%s: must be a whole number (got %r)" % (name, value))
        value = int(value)
    else:
        value = float(value)
    if 'min' in spec and value < spec['min']:
        raise BTConfigError("%s: must be at least %s (got %s)" % (name, spec['min'], value))
    if 'min_open' in spec and value <= spec['min_open']:
        raise BTConfigError("%s: must be more than %s (got %s)" % (
            name, spec['min_open'], value))
    if 'max' in spec and value > spec['max']:
        raise BTConfigError("%s: must be at most %s (got %s)" % (name, spec['max'], value))
    if spec.get('nonzero') and value == 0:
        raise BTConfigError("%s: must not be zero" % (name,))
    return value


def _bt_format_literal(value):
    """The Python-literal form Klipper's macro parser reads back (ast.literal_eval)."""
    if isinstance(value, bool):
        return '1' if value else '0'
    if isinstance(value, str):
        return repr(value)
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return repr(value)
    if isinstance(value, (list, tuple)):
        return '[' + ', '.join(_bt_format_literal(v) for v in value) + ']'
    raise BTConfigError("cannot write a %s value" % type(value).__name__)


_BT_WHOLE_NUMBER_RE = re.compile(r'[+-]?[0-9]+')


def _bt_values_equal(old, new):
    """True when the value in the file (`old`) already is the value to write (`new`),
    however each was spelled (2 and 2.0, [0.1000, 0.302] and [0.1, 0.302]). Text never
    equals a number, and a list is equal only element by element. One direction is
    refused: an INTEGER to write over a float spelling (`5.0` -> `5`), because an int
    setting passed on as 5.0 is rejected by Klipper's own int parser, so the write
    repairs it. A float over an int spelling (`2` -> `2.0`) is the same value."""
    if isinstance(old, (list, tuple)) and isinstance(new, (list, tuple)):
        return len(old) == len(new) and all(_bt_values_equal(x, y) for x, y in zip(old, new))
    if isinstance(old, str) or isinstance(new, str):
        return isinstance(old, str) and isinstance(new, str) and old == new
    if isinstance(old, (int, float)) and isinstance(new, (int, float)):     # bool is an int
        if isinstance(old, float) and isinstance(new, int) and not isinstance(new, bool):
            return False
        return old == new
    return False


def _bt_option_same(old, new, whole=False):
    """True when the option text in the file (`old`) already is the value to write (`new`):
    `50.0` and `50`, `True` and `true`. Anything else, a pin or a name, is the same only
    when the text is. For a `whole`-number option (a count, read by Klipper's int parser,
    which rejects `3.0`) the old text must itself be a whole number, so `3.0` is
    repaired to `3`."""
    old, new = old.strip(), new.strip()
    if old == new:
        return True
    try:
        a, b = float(old), float(new)
    except ValueError:
        a = b = None
    if a is not None and math.isfinite(a) and math.isfinite(b):
        if whole and not _BT_WHOLE_NUMBER_RE.fullmatch(old):
            return False
        return a == b
    low = (old.lower(), new.lower())
    return low[0] in ('true', 'false') and low[0] == low[1]


def _bt_mm_s_comment(stored):
    """'500mm/s' for a stored feed rate in mm/min, matching the comments in bt_base.cfg."""
    mm_s = ('%.2f' % (float(stored) / 60.0)).rstrip('0').rstrip('.')
    return '%smm/s' % mm_s


class BTProblem(str):
    """One check_config() finding. A str, so the console output and every caller that
    treats a problem as text keep working; `.id` names the Setup checklist row it
    belongs to ('other' when it has none) and `.severity` is parsed from the existing
    'ERROR:' / 'WARNING:' prefix."""

    def __new__(cls, text, pid='other'):
        obj = str.__new__(cls, text)
        head = str(text).lstrip()
        obj.id = pid
        obj.severity = ('error' if head.startswith('ERROR') else
                        'warning')
        return obj

    def as_dict(self):
        """The shape the sidecar reads from `setup.problems`: severity as its own field,
        so the message drops the prefix."""
        text = self.lstrip()
        for prefix in ('ERROR:', 'WARNING:'):
            if text.startswith(prefix):
                text = text[len(prefix):]
                break
        return {'id': self.id, 'severity': self.severity, 'message': text.strip()}


def _bt_tag(problems, pid):
    """Give every problem in a list (plain strings from a helper) the same row id."""
    return [BTProblem(p, pid) for p in problems]


# A line ends at '\r\n', '\n' or a bare '\r': Klipper reads config files in text mode, where all
# three end a line (a file saved with old Mac line endings is read as lines, not as one long line).
_BT_LINE_RE = re.compile(r'[^\r\n]*(?:\r\n|\n|\r)|[^\r\n]+')
_BT_HEADER_RE = re.compile(r'^\[\s*([^\]]+?)\s*\]')
_BT_GCODE_LINE_RE = re.compile(r'^\s*gcode\s*:')


def _bt_split_lines(text):
    """Split into lines keeping each terminator exactly as it was ('\\n', '\\r\\n' or a bare
    '\\r'), so a rewrite never changes a file's line endings. str.splitlines() is avoided
    because it also splits on form feeds and other characters Klipper doesn't."""
    return _BT_LINE_RE.findall(text)


def _bt_eol(lines):
    crlf = sum(1 for l in lines if l.endswith('\r\n'))
    lf = sum(1 for l in lines if l.endswith('\n') and not l.endswith('\r\n'))
    cr = sum(1 for l in lines if l.endswith('\r'))
    if cr > crlf and cr > lf:
        return '\r'
    return '\r\n' if crlf > lf else '\n'


def _bt_is_comment(line):
    stripped = line.lstrip()
    return stripped.startswith('#') or stripped.startswith(';')


def _bt_section_ranges(lines, section_name):
    """[(start, end)] for every `[section_name]` in `lines`. `start` is the header line,
    `end` is exclusive, and trailing blank and comment lines are left out (they belong
    to whatever section comes next). Headers are recognized at column 0 only: an
    indented `[...]` is a continuation line of a multi-line option in Klipper."""
    ranges = []
    headers = []
    for i, line in enumerate(lines):
        m = _BT_HEADER_RE.match(line)
        if m:
            headers.append((i, ' '.join(m.group(1).split())))
    want = ' '.join(section_name.split())
    for n, (i, name) in enumerate(headers):
        if name != want:
            continue
        end = headers[n + 1][0] if n + 1 < len(headers) else len(lines)
        while end > i + 1 and (lines[end - 1].strip() == '' or _bt_is_comment(lines[end - 1])):
            end -= 1
        ranges.append((i, end))
    return ranges


def _bt_split_trailing_comment(rest):
    """(value text, trailing comment) for the part of a variable line after its colon.
    A '#' starts a comment anywhere outside quotes; a ';' only after whitespace. A
    quoted value keeps any '#' or ';' inside it."""
    quote = None
    for i, ch in enumerate(rest):
        if quote:
            if ch == quote:
                quote = None
        elif ch in '\'"':
            quote = ch
        elif ch == '#' or (ch == ';' and (i == 0 or rest[i - 1] in ' \t')):
            return rest[:i], rest[i:]
    return rest, ''


def _bt_value_continues(lines, idx):
    """True when the option on lines[idx] has continuation lines (Klipper's config
    parser reads an indented line after an option as part of its value). Blank lines
    and full-line comments do not end a continuation."""
    for j in range(idx + 1, len(lines)):
        raw = lines[j]
        if raw.strip() == '' or _bt_is_comment(raw):
            continue
        return raw[0] in ' \t'
    return False


def _bt_set_var_in_section(lines, macro, name, literal, comment=None):
    """Set `variable_<name>` inside `[gcode_macro <macro>]` sections of `lines` (a list
    of raw lines, modified in place). Returns False when `lines` has no such section.

    Replaces the value on the *last* uncommented line, because Klipper uses the last
    one and live files do carry duplicates. Spacing and a trailing comment are kept,
    except that `comment` (already formatted, e.g. '300mm/s') replaces it. With no
    existing line, a new one goes after the last `variable_*` line of the first
    section (or straight after its header), before `gcode:`.

    Raises BTConfigError instead of guessing when the file isn't in the one shape this
    can edit safely: a `variable_<name> = value` line (the writer only understands
    ':'), a value that continues on following lines, or the variable set after the
    macro's `gcode:` (where an edit before `gcode:` would be overridden)."""
    ranges = _bt_section_ranges(lines, 'gcode_macro %s' % macro)
    if not ranges:
        return False
    key_re = re.compile(r'^(\s*variable_%s\s*:\s*)' % re.escape(name))
    eq_re = re.compile(r'^\s*variable_%s\s*=' % re.escape(name))
    late_re = re.compile(r'^variable_%s\s*[:=]' % re.escape(name))
    var_re = re.compile(r'^\s*variable_\w+\s*:')
    eol = _bt_eol(lines)
    where = "[gcode_macro %s]" % macro

    last_idx = None
    first_range_last_var = None
    for n, (start, end) in enumerate(ranges):
        in_body = False
        for i in range(start + 1, end):
            raw = lines[i]
            if _BT_GCODE_LINE_RE.match(raw):
                in_body = True              # the macro body is not variable territory...
                continue
            if _bt_is_comment(raw):
                continue
            if in_body:
                if late_re.match(raw):      # ...except an option back at column 0
                    raise BTConfigError(
                        "variable_%s is set after gcode: in %s. Move it above gcode: "
                        "before the configurator can change it." % (name, where))
                continue
            if eq_re.match(raw):
                raise BTConfigError(
                    "variable_%s in %s uses '=' instead of ':'. Change it to "
                    "'variable_%s: value' before the configurator can change it."
                    % (name, where, name))
            if key_re.match(raw):
                last_idx = i
            if n == 0 and var_re.match(raw):
                first_range_last_var = i

    if last_idx is not None:
        if _bt_value_continues(lines, last_idx):
            raise BTConfigError(
                "variable_%s in %s runs over several lines. Put its value on one line "
                "before the configurator can change it." % (name, where))
        raw = lines[last_idx]
        terminator = raw[len(raw.rstrip('\r\n')):]
        body = raw[:len(raw) - len(terminator)]
        prefix = key_re.match(body).group(1)
        value_part, trailing = _bt_split_trailing_comment(body[len(prefix):])
        # Already this value, however it is spelled: leave the line (and its comment)
        # alone, so a restore or an Apply of an unchanged number is not a change.
        try:
            same = _bt_values_equal(ast.literal_eval(value_part.strip()),
                                    ast.literal_eval(literal))
        except Exception:           # SyntaxError, ValueError, TypeError ({[1]: 2}), ...
            same = False
        if same and (comment is None or trailing.strip() == '# ' + comment):
            return True
        gap = (value_part[len(value_part.rstrip()):] or '  ') if trailing else '  '
        new_line = prefix + literal
        if comment is not None:
            new_line += gap + '# ' + comment
        elif trailing:
            new_line += gap + trailing
        lines[last_idx] = new_line + terminator
        return True

    insert_after = first_range_last_var if first_range_last_var is not None else ranges[0][0]
    if first_range_last_var is not None and _bt_value_continues(lines, insert_after):
        raise BTConfigError(
            "the last variable in %s runs over several lines, so the configurator can't "
            "add variable_%s after it. Put that value on one line first." % (where, name))
    if not lines[insert_after].endswith('\n'):
        lines[insert_after] += eol
    new_line = 'variable_%s: %s' % (name, literal)
    if comment is not None:
        new_line += '  # ' + comment
    lines.insert(insert_after + 1, new_line + eol)
    return True


def _bt_append_var_section(lines, macro, name, literal, comment=None):
    """Append a fresh `[gcode_macro <macro>]` holding one variable. Klipper merges
    same-named sections, so this overrides the macro's defaults the same way
    bt_tool_offsets.cfg does."""
    eol = _bt_eol(lines)
    if lines and not lines[-1].endswith('\n'):
        lines[-1] += eol
    if lines and lines[-1].strip() != '':
        lines.append(eol)
    lines.append('[gcode_macro %s]%s' % (macro, eol))
    new_line = 'variable_%s: %s' % (name, literal)
    if comment is not None:
        new_line += '  # ' + comment
    lines.append(new_line + eol)


# --- Configurator: sections and the user's own files --------------------------------
#
# Everything below is pure text editing on a list of raw lines (as _bt_split_lines
# gives them), so it is tested without Klipper. ToolLogic decides which files these
# run on and wraps them in the all-or-nothing transaction of _cfg_apply.

BT_OFF_PREFIX = '#BBox# '
BT_OVERRIDES_BEGIN = '#--[ BBox: overrides ]'
BT_OVERRIDES_END = '#--[ End: BBox overrides ]'

# Section name -> what may be written. A pin or a serial path is validated here, never
# trusted: a value with a newline in it would otherwise inject whole config lines.
_BT_PIN_RE = re.compile(r'[\^~!]*([A-Za-z_][\w]*:)?[\w.]+')
_BT_SERIAL_RE = re.compile(r'/dev/serial/by-id/[\w.:-]+')
_BT_MCU_NAME_RE = re.compile(r'[a-z][a-z0-9_]*')
_BT_FAN_NAME_RE = re.compile(r'[A-Za-z0-9_.-]+')

BT_SAVE_VARIABLES_FILE = '~/printer_data/config/variables.cfg'
BT_VIRTUAL_SDCARD_PATH = '~/printer_data/gcodes'

# `options`: name -> validator ('pin' | 'serial' | 'empty'). `fixed`: options the
# writer always supplies itself (the caller may repeat the value but not change it).
# `merge_ok`: the section is also defined in a shipped file (Klipper merges same-named
# sections), so a copy in the target file is how a user sets it and is not a duplicate.
_BT_CONFIG_SECTIONS = (
    (re.compile(r'gcode_button tool_detect'),
     {'options': {'pin': 'pin', 'press_gcode': 'empty'}}),
    (re.compile(r'mcu ([a-z][a-z0-9_]*)'),
     {'options': {'serial': 'serial'}, 'name_check': 'mcu'}),
    (re.compile(r'bbox_nozzle_probe'),
     {'options': {'pin': 'pin'}, 'merge_ok': True}),
    (re.compile(r'bbox_toolchanger'),
     {'options': {'zprobe_pin': 'pin'}, 'merge_ok': True}),
    (re.compile(r'save_variables'),
     {'options': {}, 'fixed': {'filename': BT_SAVE_VARIABLES_FILE}}),
    (re.compile(r'respond'), {'options': {}}),
    (re.compile(r'pause_resume'), {'options': {}}),
    (re.compile(r'virtual_sdcard'),
     {'options': {}, 'fixed': {'path': BT_VIRTUAL_SDCARD_PATH}}),
    (re.compile(r'fan'), {'options': {'pin': 'pin'}}),
    # Per-tool wiring lives in bt_tools.cfg. [extruderN] itself is only ever
    # written by add_tool / edit_tool, and `heater:` is never writable: BBox sets it.
    (re.compile(r'heater_fan bt_[A-Za-z0-9_.-]+'),
     {'options': {'pin': 'pin', 'heater_temp': 'temp', 'max_power': 'frac',
                  'kick_start_time': 'secs', 'hardware_pwm': 'bool'},
      'target': 'tools'}),
    (re.compile(r'multi_pin extruder[1-9][0-9]*_heaters'),
     {'options': {'pins': 'pins'}, 'target': 'tools'}),
    # The toolhead Z switch. z_offset is deliberately absent: Klipper's
    # SAVE_CONFIG owns it, and the `move_saved_option` op seeds it.
    (re.compile(r'probe'),
     {'options': {'pin': 'pin', 'x_offset': 'offset', 'y_offset': 'offset',
                  'speed': 'speed', 'lift_speed': 'speed', 'samples': 'count',
                  'samples_result': 'samples_result', 'sample_retract_dist': 'retract',
                  'samples_tolerance': 'tolerance', 'samples_tolerance_retries': 'retries'}}),
    # The bed mesh area. Written only when no [bed_mesh] exists yet: one
    # defined in another file is refused by the usual "already defined" rule, so a user's
    # own mesh is never edited. (Its zero_reference_position goes through override_option.)
    (re.compile(r'bed_mesh'),
     {'options': {'mesh_min': 'mesh_xy', 'mesh_max': 'mesh_xy', 'probe_count': 'mesh_count',
                  'algorithm': 'mesh_algorithm', 'speed': 'mesh_speed',
                  'horizontal_move_z': 'hmz', 'fade_start': 'fade', 'fade_end': 'fade',
                  'zero_reference_position': 'mesh_xy'}}),
)


def _bt_norm_name(name):
    return ' '.join(str(name).split())


def _bt_match_section(name):
    """The allow-list entry for a section name, or raise BTConfigError."""
    norm = _bt_norm_name(name)
    for rx, spec in _BT_CONFIG_SECTIONS:
        m = rx.fullmatch(norm)
        if m:
            if spec.get('name_check') == 'mcu' and m.group(1) == 'mcu':
                break           # [mcu mcu] is never what anyone means
            return norm, dict(spec, target=spec.get('target', 'customize'))
    raise BTConfigError(
        "[%s] is not a section the configurator may write." % (norm,))


# kind -> (lowest, lowest is allowed, highest) for the numeric options of a section.
_BT_NUMERIC_OPTION_LIMITS = {
    'temp': (0, True, 300),      # heater_temp: the temperature a fan switches on at
    'frac': (0, False, 1),       # max_power: more than 0, at most 1
    'secs': (0, True, 5),        # kick_start_time
    # [probe]
    'offset': (-100, True, 100),     # x_offset / y_offset, mm
    'speed': (0, False, 50),         # speed / lift_speed, mm/s
    'count': (1, True, 20),          # samples (whole number)
    'retract': (0, False, 10),       # sample_retract_dist, mm
    'tolerance': (0, True, 1),       # samples_tolerance, mm
    'retries': (0, True, 20),        # samples_tolerance_retries (whole number)
    # [bed_mesh]
    'mesh_speed': (0, False, 1000),  # bed_mesh speed, mm/s (the probe's 'speed' tops out at 50)
    'hmz': (0, False, 50),           # horizontal_move_z, mm
    'fade': (0, True, 1000),         # fade_start / fade_end, mm
}
_BT_WHOLE_NUMBER_KINDS = frozenset(['count', 'retries'])
# The [probe] options setup.facts.probe_settings carries (z_offset is read-only there).
_BT_PROBE_FACT_OPTIONS = (
    'pin', 'x_offset', 'y_offset', 'z_offset', 'speed', 'lift_speed', 'samples',
    'samples_result', 'sample_retract_dist', 'samples_tolerance',
    'samples_tolerance_retries')


# Spaces and tabs only between the numbers, never \s: a newline would start a new config line.
_BT_MESH_XY_RE = re.compile(r'-?[0-9]+(\.[0-9]+)?[ \t]*,[ \t]*-?[0-9]+(\.[0-9]+)?')
_BT_MESH_COUNT_RE = re.compile(r'[0-9]{1,2}([ \t]*,[ \t]*[0-9]{1,2})?')


def _bt_coerce_numeric_option(section, key, kind, value):
    """A numeric (or true/false) section option as the text that goes after the colon."""
    where = '[%s] %s' % (section, key)
    if kind == 'bool':
        if isinstance(value, bool):
            return 'true' if value else 'false'
        raise BTConfigError("%s: must be true or false (got %r)." % (where, value))
    low, low_ok, high = _BT_NUMERIC_OPTION_LIMITS[kind]
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not math.isfinite(value):
        raise BTConfigError("%s: must be a number (got %r)." % (where, value))
    if value < low or (value == low and not low_ok) or value > high:
        raise BTConfigError("%s: must be %s %s and at most %s (got %s)." % (
            where, 'at least' if low_ok else 'more than', low, high, _bt_fmt_num(value)))
    if kind in _BT_WHOLE_NUMBER_KINDS and value != int(value):
        raise BTConfigError("%s: must be a whole number (got %s)." % (
            where, _bt_fmt_num(value)))
    return _bt_fmt_num(value)


def _bt_coerce_section_options(section, spec, options):
    """Validate the options of a `section` op. Returns {name: str} including the
    options the writer fixes itself."""
    if options is None:
        options = {}
    if not isinstance(options, dict):
        raise BTConfigError("[%s]: options must be an object." % (section,))
    out = {}
    for key, value in options.items():
        if key in spec.get('fixed', {}):
            if value != spec['fixed'][key]:
                raise BTConfigError("[%s] %s is fixed to %s." % (
                    section, key, spec['fixed'][key]))
            continue
        kind = spec['options'].get(key)
        if kind is None:
            raise BTConfigError("[%s] %s is not an option the configurator may write."
                                % (section, key))
        if kind in _BT_NUMERIC_OPTION_LIMITS or kind == 'bool':
            out[key] = _bt_coerce_numeric_option(section, key, kind, value)
            continue
        if not isinstance(value, str):
            raise BTConfigError("[%s] %s: must be text (got %r)." % (section, key, value))
        if kind == 'pin':
            if not _BT_PIN_RE.fullmatch(value):
                raise BTConfigError("[%s] %s: %r is not a valid pin." % (section, key, value))
        elif kind == 'serial':
            if not _BT_SERIAL_RE.fullmatch(value):
                raise BTConfigError(
                    "[%s] %s: must be a /dev/serial/by-id/ path (got %r)."
                    % (section, key, value))
        elif kind == 'empty':
            if value != '':
                raise BTConfigError("[%s] %s must be left empty." % (section, key))
        elif kind == 'samples_result':
            if value not in ('average', 'median'):
                raise BTConfigError("[%s] %s: must be average or median (got %r)."
                                    % (section, key, value))
        elif kind == 'mesh_xy':
            if not _BT_MESH_XY_RE.fullmatch(value):
                raise BTConfigError("[%s] %s: must be two numbers like '20, 30' (got %r)."
                                    % (section, key, value))
        elif kind == 'mesh_count':
            m = _BT_MESH_COUNT_RE.fullmatch(value)
            if not m or any(not 3 <= int(n) <= 25 for n in re.findall(r'[0-9]+', value)):
                raise BTConfigError(
                    "[%s] %s: must be one or two whole numbers from 3 to 25, like '5' or "
                    "'5, 4' (got %r)." % (section, key, value))
        elif kind == 'mesh_algorithm':
            if value not in ('lagrange', 'bicubic'):
                raise BTConfigError("[%s] %s: must be lagrange or bicubic (got %r)."
                                    % (section, key, value))
        elif kind == 'pins':
            if not _BT_PINS_RE.fullmatch(value) or not all(
                    _BT_PIN_RE.fullmatch(p.strip()) for p in value.split(',')):
                raise BTConfigError("[%s] %s: %r is not a comma-separated list of pins."
                                    % (section, key, value))
        out[key] = value
    out.update(spec.get('fixed', {}))
    return out


def _bt_option_re(option, fold=False):
    """`fold` ignores the case of the option name, as Klipper's parser does (it lowercases
    option names; section names stay case-sensitive). The writer keeps the exact match."""
    return re.compile(r'^(%s\s*[:=]\s*)' % re.escape(option), re.I if fold else 0)


def _bt_ensure_eol(lines, idx):
    if not lines[idx].endswith(('\n', '\r')):
        lines[idx] += _bt_eol(lines)


def _bt_set_section_options(lines, header, options, whole=()):
    """Set `options` in the last `[header]` of `lines`, in place. Returns True if
    anything changed. `whole` names the options Klipper reads as whole numbers. An existing option's value is replaced (its trailing comment is
    kept, unless the old value was an XXXX placeholder from a template, whose comment
    would now be wrong); a new option goes after the section's last option. Raises
    BTConfigError for a value that runs over several lines."""
    ranges = _bt_section_ranges(lines, header)
    if not ranges:
        raise BTConfigError("[%s] is not in this file." % (header,))
    eol = _bt_eol(lines)
    changed = False
    for key, value in options.items():
        rx = _bt_option_re(key)
        last = None
        for start, end in ranges:
            for i in range(start + 1, end):
                if not _bt_is_comment(lines[i]) and rx.match(lines[i]):
                    last = i
        if last is not None:
            if _bt_value_continues(lines, last):
                raise BTConfigError(
                    "%s in [%s] runs over several lines. Put it on one line first."
                    % (key, header))
            raw = lines[last]
            term = raw[len(raw.rstrip('\r\n')):]
            body = raw[:len(raw) - len(term)]
            prefix = rx.match(body).group(1)
            old_value, trailing = _bt_split_trailing_comment(body[len(prefix):])
            if _bt_option_same(old_value, str(value), key in whole):
                continue
            gap = (old_value[len(old_value.rstrip()):] or '  ') if trailing else ''
            keep = trailing if (trailing and 'XXXX' not in old_value) else ''
            lines[last] = prefix + value + ((gap + keep) if keep else '') + term
            changed = True
        else:
            end = ranges[-1][1]
            _bt_ensure_eol(lines, end - 1)
            lines.insert(end, ('%s: %s' % (key, value)).rstrip() + eol)
            ranges = _bt_section_ranges(lines, header)
            changed = True
    return changed


_BT_TEMPLATE_OPTION_RE = re.compile(r'^#(?! )[A-Za-z_]\w*\s*[:=]')


def _bt_uncomment_template(lines, header):
    """Turn a commented `#[header]` template on again: strip one leading '#' from the
    header line and from the `#option: value` lines straight after it. Prose comments
    (`# like this`) and an indented continuation comment end the block. Returns True if
    a template was found."""
    for i, line in enumerate(lines):
        m = re.match(r'^#\[\s*([^\]]+?)\s*\]', line)
        if not m or _bt_norm_name(m.group(1)) != _bt_norm_name(header):
            continue
        lines[i] = line[1:]
        j = i + 1
        while j < len(lines) and _BT_TEMPLATE_OPTION_RE.match(lines[j]):
            lines[j] = lines[j][1:]
            j += 1
        return True
    return False


def _bt_append_section(lines, header, options):
    eol = _bt_eol(lines)
    if lines and not lines[-1].endswith('\n'):
        lines[-1] += eol
    if lines and lines[-1].strip() != '':
        lines.append(eol)
    lines.append('[%s]%s' % (header, eol))
    for key, value in options.items():
        lines.append(('%s: %s' % (key, value)).rstrip() + eol)


def _bt_delete_sections(lines, header):
    """Remove every `[header]` section. Returns how many were removed."""
    ranges = _bt_section_ranges(lines, header)
    for start, end in reversed(ranges):
        del lines[start:end]
        # One blank line is enough between neighbors.
        if (start < len(lines) and lines[start].strip() == ''
                and (start == 0 or lines[start - 1].strip() == '')):
            del lines[start]
    return len(ranges)


def _bt_comment_range(lines, start, end):
    """Turn lines[start:end] off exactly reversibly: `#BBox# ` goes in front of every
    line, blank and comment lines included."""
    for i in range(start, end):
        lines[i] = BT_OFF_PREFIX + lines[i]


def _bt_uncomment_off_lines(lines):
    """Undo _bt_comment_range everywhere in `lines`. The exact inverse."""
    return [l[len(BT_OFF_PREFIX):] if l.startswith(BT_OFF_PREFIX) else l for l in lines]


def _bt_comment_section(lines, header):
    """Comment out every `[header]` section. Returns how many."""
    ranges = _bt_section_ranges(lines, header)
    for start, end in ranges:
        _bt_comment_range(lines, start, end)
    return len(ranges)


def _bt_option_defs(lines, header, option, skip=None, strict=True, fold=False):
    """Indices of the uncommented `option:` lines inside every `[header]` section of
    `lines`, except those inside `skip` (a (start, end) range). Raises BTConfigError for
    a definition that runs over several lines: the configurator only handles single-line
    options, and turning off half of one would leave a broken config. A read-only caller
    passes strict=False to count such a definition anyway, and fold=True to ignore the
    case of the option name."""
    rx = _bt_option_re(option, fold)
    found = []
    for start, end in _bt_section_ranges(lines, header):
        for i in range(start + 1, end):
            if skip is not None and skip[0] <= i < skip[1]:
                continue
            if _bt_is_comment(lines[i]) or not rx.match(lines[i]):
                continue
            if strict and _bt_value_continues(lines, i):
                raise BTConfigError(
                    "%s in [%s] runs over several lines. Put it on one line first."
                    % (option, header))
            found.append(i)
    return found


_BT_SECTCRE = re.compile(r'\[(?P<header>.+)\]')
_BT_OPTCRE = re.compile(r'(?P<option>.*?)\s*[:=]\s*(?P<value>.*)$')


def _bt_klipper_cut(line):
    """One config line as Klipper's parser sees it: cut at the first '#' (Klipper's own rule),
    then at a ';' that starts the line or follows whitespace (configparser's inline comments)."""
    pos = line.find('#')
    if pos >= 0:
        line = line[:pos]
    at = -1
    while True:
        at = line.find(';', at + 1)
        if at < 0:
            return line
        if at == 0 or line[at - 1].isspace():
            return line[:at]


def _bt_klipper_option_defs(lines, header, option, strict=True):
    """Indices of the lines that define `option` under `[header]`, found the way Klipper's own
    config parser (configparser, as klippy/configfile.py uses it) reads them, which the plain
    `_bt_option_defs` does not: the option name is matched without regard to case; an
    option may be indented, as long as the indent is not deeper than the previous option's (a
    deeper line is part of that option's value, and no option of its own); a header may be
    indented too; blank and comment lines change nothing. Line ends are as in
    _bt_split_lines. Raises BTConfigError (unless `strict` is False) for a definition whose
    value runs over several lines, because turning off half of one would leave a broken
    config. `lines` is one buffer: Klipper parses each piece between [include] lines apart.
    Used by the saved-values scan, `move_saved_option` and the importer's conflict finder for
    every option on the allow-list, Z options included."""
    want_section = _bt_norm_name(header)
    want = option.lower()
    section = None
    optname = None
    indent_level = 0
    started = None              # index of the line that began the current option
    found, continued = [], set()
    for i, raw in enumerate(lines):
        text = _bt_klipper_cut(raw.rstrip('\r\n'))
        value = text.strip()
        if not value:
            continue
        indent = len(text) - len(text.lstrip())
        if section is not None and optname and indent > indent_level:
            if started is not None:
                continued.add(started)
            continue
        indent_level = indent
        m = _BT_SECTCRE.match(value)
        if m:
            section = _bt_norm_name(m.group('header'))
            optname = None
            continue
        if section is None:
            continue
        m = _BT_OPTCRE.match(value)
        if m:
            optname = m.group('option').rstrip().lower()
            started = i
            if section == want_section and optname == want:
                found.append(i)
    if strict:
        for i in found:
            if i in continued:
                raise BTConfigError(
                    "%s in [%s] runs over several lines. Put it on one line first."
                    % (option, header))
    return found


def _bt_pin_spelling(pin):
    """(marks, wire) of a pin: its ^ ~ ! marks in a fixed order, and chip:name with the
    main MCU's prefix taken off, so two spellings of one pin compare equal."""
    text = str(pin).strip()
    marks = []
    while text[:1] in ('^', '~', '!', ' '):
        if text[0] != ' ':
            marks.append(text[0])
        text = text[1:]
    return ''.join(sorted(marks)), text[4:] if text.startswith('mcu:') else text


def _bt_pin_key(pin):
    """The wire a pin string names, whatever its marks."""
    return _bt_pin_spelling(pin)[1]


def _bt_wiring_same(option, a, b):
    """Do two values of heater_pin / sensor_pin / sensor_type say the same wiring?"""
    if a is None or b is None:
        return a is b
    if option.endswith('_pin'):
        return _bt_pin_spelling(a) == _bt_pin_spelling(b)
    return str(a).strip() == str(b).strip()


def _bt_klipper_options(lines):
    """[(section, option, value)] of one config buffer, read the way Klipper's parser reads
    it (the rules of _bt_klipper_option_defs): option names lowercased, indented options
    seen, comments cut, a deeper-indented line added to the value before it."""
    out = []
    section = None
    optname = None
    indent_level = 0
    for raw in lines:
        text = _bt_klipper_cut(raw.rstrip('\r\n'))
        value = text.strip()
        if not value:
            continue
        indent = len(text) - len(text.lstrip())
        if section is not None and optname and indent > indent_level:
            if out:
                out[-1][2] += '\n' + value
            continue
        indent_level = indent
        m = _BT_SECTCRE.match(value)
        if m:
            section = _bt_norm_name(m.group('header'))
            optname = None
            continue
        if section is None:
            continue
        m = _BT_OPTCRE.match(value)
        if m:
            optname = m.group('option').rstrip().lower()
            out.append([section, optname, m.group('value').strip()])
    return [tuple(o) for o in out]


# --- Configurator: one pin, one use -------------------------------------------------
#
# Klipper refuses to start on a pin used twice (pins.py), so a write that would add such a
# use is refused. Only uses the write adds are judged: what a printer already holds works,
# or is not this write's doing.

_BT_PIN_OPTION_NAME_RE = re.compile(r'(?:^|_)pins?$')
# Sections whose "..._pin" options claim nothing.
_BT_NO_PIN_SECTIONS = ('gcode_macro ', 'delayed_gcode ', 'menu ', 'board_pins',
                       'duplicate_pin_override')
# Options Klipper lets several sections give the same pin (share types in pins.py's users).
_BT_SHARED_PIN_OPTIONS = frozenset(['enable_pin', 'uart_pin', 'tx_pin', 'cs_pin'])


def _bt_pin_uses(view):
    """[(section, option, pin)] for every pin a merged config {(section, option): value}
    claims. `pin` is the wire: marks and the main MCU's prefix taken off."""
    uses = []
    for (section, option), value in view.items():
        if not _BT_PIN_OPTION_NAME_RE.search(option) or section.startswith(_BT_NO_PIN_SECTIONS):
            continue
        for part in re.split(r'[,\n]', value):
            pin = _bt_pin_key(part)
            if pin:
                uses.append((section, option, pin))
    return uses


def _bt_pins_may_share(a, b):
    """True when Klipper accepts one pin on both (section, option) uses."""
    (section_a, option_a), (section_b, option_b) = a, b
    if option_a != option_b:
        return False
    if option_a in _BT_SHARED_PIN_OPTIONS \
            or option_a.startswith(('spi_software_', 'i2c_software_')):
        return True
    # the steppers of one rail ([stepper_z], [stepper_z1]) may name one endstop
    return option_a == 'endstop_pin' and section_a.rstrip('0123456789') == \
        section_b.rstrip('0123456789')


def _bt_pin_clash(before, after):
    """The first pin use `after` adds that Klipper would refuse, as
    (section, option, pin, other section, other option), or None. Pins named by
    [duplicate_pin_override], and the nozzle probe's own (bbox_nozzle_probe.py allows it
    itself), may be used twice."""
    now = _bt_pin_uses(after)
    old = set(_bt_pin_uses(before))
    allowed = set()
    for key in (('duplicate_pin_override', 'pins'), ('bbox_nozzle_probe', 'pin')):
        allowed.update(_bt_pin_key(x) for x in re.split(r'[,\n]', after.get(key, '')) if x.strip())
    for use in now:
        if use in old or use[2] in allowed:
            continue
        section, option, pin = use
        for s2, o2, p2 in now:
            if p2 == pin and (s2, o2) != (section, option) \
                    and not _bt_pins_may_share((section, option), (s2, o2)):
                return section, option, pin, s2, o2
    return None


def _bt_chip_defined(pin, sections):
    """False when `pin` names a chip no section of `sections` provides: an [mcu <name>],
    a [multi_pin <name>], or a section whose name is the chip's ([sx1509 x] -> sx1509_x)."""
    wire = _bt_pin_key(pin)
    if ':' not in wire:
        return True
    chip, name = wire.split(':', 1)
    if chip == 'multi_pin':
        return 'multi_pin ' + name in sections
    return 'mcu ' + chip in sections or any(x.replace(' ', '_') == chip for x in sections)


def _bt_overrides_block(lines):
    """(begin, end) line indices of the `#--[ BBox: overrides ]` block, end exclusive
    of the End marker line itself, or None. A begin with no end is a damaged block."""
    begin = None
    for i, line in enumerate(lines):
        text = line.strip()
        if text == BT_OVERRIDES_BEGIN:
            begin = i
        elif text == BT_OVERRIDES_END and begin is not None:
            return begin, i
    if begin is not None:
        raise BTConfigError(
            "the '%s' block has no '%s' line. Fix or remove it before the configurator "
            "can use it." % (BT_OVERRIDES_BEGIN, BT_OVERRIDES_END))
    return None


def _bt_set_override(lines, header, option, value):
    """Put `option: value` under `[header]` in the overrides block, creating the block
    (at the end of the file) and the section as needed. One section per name."""
    eol = _bt_eol(lines)
    block = _bt_overrides_block(lines)
    if block is None:
        if lines and not lines[-1].endswith('\n'):
            lines[-1] += eol
        if lines and lines[-1].strip() != '':
            lines.append(eol)
        lines.append(BT_OVERRIDES_BEGIN + eol)
        lines.append('# Set here by the BBox Launchpad Setup page. The original lines are kept, '
                     'turned off with a "#BBox# " prefix.' + eol)
        lines.append(BT_OVERRIDES_END + eol)
        block = _bt_overrides_block(lines)
    begin, end = block
    inside = [r for r in _bt_section_ranges(lines, header) if begin < r[0] < end]
    if inside:
        start, stop = inside[-1]
        rx = _bt_option_re(option)
        for i in range(start + 1, stop):
            if not _bt_is_comment(lines[i]) and rx.match(lines[i]):
                term = lines[i][len(lines[i].rstrip('\r\n')):]
                new = '%s: %s%s' % (option, value, term)
                if lines[i] == new:
                    return False
                lines[i] = new
                return True
        _bt_ensure_eol(lines, stop - 1)
        lines.insert(stop, '%s: %s%s' % (option, value, eol))
        return True
    lines[end:end] = [eol, '[%s]%s' % (header, eol), '%s: %s%s' % (option, value, eol)]
    return True


def _bt_count(n, noun):
    """'1 extruder', '2 extruders'."""
    return '%d %s%s' % (n, noun, '' if n == 1 else 's')


def _bt_fmt_num(v):
    """A number as a config value: 0 not 0.0, but 1.5 stays 1.5."""
    v = float(v)
    return str(int(v)) if v == int(v) else repr(v)


def _bt_saved_block_has(lines, header, option, fold=False):
    """True when printer.cfg's SAVE_CONFIG block already holds `option` under `[header]`.
    `fold` ignores the case of the option name (Klipper lowercases it when it reads)."""
    in_block = False
    current = None
    rx = re.compile(r'^%s\s*[:=]' % re.escape(option), re.I if fold else 0)
    for line in lines:
        if not in_block:
            in_block = line.startswith(_BT_SAVE_CONFIG_MARKER)
            continue
        if not line.startswith('#*#'):
            continue
        text = line[3:].strip()
        m = _BT_HEADER_RE.match(text)
        if m:
            current = _bt_norm_name(m.group(1))
        elif current == _bt_norm_name(header) and rx.match(text):
            return True
    return False


def _bt_delete_saved_section(lines, header):
    """Delete `[header]` from printer.cfg's SAVE_CONFIG block: its `#*# [header]` line, its
    option lines and the `#*#` separator Klipper writes after them, up to the next saved
    section. Every line left still starts with `#*#`, so Klipper still reads the block.
    Returns how many sections were removed."""
    marker = next((i for i, l in enumerate(lines) if l.startswith(_BT_SAVE_CONFIG_MARKER)),
                  None)
    if marker is None:
        return 0
    heads = []
    for i in range(marker + 1, len(lines)):
        if not lines[i].startswith('#*#'):
            continue
        m = _BT_HEADER_RE.match(lines[i][3:].strip())
        if m:
            heads.append((i, _bt_norm_name(m.group(1))))
    want = _bt_norm_name(header)
    removed = 0
    for n in reversed(range(len(heads))):
        start, name = heads[n]
        if name != want:
            continue
        end = heads[n + 1][0] if n + 1 < len(heads) else len(lines)
        while end > start + 1 and not lines[end - 1].startswith('#*#'):
            end -= 1           # never take a line that isn't part of the block
        del lines[start:end]
        removed += 1
    return removed


def _bt_delete_stub_sections(lines, header):
    """Delete every z_offset-only `[header]` above the SAVE_CONFIG marker: what
    `move_saved_option` leaves in printer.cfg. Returns how many were removed. A section
    with anything else in it is never touched."""
    marker = next((i for i, l in enumerate(lines) if l.startswith(_BT_SAVE_CONFIG_MARKER)),
                  len(lines))
    removed = 0
    for start, end in reversed(_bt_section_ranges(lines[:marker], header)):
        if not _bt_is_z_offset_stub(lines, start, end):
            continue
        # SAVE_CONFIG leaves the commented-out `#z_offset: ...` just under a bare header
        # (_bt_section_ranges leaves trailing comments out of the range): take it too.
        while end < marker and re.match(r'^\s*[#;]\s*z_offset\s*[:=]', lines[end]):
            end += 1
        del lines[start:end]
        removed += 1
        # One blank line is enough between neighbors.
        if (start < len(lines) and lines[start].strip() == ''
                and (start == 0 or lines[start - 1].strip() == '')):
            del lines[start]
    return removed


def _bt_delete_pid_stubs(lines, header):
    """Delete every PID-only `[header]` above the SAVE_CONFIG marker (see _bt_is_pid_stub),
    for a tool that is being removed. Returns how many were removed."""
    marker = len(_bt_own_text(lines))
    removed = 0
    for start, end in reversed(_bt_section_ranges(lines[:marker], header)):
        if not _bt_is_pid_stub(lines, start, end):
            continue
        # the lines SAVE_CONFIG commented out under the header
        while end < marker and re.match(r'(?i)^\s*[#;]\s*(?:control|pid_k[pid])\s*[:=]', lines[end]):
            end += 1
        del lines[start:end]
        removed += 1
        if (start < len(lines) and lines[start].strip() == ''
                and (start == 0 or lines[start - 1].strip() == '')):
            del lines[start]
    return removed


def _bt_replace_option_value(lines, idx, value):
    """Give the option on lines[idx] the value `value`, keeping its name, its delimiter and its
    trailing comment (a hand-written `pid_kp = 19   # mine` becomes `pid_kp = 21   # mine`).
    Returns False when it already holds that value. The caller has checked that the value
    does not continue on the next line."""
    raw = lines[idx]
    term = raw[len(raw.rstrip('\r\n')):]
    body = raw[:len(raw) - len(term)]
    m = re.match(r'^(\s*[^:=]*?[:=]\s*)', body)
    old, trailing = _bt_split_trailing_comment(body[m.end():])
    if _bt_option_same(old, value):
        return False
    gap = (old[len(old.rstrip()):] or '  ') if trailing else ''
    lines[idx] = m.group(1) + value + (gap + trailing if trailing else '') + term
    return True


def _bt_insert_above_marker(lines, header, option, value, faithful=False, replace=False):
    """Make printer.cfg's own body define `option` under `[header]`, above the
    SAVE_CONFIG marker (at the end of the file if there is none). An existing
    `[header]` above the marker gets the option; otherwise a new section is added.
    Returns False when the body already defines it (nothing to do). `faithful` finds an
    existing definition as Klipper reads it (_bt_klipper_option_defs: any case, indented).
    `replace` rewrites an existing definition's value (the last one, which is the one that
    wins) instead of leaving it, and returns True only if the text changed."""
    eol = _bt_eol(lines)
    marker = next((i for i, l in enumerate(lines) if l.startswith(_BT_SAVE_CONFIG_MARKER)),
                  len(lines))
    body = lines[:marker]
    ranges = _bt_section_ranges(body, header)
    if faithful:
        held = _bt_klipper_option_defs(body, header, option, strict=replace)
    else:
        rx = _bt_option_re(option)
        held = [i for start, end in ranges for i in range(start + 1, end)
                if not _bt_is_comment(body[i]) and rx.match(body[i])]
    if held:
        if not replace:
            return False
        return _bt_replace_option_value(lines, held[-1], value)
    new_option = '%s: %s%s' % (option, value, eol)
    if ranges:
        end = ranges[-1][1]
        _bt_ensure_eol(lines, end - 1)
        lines.insert(end, new_option)
        return True
    pieces = []
    if marker > 0 and body[-1].strip() != '':
        if not body[-1].endswith(('\n', '\r')):
            lines[marker - 1] += eol
        pieces.append(eol)
    pieces += ['[%s]%s' % (header, eol), new_option]
    if marker < len(lines):
        pieces.append(eol)          # keep a blank line between the new block and the marker
    lines[marker:marker] = pieces
    return True


# --- Configurator: optional modules and generated macros -----------------------------
#
# `module` turns an optional module's include line on in bt_customize.cfg. `generate`
# writes a fixed template (never sent in the payload) into a marked block of the same
# file. Both are plain text edits on a list of raw lines, like everything above.

# id -> {file: path of the module's file relative to the folder holding printer.cfg,
#        vars: the macro the module defines for its settings (the include goes in front of
#        any override of it, since the included file would otherwise reset those values),
#        loaded: (section, option or None) that proves Klipper loaded it. It must be
#        something ONLY the module's own file defines: a user's override of the variables
#        macro defines that macro's section too, so an override with no include line (or a
#        commented-out one) would otherwise read as "loaded" and hide the Turn on button.}
_BT_MODULES = {
    'nozzle_wipe': {'file': 'bbox_toolchanger/bt_nozzle_wipe.cfg',
                    'vars': '_BT_WIPE_VARIABLES',
                    'loaded': ('gcode_macro BT_NOZZLE_WIPE', None)},
    'nozzle_probe': {'file': 'bbox_toolchanger/bt_nozzle_probe.cfg',
                     'vars': '_BT_NOZZLE_PROBE_VARIABLES',
                     'loaded': ('gcode_macro BT_NOZZLE_PROBE_CALIBRATE_ALL', None)},
    'zprobe': {'file': 'bbox_toolchanger/bt_zprobe.cfg', 'vars': None,
               'loaded': ('bbox_toolchanger', 'zprobe_speed')},
    'prime_tools': {'file': 'bt_config/bt_prime_tools.cfg',
                    'vars': '_BT_PRIME_VARIABLES', 'user_owned': True,
                    'loaded': ('gcode_macro _BT_PRIME_VARIABLES', None)},
}
# The one definition of "an [include] line", used by the include walkers, the writer and
# _resolve_included_path, so they cannot disagree. A LIVE include follows Klipper's own rule
# (klippy/configfile.py, ConfigFileReader._parse_config): the line is cut at its first '#',
# configparser's SECTCRE (`\[(?P<header>.+)\]`, greedy, matched from column 0, anything after
# the last ']' ignored) must match, and the header must start with 'include ' (exactly one
# space). So these are NOT includes, whatever they look like: ' [include x]' (indented),
# '[ include x]' and '[include\tx]' (just odd section names). These ARE: '[include  x]'
# (more spaces), '[include x] ; note', '[include x]junk', and a spec with spaces in it.
_BT_LIVE_INCLUDE_RE = re.compile(r'^\[(include [^#]*)\]')
# A line BBox may find and reuse but Klipper ignores: '#BBox# ' (turned off by BBox) or '#'
# (a commented template, as the shipped examples are). Klipper never reads these, so
# there is no rule to follow; the spelling is kept loose so that a hand-commented
# '#[ include  x ]' is found and rewritten as a proper live include, not duplicated.
_BT_COMMENTED_INCLUDE_RE = re.compile(
    r'^(#BBox# |#)\[\s*include\s+(\S+)\s*\]\s*(?:[#;].*)?$')


def _bt_include_parse(line):
    """(prefix, spec) when `line` is an include line, else None. `prefix` is None for a
    live include (Klipper's rule), '#BBox# ' for one BBox turned off, '#' for a commented
    template. `spec` is what Klipper uses for a live one: the header after 'include ',
    stripped; it may be '' ('[include ]'), which names no file."""
    line = line.rstrip('\r\n')
    m = _BT_LIVE_INCLUDE_RE.match(line)
    if m:
        return None, m.group(1)[len('include '):].strip()
    m = _BT_COMMENTED_INCLUDE_RE.match(line)
    if m:
        return m.group(1), m.group(2)
    return None


def _bt_include_lines(lines, basename):
    """[(index, state)] for every include of a file called `basename`: 'on' (live),
    'template' (commented out with a plain '#', as the shipped examples are) or 'off'
    (turned off by BBox with its '#BBox# ' prefix)."""
    out = []
    for i, line in enumerate(lines):
        inc = _bt_include_parse(line)
        if inc and os.path.basename(inc[1]) == basename:
            out.append((i, {None: 'on', '#BBox# ': 'off', '#': 'template'}[inc[0]]))
    return out


def _bt_enable_module(lines, include_text, basename, vars_macro):
    """Make `lines` include the module. Returns False if it already does. A commented or
    BBox-disabled include line is turned back on (rewritten to `include_text`, which is
    right for this file's folder); otherwise a new line goes in front of the first
    override of the module's own variables macro, so the included defaults can't reset
    it, or at the end of the file."""
    found = _bt_include_lines(lines, basename)
    if any(state == 'on' for _, state in found):
        return False
    eol = _bt_eol(lines)
    new_line = '[include %s]' % include_text
    if found:
        i = found[0][0]
        term = lines[i][len(lines[i].rstrip('\r\n')):]
        lines[i] = new_line + term
        return True
    if vars_macro:
        ranges = _bt_section_ranges(lines, 'gcode_macro %s' % vars_macro)
        if ranges:
            lines.insert(ranges[0][0], new_line + eol)
            return True
    if lines and not lines[-1].endswith('\n'):
        lines[-1] += eol
    if lines and lines[-1].strip() != '':
        lines.append(eol)
    lines.append(new_line + eol)
    return True


def _bt_disable_module(lines, basename):
    """Turn off every live include of the module in `lines`, reversibly. Returns how many."""
    n = 0
    for i, state in _bt_include_lines(lines, basename):
        if state == 'on':
            lines[i] = BT_OFF_PREFIX + lines[i]
            n += 1
    return n


def _bt_has_section_ci(lines, name):
    """True if a live `[name]` (case-insensitive: Klipper's macro names are) is in `lines`."""
    want = _bt_norm_name(name).lower()
    for line in lines:
        m = _BT_HEADER_RE.match(line)
        if m and _bt_norm_name(m.group(1)).lower() == want:
            return True
    return False


# PRINT_START / PRINT_END, written when a printer has neither. It must not
# call BT_PRINT_RESET: the slicer's start G-code does that first. The homing
# override is a separate template (below).
_BT_PRINT_MACROS_TEXT = """\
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
"""

# The homing override.
# Klipper's G28 always homes X before Y whatever the argument order, and a head that starts
# inside a dock bay must not move in X first, so this override homes Y, then X, then Z
# through BT_HOME_Z. A stock [safe_z_home] can't do that.
_BT_HOMING_HEAD = """\
[homing_override]
# With sensorless homing, consider tuning this sample, for example a lower motor current
# and a back-off move afterward. Physical endstops are preferred on a toolchanger: they
# are more repeatable and accurate.
"""
# The lift's comment and call. With no lift the block carries only the hint, and no call.
_BT_HOMING_NO_LIFT_NOTE = (
    "# No lift before homing, as in Klipper. To add one, put\n"
    "# BT_SAFE_Z_LIFT HEIGHT=5 SPEED=20 as the first line of gcode.\n")
_BT_HOMING_BODY = """\
axes: xyz
gcode:
"""
_BT_HOMING_MAIN = """\
    {% set home_all = 'X' not in params and 'Y' not in params and 'Z' not in params %}
    {% if home_all or 'Y' in params %}
        G28 Y
    {% endif %}
    {% if home_all or 'X' in params %}
        G28 X
    {% endif %}
    {% if home_all or 'Z' in params %}
"""
_BT_HOMING_TAIL = """\
        BT_HOME_Z
    {% endif %}
"""
_BT_HOMING_TEXT = (_BT_HOMING_HEAD + _BT_HOMING_NO_LIFT_NOTE + _BT_HOMING_BODY
                   + _BT_HOMING_MAIN + _BT_HOMING_TAIL)
# The keys a `generate homing` op may carry over from a [safe_z_home] it replaces.
_BT_HOMING_CARRY_KEYS = ('home_x', 'home_y', 'speed')
# A carried speed outside this can't be a real homing move (F0, or a 300-digit F).
_BT_HOMING_SPEED_MIN = 0.1
_BT_HOMING_SPEED_MAX = 1000.0
# The lift before homing: Klipper's own z_hop_speed default, and the speed bounds (the
# same as the homing speed's).
_BT_LIFT_SPEED_DEFAULT = 20.0
_BT_LIFT_SPEED_MIN = _BT_HOMING_SPEED_MIN
_BT_LIFT_SPEED_MAX = _BT_HOMING_SPEED_MAX


def _bt_homing_text(carry=None, lift=0.0, lift_speed=_BT_LIFT_SPEED_DEFAULT):
    """The homing override's text. With `carry` ({home_x, home_y, speed}, already
    validated numbers) the Z branch first moves to the old [safe_z_home] position, as fixed
    numbers; speed is in mm/s there and the move's F is mm/min. With `lift` above 0 the
    first line of the gcode lifts Z by that many mm (BT_SAFE_Z_LIFT) before anything homes,
    as [safe_z_home]'s z_hop does; 0 writes no call."""
    if lift and lift > 0:
        note = ("# Lifts Z by %s mm before homing, like [safe_z_home] z_hop (BT_SAFE_Z_LIFT).\n"
                "# Set HEIGHT=0 to remove the lift.\n" % _bt_fmt_num(lift))
        call = "    BT_SAFE_Z_LIFT HEIGHT=%s SPEED=%s\n" % (_bt_fmt_num(lift),
                                                          _bt_fmt_num(lift_speed))
    else:
        note, call = _BT_HOMING_NO_LIFT_NOTE, ''
    move = ''
    if carry:
        move = ("        G90\n        G1 X%s Y%s F%s\n"
                % (_bt_fmt_num(carry['home_x']), _bt_fmt_num(carry['home_y']),
                   _bt_fmt_num(round(carry['speed'] * 60, 3))))
    return (_BT_HOMING_HEAD + note + _BT_HOMING_BODY + call + _BT_HOMING_MAIN + move
            + _BT_HOMING_TAIL)


def _bt_kin_clears_by_letter(kin):
    """True when this Klipper's kinematics takes the axes to clear as letters
    (clear_homing_state("z"), Klipper from 2025-01-21). Asked BEFORE anything moves, with
    an empty string: on the newest form that matches no axis and changes nothing; the form
    of 2025-01-10 to 2025-01-21 (axes as numbers) raises TypeError on `0 in ""`, and the
    oldest has no such method (note_z_not_homed)."""
    try:
        kin.clear_homing_state("")
    except (AttributeError, TypeError):
        return False
    return True


def _bt_clear_homing_state(kin, axes):
    """Mark `axes` (letters, such as "z" or "xyz") as not homed. Returns False, having
    changed nothing, when this Klipper is older than the letters form."""
    if not _bt_kin_clears_by_letter(kin):
        return False
    kin.clear_homing_state(axes)
    return True


# The pair of names `generate print_macros` may write: BBox's own (Voron style, the
# default) or the one Klipper's docs use. The text is the same apart from the names.
_BT_PRINT_PAIRS = {'print_start': ('PRINT_START', 'PRINT_END'),
                   'start_print': ('START_PRINT', 'END_PRINT')}
_BT_PRINT_PAIR_DEFAULT = 'print_start'


def _bt_print_macros_text(pair=_BT_PRINT_PAIR_DEFAULT):
    text = _BT_PRINT_MACROS_TEXT
    for default, name in zip(_BT_PRINT_PAIRS[_BT_PRINT_PAIR_DEFAULT], _BT_PRINT_PAIRS[pair]):
        text = text.replace('[gcode_macro %s]' % default, '[gcode_macro %s]' % name)
    return text


# What the alias ops may be told to call the two temperatures: a plain upper-case G-code
# parameter name (Klipper upper-cases them), so nothing else can reach the template.
_BT_PARAM_NAME_RE = re.compile(r'[A-Z_][A-Z0-9_]{0,39}')
# The alias's pickers: op key -> the name BBox's slicer start G-code sends.
_BT_ALIAS_FIELDS = (('extruder_to', 'EXTRUDER'), ('bed_to', 'BED'))
# Names the slicer line already uses for something else, so no temperature may take them.
_BT_ALIAS_RESERVED = ('INITIAL_TOOL', 'USED_TOOLS')


def _bt_alias_text(name, target, translations=()):
    """[gcode_macro name] forwarding to `target`. Each (sent, wanted) of `translations` adds
    wanted=<value of sent> when the slicer sent `sent` and not `wanted`. They go BEFORE
    {rawparams}: that holds the whole rest of the slicer's line, a `;` comment included,
    and anything after a comment is lost."""
    extra = ''.join(
        "{%% if '%s' in params and '%s' not in params %%} %s={params.%s}{%% endif %%}"
        % (sent, wanted, wanted, sent) for sent, wanted in translations)
    return '[gcode_macro %s]\ngcode:\n    %s%s {rawparams}\n' % (name, target, extra)


# id -> the sections it writes ('sections'), the sections whose presence anywhere in the
# include tree stops it ('conflicts', default: the same), and its text. An alias also
# names the macro it forwards to ('target'), which has to exist.
_BT_GENERATE = {
    'print_macros': {'sections': ('gcode_macro PRINT_START', 'gcode_macro PRINT_END'),
                     'conflicts': ('gcode_macro PRINT_START', 'gcode_macro PRINT_END',
                                   'gcode_macro START_PRINT', 'gcode_macro END_PRINT'),
                     'text': _BT_PRINT_MACROS_TEXT},
    'print_start_alias': {'sections': ('gcode_macro PRINT_START',), 'target': 'START_PRINT',
                          'text': _bt_alias_text('PRINT_START', 'START_PRINT')},
    'print_end_alias': {'sections': ('gcode_macro PRINT_END',), 'target': 'END_PRINT',
                        'text': _bt_alias_text('PRINT_END', 'END_PRINT')},
    'homing': {'sections': ('homing_override',),
               'conflicts': ('homing_override', 'safe_z_home'),
               'text': _BT_HOMING_TEXT},
}
# Ids named in a plan but not built yet; refused with a message of their own.
_BT_GENERATE_ON_HOLD = frozenset()

# The two spellings of each print macro: BBox's own (Voron style) first, then Klipper's
# docs (docs/Slicers.md). Each of the four macros is judged on its own, so a mixed pair
# (PRINT_START with END_PRINT) is fine. When both spellings of one macro exist (an alias
# that forwards to the other), the first is the one the slicer calls.
_BT_PRINT_START_NAMES = ('PRINT_START', 'START_PRINT')
_BT_PRINT_END_NAMES = ('PRINT_END', 'END_PRINT')
# How many macros deep _macro_calls_command follows helpers.
_BT_MACRO_CALL_DEPTH = 8


# --- Configurator: adding lines to the user's own print macro ------------------------
#
# A print macro is edited only from a preview the user
# accepted, and no line of theirs is ever deleted: an added line carries a trailing mark,
# a replaced one is turned off with BT_OFF_PREFIX, and the undo works from those two marks
# alone. These helpers are pure, working on one macro's raw lines (header first); positions
# are indexes into them, "insert before line N" (N == len(lines): at the end).

_BT_ADDED_MARK = '# added by BBox'
# The lines BBox writes, whole: the UI sends an id and a position, never text. Each is
# self-contained (it reads `params` directly and relies on no {% set %} elsewhere in the macro).
_BT_TOOL_FROM_PARAMS = 'T{params.INITIAL_TOOL|default(0)|int}'
_BT_PRIME_LINE = ("BT_PRIME_TOOLS TOOLS={params.USED_TOOLS|default(([0] * "
                  "params.INITIAL_TOOL|default(0)|int + [1]) | join(','))}")
# {which: {id: the line written}}. A start macro's M104/M109 lines that lack a T are items too,
# one each, named `print_start_heat_tool:<index of the line in the macro>` (_bt_macro_item_ok).
_BT_MACRO_LINE_ITEMS = {
    'end': {'print_end_calls': 'BT_PRINT_END'},
    'start': {'print_start_refine': 'BT_REFINE_Z',
              'print_start_prime': _BT_PRIME_LINE,
              'print_start_tool': _BT_TOOL_FROM_PARAMS},
}
_BT_MACRO_NAMES = {'end': _BT_PRINT_END_NAMES, 'start': _BT_PRINT_START_NAMES}
_BT_HEAT_ITEM_RE = re.compile(r'print_start_heat_tool:(\d+)')
_BT_JINJA_BLOCKS = frozenset(['if', 'for', 'macro', 'call', 'filter', 'block', 'with', 'raw',
                              'autoescape', 'trans'])


def _bt_macro_item_ok(which, item_id):
    """True when `item_id` is one `which` can be offered."""
    return item_id in _BT_MACRO_LINE_ITEMS[which] or (
        which == 'start' and _BT_HEAT_ITEM_RE.fullmatch(item_id) is not None)


def _bt_macro_extent(lines, start):
    """The end (exclusive) of the macro whose header is lines[start]. Unlike
    _bt_section_ranges it keeps BBox's own marks at the end of a macro, which are comments
    to Klipper; a section BBox turned off ('#BBox# [name]') starts a new one."""
    end = start + 1
    while end < len(lines):
        line = lines[end]
        if line.startswith(BT_OFF_PREFIX):
            line = line[len(BT_OFF_PREFIX):]
        if _BT_HEADER_RE.match(line):
            break
        end += 1
    while end > start + 1:
        line = lines[end - 1]
        if line.strip() and (not _bt_is_comment(line) or line.startswith(BT_OFF_PREFIX)
                             or line.rstrip().endswith(_BT_ADDED_MARK)):
            break
        end -= 1
    return end


def _bt_jinja_scan(text, state):
    """Carry `state` ([open tag: None, '%' or '{', quote, bracket nesting, block depth,
    block tag text]) over one line of a template written with Klipper's delimiters."""
    i = 0
    while i < len(text):
        c = text[i]
        tag, quote = state[0], state[1]
        if tag is None:
            if c == '{':
                state[0] = '%' if text[i + 1:i + 2] == '%' else '{'
                state[2], state[4] = 0, ''
                i += 1 if state[0] == '%' else 0
        elif quote:
            if c == '\\':
                i += 1
            elif c == quote:
                state[1] = None
        elif c in '\'"':
            state[1] = c
        elif tag == '%' and text[i:i + 2] == '%}':
            word = re.match(r'\s*[-+]?\s*([a-z_]*)', state[4]).group(1)
            if word.startswith('end'):
                state[3] = max(0, state[3] - 1)
            elif word in _BT_JINJA_BLOCKS or (word == 'set' and '=' not in state[4]):
                state[3] += 1
            state[0] = None
            i += 1
        elif tag == '%':
            state[4] += c
        elif c in '([{':
            state[2] += 1
        elif c in ')]}':
            if c == '}' and state[2] == 0:
                state[0] = None
            else:
                state[2] -= 1
        i += 1
    if state[0] == '%':
        state[4] += ' '


def _bt_macro_layout(lines):
    """Where lines can go in a macro, or None when it has no `gcode` option.
    {'gcode_at', 'first', 'last' (the range of positions), 'code' ({index: what Klipper
    reads of that line}), 'blocked' (positions inside a multi-line tag or expression),
    'in_block' (positions inside an {% if %}, {% for %} or other block)}."""
    gcode_at = None
    for i in range(1, len(lines)):
        text = _bt_klipper_cut(lines[i].rstrip('\r\n'))
        m = _BT_OPTCRE.match(text.strip())
        if m and m.group('option').rstrip().lower() == 'gcode':
            gcode_at, indent = i, len(text) - len(text.lstrip())
            break
    if gcode_at is None:
        return None
    code = {gcode_at: m.group('value').strip()}
    last = gcode_at + 1
    for i in range(gcode_at + 1, len(lines)):
        text = _bt_klipper_cut(lines[i].rstrip('\r\n'))
        if not text.strip():
            continue
        if len(text) - len(text.lstrip()) <= indent:
            break                       # the next option of the section
        code[i] = text.strip()
        last = i + 1
    blocked, in_block = set(), set()
    state = [None, None, 0, 0, '']
    for i in range(gcode_at, last + 1):
        if i > gcode_at:
            if state[0] is not None:
                blocked.add(i)
            elif state[3]:
                in_block.add(i)
        if i < last:
            _bt_jinja_scan(code.get(i, ''), state)
    return {'gcode_at': gcode_at, 'indent': indent, 'first': gcode_at + 1, 'last': last,
            'code': code, 'blocked': blocked, 'in_block': in_block}


def _bt_turns_off(words):
    """True when a command line (upper-cased words, Jinja taken out) turns off a hotend or
    the motors."""
    if not words:
        return False
    cmd = words[0]
    if cmd in ('TURN_OFF_HEATERS', 'M84', 'M18'):
        return True
    zero = r'0+(\.0*)?'
    if cmd in ('M104', 'M109'):
        return any(re.fullmatch('S' + zero, w) for w in words[1:])
    if cmd == 'SET_HEATER_TEMPERATURE':
        return (any(re.fullmatch(r'HEATER=["\']?EXTRUDER\d*["\']?', w) for w in words[1:])
                and any(re.fullmatch('TARGET=' + zero, w) for w in words[1:]))
    return False


def _bt_end_position(layout, commands):
    """Where BT_PRINT_END is proposed: before the first line that turns off a hotend or the
    motors, so the macro's own retract and lift run first; with no such line, first. Never
    inside a block: it moves up to before it. None when there is no such position.
    `commands` is {index: upper-cased words}."""
    anchor = next((i for i in sorted(commands) if _bt_turns_off(commands[i])), None)
    at = layout['first'] if anchor is None else anchor
    while at >= layout['first']:
        if at not in layout['blocked'] and at not in layout['in_block']:
            return at
        at -= 1
    return None


def _bt_gcode_words(text):
    """The words of one G-code line, split at whitespace outside {...} (an expression
    may hold spaces and quotes)."""
    words, cur, depth, quote = [], '', 0, None
    for c in text:
        if quote:
            cur += c
            quote = None if c == quote else quote
        elif depth and c in '\'"':
            cur += c
            quote = c
        elif c == '{':
            depth += 1
            cur += c
        elif c == '}':
            depth = max(0, depth - 1)
            cur += c
        elif c.isspace() and not depth:
            if cur:
                words.append(cur)
            cur = ''
        else:
            cur += c
    if cur:
        words.append(cur)
    return words


_BT_ZERO_RE = r'0+(\.0*)?'


def _bt_heat_line(code):
    """How a start macro line heats a hotend, for the M104/M109 `T` rule.
    `code` is the line as Klipper reads it. One of
    'plain' (an M104/M109 with an S other than a literal 0 and no T: BBox may add the T),
    'mixed' (the same, but mixed with {% %} tags, or a tag/expression left open to the next
    line), 'has_t' (it names a tool, even T0),
    'heater' (SET_HEATER_TEMPERATURE for an extruder, which has no T to give), or None
    (not a line that heats)."""
    plain = re.sub(r'\{%.*?%\}', ' ', code)
    words = _bt_gcode_words(plain)
    if not words:
        return None
    cmd, rest = words[0].upper(), words[1:]
    if cmd in ('M104', 'M109'):
        sets = [w for w in rest if w[:1] in 'Ss']
        if not sets or all(re.fullmatch('[Ss]' + _BT_ZERO_RE, w) for w in sets):
            return None
        if any(re.fullmatch(r'[Tt](\d+|\{.*\})?', w) for w in rest):
            return 'has_t'
        # A tag or expression still open at the end of the line continues on the next one:
        # a T added there would land inside it, so it counts as mixed.
        open_tag = '{%' in plain or '{#' in plain or plain.count('{') != plain.count('}')
        return 'mixed' if plain != code or open_tag else 'plain'
    if cmd == 'SET_HEATER_TEMPERATURE':
        up = [w.upper() for w in rest]
        if (any(re.fullmatch(r'HEATER=["\']?EXTRUDER\d*["\']?', w) for w in up)
                and not any(re.fullmatch('TARGET=' + _BT_ZERO_RE, w) for w in up)):
            return 'heater'
    return None


def _bt_with_tool(raw_line):
    """An M104/M109 line with ` T{...INITIAL_TOOL...}` after its code, its own trailing
    comment kept, and BBox's mark at the end. No line ending."""
    code = _bt_klipper_cut(raw_line)
    rest = raw_line[len(code):]
    gap = code[len(code.rstrip()):] or ('  ' if rest else '')
    return '%s %s%s%s  %s' % (code.rstrip(), _BT_TOOL_FROM_PARAMS, gap, rest, _BT_ADDED_MARK)


def _bt_toward(layout, at, step):
    """`at` moved by `step` (+1 or -1) until it is neither inside a multi-line tag nor a
    block, so a proposal never lands in one. None when it runs out of macro."""
    while layout['first'] <= at <= layout['last']:
        if at not in layout['blocked'] and at not in layout['in_block']:
            return at
        at += step
    return None


def _bt_start_positions(layout, commands):
    """{id: position or None} for the lines a start macro may be offered.
    None is "no clear place": the user picks one.
    `commands` is {index: upper-cased words}."""
    def find(test):
        return [i for i in sorted(commands) if commands[i] and test(commands[i])]

    def bed_wait(words):
        return words[0] == 'M190' or (
            words[0] == 'TEMPERATURE_WAIT'
            and any(re.fullmatch(r'SENSOR=["\']?HEATER_BED["\']?', w) for w in words[1:]))

    homes = find(lambda w: w[0] == 'G28')
    heats = find(lambda w: w[0] == 'M109')
    meshes = find(lambda w: w[0].startswith('BED_MESH_'))
    refine = None
    if homes:
        # after the last G28 and the bed wait, and ahead of any bed mesh that follows the homing
        at = _bt_toward(layout, max([homes[-1]] + find(bed_wait)) + 1, 1)
        if at is not None and all(m <= homes[-1] or m >= at for m in meshes):
            refine = at
    return {
        'print_start_refine': refine,
        'print_start_prime': _bt_toward(layout, heats[-1], -1) if heats else None,
        'print_start_tool': _bt_toward(layout, heats[-1] + 1, 1) if heats else None,
    }


def _bt_added_line(lines, layout, at, text):
    """`text` as it is written at position `at`: indented like the code around it (the
    next code line, else the one before) and marked. No line ending."""
    body = [i for i in sorted(layout['code']) if i > layout['gcode_at']]
    near = [i for i in body if i >= at][:1] or body[-1:]
    if near:
        raw = lines[near[0]]
        indent = raw[:len(raw) - len(raw.lstrip(' \t'))]
    else:
        indent = ' ' * (layout['indent'] + 4)
    return '%s%s  %s' % (indent, text, _BT_ADDED_MARK)


def _bt_insert_line(lines, at, text, eol):
    """Insert one line. At the end of a file with no final newline it still has none."""
    if at == len(lines) and lines and not lines[-1].endswith(('\n', '\r')):
        lines[-1] += eol
        lines.append(text)
    else:
        lines.insert(at, text + eol)


def _bt_delete_line(lines, at):
    """The reverse of _bt_insert_line."""
    line = lines.pop(at)
    if at == len(lines) and lines and not line.endswith(('\n', '\r')):
        lines[-1] = lines[-1].rstrip('\r\n')


def _bt_macro_marks(lines):
    """(remove, restore, kept_off): the indexes of the lines BBox added, of the originals
    to turn back on, and of the originals to leave off. An original is turned back on only
    when the line that replaced it (the next marked one with the same command; other
    marked lines the user placed in between are skipped) still carries the mark:
    otherwise both could end up live."""
    remove = [i for i, line in enumerate(lines)
              if line.rstrip().endswith(_BT_ADDED_MARK) and not line.startswith(BT_OFF_PREFIX)]

    def command(line):
        words = _bt_klipper_cut(line.rstrip('\r\n')).split()
        return words[0].upper() if words else None

    added = set(remove)
    restore, kept_off = [], []
    for i, line in enumerate(lines):
        if not line.startswith(BT_OFF_PREFIX):
            continue
        was = command(line[len(BT_OFF_PREFIX):])
        after = None
        for j in range(i + 1, len(lines)):
            if not lines[j].strip():
                continue
            if j in added:
                if command(lines[j]) == was:
                    after = j
                    break
                continue
            break
        if was and after is not None:
            restore.append(i)
        else:
            kept_off.append(i)
    return remove, restore, kept_off


def _bt_generated_begin(gid, note=None):
    return '#--[ BBox: generated %s%s - safe to edit ]' % (gid, ' (%s)' % note if note else '')


def _bt_generated_end(gid):
    return '#--[ End: BBox generated %s ]' % gid


def _bt_append_generated(lines, gid, text=None, note=None):
    """Append the marked block for `gid` at the end of `lines`. `text` replaces the id's
    fixed template (the homing override carries numbers over from a [safe_z_home]; the
    print macros and aliases their names). `note` is added to the begin marker."""
    eol = _bt_eol(lines)
    if lines and not lines[-1].endswith('\n'):
        lines[-1] += eol
    if lines and lines[-1].strip() != '':
        lines.append(eol)
    lines.append(_bt_generated_begin(gid, note) + eol)
    for text_line in (text if text is not None else _BT_GENERATE[gid]['text']).splitlines():
        lines.append(text_line + eol)
    lines.append(_bt_generated_end(gid) + eol)


def _bt_parse_base_defaults(lines, names):
    """{name: value} for the `variable_<name>:` lines of `[gcode_macro _BT_VARIABLES]` in
    `lines` (the shipped bt_base.cfg), for the names asked for. A value Python can't read
    as a literal is skipped. The last live line wins, as in Klipper."""
    out = {}
    var_re = re.compile(r'^variable_(\w+)\s*:(.*)$')
    for start, end in _bt_section_ranges(lines, 'gcode_macro _BT_VARIABLES'):
        for i in range(start + 1, end):
            raw = lines[i].rstrip('\r\n')
            if _BT_GCODE_LINE_RE.match(raw):
                break
            if _bt_is_comment(raw):
                continue
            m = var_re.match(raw)
            if not m or m.group(1) not in names:
                continue
            text, _ = _bt_split_trailing_comment(m.group(2))
            try:
                out[m.group(1)] = ast.literal_eval(text.strip())
            except (ValueError, SyntaxError):
                continue
    return out


# The edits to the user's own files. Anything not listed is refused.
_BT_COMMENT_SECTION_RES = (re.compile(r'safe_z_home'),
                           re.compile(r'heater_fan (?!bt_)[A-Za-z0-9_.-]+'))
# (section, option) -> value kind
_BT_OVERRIDE_OPTIONS = {
    ('stepper_z', 'position_min'): 'float',
    ('stepper_y', 'position_min'): 'float',
    ('stepper_y', 'position_max'): 'float',
    ('stepper_z', 'endstop_pin'): 'pin',
    ('stepper_z', 'homing_positive_dir'): 'bool',
    ('probe', 'pin'): 'pin',
    ('probe', 'x_offset'): 'float',
    ('probe', 'y_offset'): 'float',
    ('stepper_z', 'homing_speed'): 'posfloat',
    ('stepper_z', 'second_homing_speed'): 'posfloat',
    ('bed_mesh', 'zero_reference_position'): 'xy',
    ('extruder', 'min_temp'): 'float',
    ('extruder', 'min_extrude_temp'): 'float',
    ('extruder', 'max_extrude_cross_section'): 'posfloat',
}
_BT_COMMENT_OPTIONS = {('stepper_z', 'position_endstop')}
# The Y limits the dock calibration may widen: option ->
# True when it is the upper limit. The writer takes them only through _BT_OVERRIDE_OPTIONS,
# and only to widen the travel, never to narrow it.
_BT_Y_LIMIT_OPTIONS = {'position_max': True, 'position_min': False}
# A dock measured this far past a Y limit (mm) is taken for a conservative limit, so the
# calibration offers to widen it; further out is a real problem. The new limit goes this far
# past the measured dock Y (mm).
BT_DOCK_Y_OVERSHOOT_MAX = 3.0
BT_DOCK_Y_LIMIT_BUFFER = 1.0
# (section, option) -> (value kind, placeholder when there is no value anywhere)
_BT_SAVED_OPTIONS = {
    ('probe', 'z_offset'): ('float', 0),
    ('stepper_z', 'position_endstop'): ('float', None),
}
# The PID options are matched by section
# pattern, so they are not keys of the table above: use _bt_saved_option_spec().


def _bt_saved_option_spec(section, option):
    """(value kind, placeholder when no value exists anywhere) for an option
    `move_saved_option` may move into printer.cfg, or None. The two Z options, and `control` /
    `pid_kp` / `pid_ki` / `pid_kd` on [extruder] and [extruderN]. A PID option has no
    placeholder: with no value anywhere it is refused, never invented. The heated bed is never
    moved: BBox doesn't change or advise on its values."""
    spec = _BT_SAVED_OPTIONS.get((section, option))
    if spec is not None:
        return spec
    if option in ('control',) + _BT_IMPORT_PID_OPTIONS \
            and _BT_IMPORT_PID_EXTRUDER_RE.fullmatch(section):
        return ('pidcontrol' if option == 'control' else 'pidnum', None)
    return None


def _bt_coerce_option_value(kind, section, option, value):
    """Validate a value for one of the allow-listed options above; returns the text that
    goes after the colon."""
    where = '[%s] %s' % (section, option)
    if kind in ('float', 'posfloat'):
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value):
            raise BTConfigError("%s: must be a number (got %r)." % (where, value))
        if kind == 'posfloat' and value <= 0:
            raise BTConfigError("%s: must be more than 0 (got %s)." % (where, value))
        return _bt_fmt_num(value)
    if kind == 'pidcontrol':
        if not isinstance(value, str) or value not in _BT_IMPORT_PID_CONTROLS:
            raise BTConfigError("%s: must be %s (got %r)."
                                % (where, ' or '.join(_BT_IMPORT_PID_CONTROLS), value))
        return value
    if kind == 'pidnum':
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or not 0 <= value <= BT_PID_MAX):
            raise BTConfigError("%s: must be a number between 0 and %d (got %r)."
                                % (where, BT_PID_MAX, value))
        return _bt_fmt_num(value)
    if kind == 'bool':
        if isinstance(value, bool):
            return 'true' if value else 'false'
        raise BTConfigError("%s: must be true or false (got %r)." % (where, value))
    if kind == 'pin':
        if not isinstance(value, str) or not _BT_PIN_RE.fullmatch(value):
            raise BTConfigError("%s: %r is not a valid pin." % (where, value))
        return value
    if kind == 'xy':
        if (not isinstance(value, list) or len(value) != 2
                or any(isinstance(v, bool) or not isinstance(v, (int, float))
                       or not math.isfinite(v) for v in value)):
            raise BTConfigError("%s: must be two numbers, X and Y (got %r)." % (where, value))
        return '%s, %s' % (_bt_fmt_num(value[0]), _bt_fmt_num(value[1]))
    raise BTConfigError("%s: unsupported value kind." % (where,))


def _bt_diff_lines(before, after, name, limit=80):
    """A small unified diff of two file texts, as a list of lines, for the preview."""
    out = list(difflib.unified_diff(before.splitlines(), after.splitlines(),
                                    fromfile=name, tofile=name, n=1, lineterm=''))
    if len(out) > limit:
        out = out[:limit] + ['... %d more lines' % (len(out) - limit)]
    return out


# --- Configurator: hotend tools, sensor bypass and migration -------------------------
#
# bt_tools.cfg (next to bt_customize.cfg) holds the per-tool wiring the Setup page writes:
# [extruderN] for N >= 1, their [multi_pin ...] heaters, every [heater_fan bt_*] and any
# per-tool [verify_heater]. T0's [extruder] is the user's own and never moves. Same style
# as above: plain edits on raw lines, tested without Klipper; ToolLogic picks the files
# and runs them inside the all-or-nothing transaction of _cfg_apply.

BT_TOOLS_FILE = 'bt_tools.cfg'
BT_TOOLS_INCLUDE = '[include bt_tools*.cfg]'
BT_TOOL_MIN_TEMP = -273
BT_TOOL_MARK = '# BBox: temporary, removed when the heater test passes'
_BT_TOOL_MARK_RE = re.compile(r'^min_temp\s*:\s*-273\s+# BBox: temporary')
BT_MIGRATED_NOTE = '# Moved to bt_config/bt_tools.cfg by BBox Launchpad'
_BT_EXTRUDER_SECTION_RE = re.compile(r'extruder(0|[1-9][0-9]*)?')
# One option value with no room for a second line or a comment: nothing the user can send
# in a thermistor name may start a new config line.
_BT_SENSOR_TYPE_RE = re.compile(r'[A-Za-z0-9][A-Za-z0-9 _.+/-]{0,63}')
_BT_PINS_RE = re.compile(r'[^,\s]+(\s*,\s*[^,\s]+)*')

_BT_TOOLS_HEADER = """\
# BBox Toolchanger - per-tool hotend wiring.
#
# Written by the BBox Launchpad Setup page (Hotend Tools): [extruder1] and up, their
# [multi_pin ...] heaters, every [heater_fan bt_*] and any per-tool [verify_heater].
# T0's [extruder] stays wherever you keep it. This file is included from
# bt_customize.cfg, and it is safe to edit by hand: the Setup page reads what it finds.
#
# A "min_temp: -273  # BBox: temporary" line marks a tool whose heater has not been
# tested. The heater test removes it; until then Klipper starts even if that tool's
# thermistor is not connected yet.

"""

# The options of T0's own [extruder] the configurator may change (see _cfg_t0_op).
_BT_T0_WIRING = ('heater_pin', 'sensor_pin', 'sensor_type')


def _bt_followers_warning(tools):
    """What is said when T0's sensor_type changes and `tools` (numbers) take theirs from it."""
    return ("Tools without their own sensor_type follow T0's new one: %s. If one of them has "
            "a different sensor, Klipper can shut down at start, even with sensor protection "
            "off" % ', '.join('T%d' % n for n in tools))


BT_BYPASS_BEGIN = '#--[ BBox: sensor bypass - remove when sensors are connected and verified ]'
BT_BYPASS_END = '#--[ end sensor bypass ]'
_BT_BYPASS_BODY = (
    '[extruder]',
    'min_temp: -273',
    'min_extrude_temp: -273',
    '',
    '[gcode_macro _BT_VARIABLES]',
    'variable_sensor_bypass: 1',
)

# Heater test (BT_HEATER_TEST): heat one tool to a harmless temperature and watch every
# extruder's sensor.
BT_HEATER_TEST_TARGET = 60.0
BT_HEATER_TEST_START_MIN = 5.0       # a tool outside 5..50 C at the start has no sensor
BT_HEATER_TEST_START_MAX = 50.0
BT_HEATER_TEST_RISE = 8.0            # the tool's own rise that counts as a pass
BT_HEATER_TEST_NEIGHBOR_RISE = 3.0  # another tool rising this much means crossed wiring
BT_HEATER_TEST_TIMEOUT = 45.0
BT_HEATER_TEST_INTERVAL = 1.0
BT_BYPASS_LOW_TEMP = -50.0           # a loaded min_temp below this means "protection off"


def _bt_section_names(lines):
    """The distinct live section names in `lines`, in order (whitespace-normalized)."""
    names = []
    for line in lines:
        m = _BT_HEADER_RE.match(line)
        if m:
            name = _bt_norm_name(m.group(1))
            if name not in names:
                names.append(name)
    return names


def _bt_tool_of_section(name):
    """Tool number for `extruder` (0) and `extruderN`, else None."""
    m = _BT_EXTRUDER_SECTION_RE.fullmatch(name)
    if not m:
        return None
    return int(m.group(1) or 0)


def _bt_is_z_offset_stub(lines, start, end):
    """True for a section with no live option but `z_offset`: the `[probe]` that
    `move_saved_option` leaves in printer.cfg so SAVE_CONFIG has a place to write the value.
    After a SAVE_CONFIG that stored the value, Klipper comments the line out, leaving a bare
    header, which counts too. Such a section can't define a probe (no pin), so it is not
    "the definition"."""
    rx = _bt_option_re('z_offset')
    for i in range(start + 1, end):
        raw = lines[i].rstrip('\r\n')
        if raw.strip() == '' or _bt_is_comment(raw):
            continue
        if not rx.match(raw):
            return False
    return True


def _bt_own_text(lines):
    """printer.cfg's own lines: everything above the SAVE_CONFIG marker."""
    return lines[:next((i for i, l in enumerate(lines)
                        if l.startswith(_BT_SAVE_CONFIG_MARKER)), len(lines))]


def _bt_is_pid_stub(lines, start, end):
    """True for a section with no live option but `control` / `pid_kp` / `pid_ki` / `pid_kd`
    (any case, as Klipper reads them), or none at all: what `move_saved_option` leaves in
    printer.cfg so SAVE_CONFIG has a place to write a tool's PID (and, once it has, what
    Klipper leaves: a bare header over commented lines)."""
    for i in range(start + 1, end):
        raw = lines[i].rstrip('\r\n')
        if raw.strip() == '' or _bt_is_comment(raw):
            continue
        if not re.match(r'(?i)\s*(?:control|pid_k[pid])\s*[:=]', raw):
            return False
    return True


def _bt_section_option(lines, start, end, option):
    """The last live value of `option` between `start` and `end` (trailing comment
    removed), or None."""
    rx = _bt_option_re(option)
    value = None
    for i in range(start + 1, end):
        raw = lines[i].rstrip('\r\n')
        if _bt_is_comment(raw):
            continue
        m = rx.match(raw)
        if m:
            value = _bt_split_trailing_comment(raw[len(m.group(1)):])[0].strip()
    return value


def _bt_read_var(lines, macro, name):
    """The Python value of the last live `variable_<name>:` line in the
    `[gcode_macro <macro>]` sections of `lines`, or None when there is none. Raises
    BTConfigError for a value spread over several lines or one Python can't read."""
    rx = re.compile(r'^\s*variable_%s\s*:(.*)$' % re.escape(name))
    found = None
    at = None
    for start, end in _bt_section_ranges(lines, 'gcode_macro %s' % macro):
        in_body = False
        for i in range(start + 1, end):
            raw = lines[i].rstrip('\r\n')
            if _BT_GCODE_LINE_RE.match(raw):
                in_body = True
                continue
            if in_body or _bt_is_comment(raw):
                continue
            m = rx.match(raw)
            if m:
                found, at = m.group(1), i
    if found is None:
        return None
    if _bt_value_continues(lines, at):
        raise BTConfigError("variable_%s runs over several lines. Put its value on one "
                            "line first." % (name,))
    try:
        return ast.literal_eval(_bt_split_trailing_comment(found)[0].strip())
    except (ValueError, SyntaxError):
        raise BTConfigError("variable_%s can't be read as a value." % (name,))


# --- Restore-only values: tool offsets and dock positions -------------------------------
#
# Calibration writes these (BT_SAVE_TOOL_OFFSET, BT_CALIBRATE_DOCK) through their own
# commands. BT_IMPORT_SETTINGS puts them back through the writer's `tool_offsets` and `dock`
# ops, which check a value's shape and sanity but are never offered to the Setup pages.

_BT_OFFSET_NAME_RE = re.compile(
    r'(?P<kind>tool_offset|tool_eddy_z|tool_eddy)_(?P<n>\d+)|(?P<synced>tool_eddy_z_synced|tool_eddy_synced)')
_BT_SYNCED_RE = re.compile(r'(?:stale:)?[0-9]{4}-[0-9]{2}-[0-9]{2}')
BT_OFFSET_LIMIT = 100.0          # mm: no tool sits further from T0 than this
BT_EDDY_RAW_LIMIT = 1e9          # a raw sensor reading (Hz): only stops nonsense


def _bt_is_number(value):
    """A finite JSON number (never a bool)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:           # a huge JSON integer
        return False


def _bt_number_list(name, value, count, limit):
    if (not isinstance(value, list) or len(value) != count
            or not all(_bt_is_number(v) for v in value)):
        raise BTConfigError("%s must be a list of %d numbers (got %s)."
                            % (name, count, repr(value)[:60]))
    for v in value:
        if abs(v) > limit:
            raise BTConfigError("%s: %s is beyond the limit of %s." % (name, _bt_fmt_num(v),
                                                                       _bt_fmt_num(limit)))
    return list(value)


def _bt_coerce_offset_value(name, value):
    """The value to write for a calibration variable kept in bt_tool_offsets.cfg, or
    BTConfigError. tool_offset_N [x, y, z], tool_eddy_N [dx, dy], tool_eddy_z_N [] or
    [contrast, standoff, far_gap, rel], and the two *_synced lists of dates."""
    m = _BT_OFFSET_NAME_RE.fullmatch(name) if isinstance(name, str) else None
    if m is None:
        raise BTConfigError(
            "%s is not a calibration value the importer may write." % (name,))
    if m.group('synced'):
        if (not isinstance(value, list) or len(value) > BT_MAX_TOOLS
                or not all(isinstance(v, str) and (v == '' or _BT_SYNCED_RE.fullmatch(v))
                           for v in value)):
            raise BTConfigError(
                "%s must be a list of dates (YYYY-MM-DD, stale:YYYY-MM-DD or empty), at "
                "most %d." % (name, BT_MAX_TOOLS))
        return list(value)
    if int(m.group('n')) >= BT_MAX_TOOLS:
        raise BTConfigError("%s: the tool number must be below %d." % (name, BT_MAX_TOOLS))
    kind = m.group('kind')
    if kind == 'tool_offset':
        return _bt_number_list(name, value, 3, BT_OFFSET_LIMIT)
    if kind == 'tool_eddy':
        return _bt_number_list(name, value, 2, BT_OFFSET_LIMIT)
    if value == []:
        return []                   # never captured
    return _bt_number_list(name, value, 4, BT_EDDY_RAW_LIMIT)


# --- BT_IMPORT_SETTINGS: pure helpers ---------------------------------------------------

BT_IMPORT_MAX_BYTES = 5 * 1024 * 1024       # a real bundle is tens of KB
# The parts of a bundle the importer replays, in the order they are applied: modules first
# (a module's variables need it on), tools before the dock positions (x_locs must match the
# tool count), sections before variables (the Z switch spot is checked against the probe
# offsets), user data last. `raw` is not a part: it is reference only.
BT_IMPORT_PARTS = ('modules', 'tools', 'fans', 'sections', 'dock', 'offsets', 'variables',
                   'bypass', 'saved_variables')
# What APPLY_SAVED= may name: values Klipper keeps in printer.cfg's SAVE_CONFIG block.
BT_IMPORT_SAVED_KINDS = ('z_offset', 'position_endstop', 'pid')
# 'watermark' has no pid_* options: staging them would make Klipper refuse the section.
_BT_IMPORT_PID_CONTROLS = ('pid', 'pid_v')
_BT_IMPORT_PID_OPTIONS = ('pid_kp', 'pid_ki', 'pid_kd')
# The sanity bound for a PID gain, for the importer and the writer alike (so the importer never
# emits a value the writer refuses).
BT_PID_MAX = 10000
# Variables whose rules look at each other (see _cfg_check_cross_fields): restored as one
# unit, so they are never judged against each other's old value.
_BT_IMPORT_CROSS_FIELDS = ('retract_during_dock', 'unretract_during_dock_delta',
                           'toolchanger_type')
# A saved text value (a filament name) must survive SAVE_VARIABLE's command line: no quote,
# backslash, '#', ';' or '*' (all cut or change a gcode argument).
_BT_IMPORT_SAVED_TEXT_RE = re.compile(r"[A-Za-z0-9 +\-_.,()/:%&@!?=<>\[\]~]{0,100}")
_BT_IMPORT_PID_EXTRUDER_RE = re.compile(r'extruder(?:0|[1-9][0-9]*)?')    # never heater_bed
# The options BBox ever has Klipper save with SAVE_CONFIG:
# a section-name pattern, the options, in the order they are reported. Read
# only: nothing here lets the writer touch anything new. The writer's own list is
# _bt_saved_option_spec() (the same pairs).
_BT_SAVED_VALUE_OPTIONS = (
    (re.compile(r'probe'), ('z_offset',)),
    (re.compile(r'stepper_z'), ('position_endstop',)),
    (_BT_IMPORT_PID_EXTRUDER_RE, ('control', 'pid_kp', 'pid_ki', 'pid_kd')),
)
_BT_ANY_HEADER_RE = re.compile(r'^\s*\[\s*([^\]]+?)\s*\]')


def _bt_saved_value_options(section):
    """The allow-listed options (_BT_SAVED_VALUE_OPTIONS) of a section name, in report order."""
    return next((opts for rx, opts in _BT_SAVED_VALUE_OPTIONS if rx.fullmatch(section)), ())


def _bt_saved_candidate_sections(line_lists):
    """The allow-listed section names that appear as a header (indented or not) in any of the
    line lists. Only those are returned, so _natural_key never meets a name such as `[x1\u00b2]`
    (a superscript digit passes isdigit() but not int()): one odd header elsewhere in the tree
    must not silence the whole scan."""
    names = set()
    for lines in line_lists:
        for line in lines:
            m = _BT_ANY_HEADER_RE.match(line)
            if m:
                names.add(_bt_norm_name(m.group(1)))
    return {n for n in names if any(rx.fullmatch(n) for rx, _ in _BT_SAVED_VALUE_OPTIONS)}


# The pairs a BBox feature (the Z calibration) saves; only these make an include-only
# definition a Checklist problem, and only while the Z switch is in use.
_BT_SAVED_Z_PAIRS = frozenset({('probe', 'z_offset'), ('stepper_z', 'position_endstop')})


def _bt_import_option_value(kind, text):
    """The JSON value a `section` op wants for an option whose bundle value is `text` (the
    text from the file). Numbers and true/false become numbers and booleans; anything that
    doesn't read as one stays text, and the writer's own check then refuses it by name."""
    if not isinstance(text, str):
        return text
    if kind in _BT_NUMERIC_OPTION_LIMITS:
        try:
            value = float(text)
        except ValueError:
            return text
        if not math.isfinite(value):
            return text             # nan, inf, 1e999: the writer refuses it by name
        return int(value) if value == int(value) else value
    if kind == 'bool':
        low = text.strip().lower()
        return True if low == 'true' else False if low == 'false' else text
    return text


def _bt_import_is_bbox_file(rel):
    """True for a file BBox owns: under bt_config/ or bbox_toolchanger/. A section defined
    anywhere else is the printer's own (a hardware file), which a base config has already."""
    parts = str(rel or '').replace('\\', '/').split('/')
    return len(parts) > 1 and parts[0] in ('bt_config', 'bbox_toolchanger')


def _bt_import_saved_value(name, value):
    """(ok, reason or the SAVE_VARIABLE VALUE text) for one bt_* user value of the bundle."""
    if not _BT_EXPORT_SAVED_RE.fullmatch(str(name)):
        return False, "not a user setting the importer restores"
    if isinstance(value, bool):
        return False, "a true/false value is not one of the printer's user settings"
    if isinstance(value, int):
        return True, str(value)
    if isinstance(value, float):
        return (True, repr(value)) if math.isfinite(value) else (False, "not a finite number")
    if isinstance(value, str):
        if _BT_IMPORT_SAVED_TEXT_RE.fullmatch(value):
            return True, "'\"%s\"'" % (value,)
        return False, "its text has a character a command line can't carry safely"
    return False, "not a number or text"


def _bt_import_parts(raw):
    """The set of parts to import from SECTIONS=, or all of them when empty."""
    if raw is None or not str(raw).strip():
        return set(BT_IMPORT_PARTS)
    out = set()
    for token in str(raw).replace(';', ',').split(','):
        token = token.strip().lower()
        if not token:
            continue
        if token == 'raw':
            raise BTConfigError("SECTIONS=raw: the raw copies are for reading only and are "
                                "never imported.")
        if token not in BT_IMPORT_PARTS:
            raise BTConfigError("SECTIONS=%s: not a part of the bundle. Choose from: %s."
                                % (token, ', '.join(BT_IMPORT_PARTS)))
        out.add(token)
    return out


def _bt_import_apply_saved(raw):
    """The set of Klipper-kept values APPLY_SAVED= names; empty when it isn't given."""
    if raw is None or not str(raw).strip() or str(raw).strip() == '0':
        return set()
    if str(raw).strip().lower() in ('1', 'all'):
        return set(BT_IMPORT_SAVED_KINDS)
    out = set()
    for token in str(raw).split(','):
        token = token.strip().lower()
        if token not in BT_IMPORT_SAVED_KINDS:
            raise BTConfigError(
                "APPLY_SAVED=%s: choose all, or a list of: %s."
                % (token or '(empty)', ', '.join(BT_IMPORT_SAVED_KINDS)))
        out.add(token)
    return out


def _bt_import_saved_number(text, low, high):
    """float(text) when it is a finite number inside [low, high], else None."""
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) and low <= value <= high else None


# --- Settings export -----------------------------------------------------------------
#
# BT_EXPORT_SETTINGS writes every user-chosen BBox value to one JSON file so a printer can
# be wiped and set up again from values, not from a file layout. Read-only toward the
# config: it only reads files and writes bt_config/bt_settings_export.json. The pure
# helpers below work on raw lines (as _bt_split_lines gives them) and are tested without
# Klipper; ToolLogic._export_bundle decides which files they run on.

BT_SETTINGS_EXPORT_FILE = 'bt_settings_export.json'
BT_SETTINGS_EXPORT_FORMAT = 1
# The printer.cfg block release/install.sh writes (its lines carry trailing dashes).
BT_PRINTER_CFG_BEGIN = '#--[ Begin: BBox Launchpad config files ]'
BT_PRINTER_CFG_END = '#--[ End: BBox Launchpad config files ]'
_BT_EXPORT_DOCK_NAMES = ('x_locs', 'dock_y')
# Calibration data kept in bt_tool_offsets.cfg (see BT_TOOL_OFFSETS_HEADER).
_BT_EXPORT_OFFSET_RE = re.compile(
    r'tool_offset_\d+|tool_eddy_\d+|tool_eddy_z_\d+|tool_eddy_synced|tool_eddy_z_synced')
# Handled by another part of the bundle (the marked bypass block is exported as
# `sensor_bypass`), so not listed as left out.
_BT_EXPORT_HANDLED_ELSEWHERE = frozenset(['sensor_bypass'])
# variables.cfg keys that are the user's own data. Everything else starting with bt_ is
# a runtime statistic (bt_usage_tN, bt_total_changes, bt_success_streak, bt_record_high,
# bt_last_tool*) or unknown, and is not exported; unknown ones are listed as left out.
_BT_EXPORT_SAVED_RE = re.compile(r'bt_(?:(?:name|color|material|temp|map)_\d+|ui_\w+)')
_BT_EXPORT_STATS_RE = re.compile(
    r'bt_(?:usage_t\d+|total_changes|success_streak|record_high|last_tool\w*)')
# What the autosave block holds that the export records (read-only: never replayed by
# the writer). section regex -> options, lower-cased.
_BT_EXPORT_SAVED_CONFIG = (
    (re.compile(r'probe'), ('z_offset',)),
    (re.compile(r'stepper_z'), ('position_endstop',)),
    (re.compile(r'extruder(?:0|[1-9][0-9]*)?|heater_bed'),
     ('control', 'pid_kp', 'pid_ki', 'pid_kd')),
)
_BT_EXPORT_EDDY_OPTIONS = ('coil_x', 'coil_y', 'coil_z')


def _bt_is_shipped_path(path):
    """True for a file inside the shipped bbox_toolchanger/ folder (as written in the
    config, so a symlink into a checkout still counts). Those files hold the defaults;
    the export only wants what the user set."""
    return os.path.basename(os.path.dirname(os.path.abspath(path))) == 'bbox_toolchanger'


def _bt_json_value(value):
    """`value` as plain JSON data (tuples become lists), or raise ValueError when it has
    no JSON form (a set, bytes, NaN, infinity...)."""
    try:
        return json.loads(json.dumps(value, allow_nan=False))
    except (TypeError, ValueError):
        raise ValueError("no plain JSON form")


def _bt_read_all_vars(lines, macro):
    """({name: value}, {name: reason}) for the `variable_<name>:` lines in the
    `[gcode_macro <macro>]` sections of `lines`; the last live line of a name wins, as in
    Klipper. A value Python can't read as a plain literal, or one spread over several
    lines, lands in the second dict instead (with the reason), never in the first."""
    rx = re.compile(r'^\s*variable_(\w+)\s*:(.*)$')
    values, problems = {}, {}
    for start, end in _bt_section_ranges(lines, 'gcode_macro %s' % macro):
        in_body = False
        for i in range(start + 1, end):
            raw = lines[i].rstrip('\r\n')
            if _BT_GCODE_LINE_RE.match(raw):
                in_body = True
                continue
            if in_body or _bt_is_comment(raw):
                continue
            m = rx.match(raw)
            if not m:
                continue
            name = m.group(1)
            values.pop(name, None)
            problems.pop(name, None)
            if _bt_value_continues(lines, i):
                problems[name] = "runs over several lines"
                continue
            try:
                values[name] = _bt_json_value(
                    ast.literal_eval(_bt_split_trailing_comment(m.group(2))[0].strip()))
            except (ValueError, SyntaxError, TypeError, MemoryError, RecursionError):
                problems[name] = "can't be read as a plain value"
    return values, problems


def _bt_parse_save_config(lines):
    """{section: {option: value text}} for the autosave block of printer.cfg (everything
    after the `#*# <--- SAVE_CONFIG` marker), with option names lower-cased. Continuation
    lines (a bed mesh's points) are not kept."""
    out = {}
    inside = False
    section = None
    for line in lines:
        text = line.rstrip('\r\n')
        if not inside:
            inside = text.startswith(_BT_SAVE_CONFIG_MARKER)
            continue
        if not text.startswith('#*#'):
            continue
        content = text[3:]
        if content.startswith(' '):
            content = content[1:]
        if not content.strip() or content[0] in ' \t':
            continue            # blank, or an indented continuation of the option above
        if content.startswith('<---') or content.startswith('DO NOT EDIT'):
            continue
        m = re.match(r'^\[\s*([^\]]+?)\s*\]\s*$', content)
        if m:
            section = ' '.join(m.group(1).split())
            out.setdefault(section, {})
            continue
        m = re.match(r'^([^=:]+?)\s*[=:]\s*(.*?)\s*$', content)
        if m and section is not None:
            out[section][m.group(1).strip().lower()] = m.group(2)
    return out


def _bt_saved_config_record(parsed):
    """The part of _bt_parse_save_config()'s result the export keeps: z_offset,
    position_endstop and the heater PID values."""
    out = {}
    for section, options in parsed.items():
        for rx, wanted in _BT_EXPORT_SAVED_CONFIG:
            if not rx.fullmatch(section):
                continue
            kept = {k: v for k, v in options.items() if k in wanted}
            if kept:
                out[section] = kept
    return out


def _bt_marker_block(lines):
    """The text of the install.sh block in printer.cfg (both marker lines included), or
    None when there is none."""
    begin = None
    for i, line in enumerate(lines):
        if line.startswith(_BT_SAVE_CONFIG_MARKER):
            break
        if begin is None and line.startswith(BT_PRINTER_CFG_BEGIN):
            begin = i
        elif begin is not None and line.startswith(BT_PRINTER_CFG_END):
            return ''.join(lines[begin:i + 1])
    return None


def _bt_export_time():
    return time.strftime('%Y-%m-%dT%H:%M:%S%z')


def _bt_size_x_locs(current, count):
    """`current` padded with placeholders, or cut from the end, to `count` entries.
    Entries that stay are never changed."""
    current = list(current)
    if len(current) >= count:
        return current[:count]
    return current + [BT_XLOCS_PLACEHOLDER] * (count - len(current))


def _bt_tool_marked(lines, header):
    """True when a `[header]` section carries the temporary min_temp line."""
    for start, end in _bt_section_ranges(lines, header):
        if any(_BT_TOOL_MARK_RE.match(lines[i]) for i in range(start + 1, end)):
            return True
    return False


def _bt_tool_mark_on(lines, header):
    """Give the tool the temporary min_temp line (the heater test removes it). A min_temp
    the section already sets is turned off with the '#BBox# ' prefix, so the mark takes
    effect, and comes back when the mark is removed. Returns True if anything changed."""
    ranges = _bt_section_ranges(lines, header)
    if not ranges or _bt_tool_marked(lines, header):
        return False
    rx = _bt_option_re('min_temp')
    for start, end in ranges:
        for i in range(start + 1, end):
            if not _bt_is_comment(lines[i]) and rx.match(lines[i]):
                if _bt_value_continues(lines, i):
                    raise BTConfigError(
                        "min_temp in [%s] runs over several lines. Put it on one line first."
                        % (header,))
                lines[i] = BT_OFF_PREFIX + lines[i]
    end = ranges[-1][1]
    _bt_ensure_eol(lines, end - 1)
    lines.insert(end, 'min_temp: %d    %s%s' % (BT_TOOL_MIN_TEMP, BT_TOOL_MARK, _bt_eol(lines)))
    return True


def _bt_tool_mark_off(lines, header):
    """Remove the temporary min_temp line, and turn back on a min_temp that
    _bt_tool_mark_on switched off. Returns True if anything changed."""
    changed = False
    for start, end in reversed(_bt_section_ranges(lines, header)):
        for i in reversed(range(start + 1, end)):
            if _BT_TOOL_MARK_RE.match(lines[i]):
                del lines[i]
                changed = True
    if not changed:
        return False
    # The turned-off line may be the section's last, which _bt_section_ranges counts as a
    # trailing comment, so look up to the next header instead.
    for start, _ in _bt_section_ranges(lines, header):
        stop = next((j for j in range(start + 1, len(lines)) if _BT_HEADER_RE.match(lines[j])),
                    len(lines))
        for i in range(start + 1, stop):
            if lines[i].startswith(BT_OFF_PREFIX) and _bt_option_re('min_temp').match(
                    lines[i][len(BT_OFF_PREFIX):]):
                lines[i] = lines[i][len(BT_OFF_PREFIX):]
    return True


def _bt_append_tool(lines, n, heater_pin, sensor_pin, sensor_type=None):
    """Append a new `[extruderN]` with its pins and the temporary min_temp line."""
    eol = _bt_eol(lines)
    if lines and not lines[-1].endswith('\n'):
        lines[-1] += eol
    if lines and lines[-1].strip() != '':
        lines.append(eol)
    lines.append('[extruder%d]%s' % (n, eol))
    lines.append('heater_pin: %s%s' % (heater_pin, eol))
    lines.append('sensor_pin: %s%s' % (sensor_pin, eol))
    if sensor_type:
        lines.append('sensor_type: %s%s' % (sensor_type, eol))
    lines.append('min_temp: %d    %s%s' % (BT_TOOL_MIN_TEMP, BT_TOOL_MARK, eol))


def _bt_convert_fan_lines(section_lines, new_header):
    """A copy of a heater_fan section under `new_header`: every line verbatim except the
    header and the `heater:` option (with any continuation lines), which BBox drives itself."""
    out = []
    skipping = False
    rx = _bt_option_re('heater')
    for n, line in enumerate(section_lines):
        if n == 0:
            term = line[len(line.rstrip('\r\n')):]
            rest = _BT_HEADER_RE.sub('', line.rstrip('\r\n'), count=1)
            out.append('[%s]%s%s' % (new_header, rest, term))
            continue
        if skipping:
            if line.strip() and not _bt_is_comment(line) and line[0] in ' \t':
                continue
            skipping = False
        if not _bt_is_comment(line) and rx.match(line):
            skipping = True
            continue
        out.append(line)
    return out


def _bt_bypass_block(lines):
    """(begin, end) line indices of the sensor bypass block, both marker lines included,
    or None. A begin with no end is a damaged block."""
    begin = None
    for i, line in enumerate(lines):
        text = line.strip()
        if text == BT_BYPASS_BEGIN:
            begin = i
        elif text == BT_BYPASS_END and begin is not None:
            return begin, i
    if begin is not None:
        raise BTConfigError(
            "the '%s' block has no '%s' line. Fix or remove it before the configurator "
            "can use it." % (BT_BYPASS_BEGIN, BT_BYPASS_END))
    return None


def _bt_bypass_on(lines):
    """Add the sensor bypass block at the end. Always preceded by one blank line of its own,
    so _bt_bypass_off leaves the file exactly as it was. Returns False if already there."""
    if _bt_bypass_block(lines) is not None:
        return False
    eol = _bt_eol(lines)
    if lines and not lines[-1].endswith('\n'):
        lines[-1] += eol
    lines.append(eol)
    lines.append(BT_BYPASS_BEGIN + eol)
    for text in _BT_BYPASS_BODY:
        lines.append(text + eol)
    lines.append(BT_BYPASS_END + eol)
    return True


def _bt_bypass_off(lines):
    """Remove the sensor bypass block and the blank line _bt_bypass_on put before it."""
    block = _bt_bypass_block(lines)
    if block is None:
        return False
    begin, end = block
    if begin > 0 and lines[begin - 1].strip() == '':
        begin -= 1
    del lines[begin:end + 1]
    return True


def _bt_glob_matches(spec, path):
    """Does the glob `spec` match `path`? Segment by segment, as glob.glob does, so a '*'
    or '?' never crosses a '/' (fnmatch on the whole path would let it)."""
    want, have = spec.split(os.sep), path.split(os.sep)
    return len(want) == len(have) and all(
        fnmatch.fnmatchcase(h, w) for w, h in zip(want, have))


def _bt_has_include_of(lines, base_dir, target):
    """True when a live `[include ...]` line in `lines` (a file in `base_dir`) pulls in
    `target`, by path or by glob."""
    want = os.path.normpath(target)
    for line in lines:
        inc = _bt_include_parse(line)
        if not inc or inc[0]:
            continue
        spec = os.path.normpath(os.path.join(base_dir, inc[1]))
        if _bt_glob_matches(spec, want) or os.path.realpath(spec) == os.path.realpath(want):
            return True
    return False


def _bt_add_include(lines, include_text):
    """Add `include_text` at the end of `lines`."""
    eol = _bt_eol(lines)
    if lines and not lines[-1].endswith('\n'):
        lines[-1] += eol
    if lines and lines[-1].strip() != '':
        lines.append(eol)
    lines.append(include_text + eol)


def _bt_heater_test_verdict(name, base, temps, elapsed):
    """Judge one reading of the heater test. `base` and `temps` map each extruder heater to
    its temperature at the start and now; `name` is the heater under test. None means keep
    going, else (state, message). Another tool rising is checked first: a tool that
    passes must also leave its neighbors alone."""
    for other in sorted(base, key=lambda h: int(h[len('extruder'):] or 0)):
        if other != name and temps[other] - base[other] >= BT_HEATER_TEST_NEIGHBOR_RISE:
            return ('failed', "Heater and sensor look crossed with T%d."
                    % (int(other[len('extruder'):] or 0),))
    if temps[name] - base[name] >= BT_HEATER_TEST_RISE:
        return ('passed', "The sensor rose %.1f C, and no other tool moved."
                % (temps[name] - base[name],))
    if elapsed >= BT_HEATER_TEST_TIMEOUT:
        return ('failed', "No temperature rise.")
    return None


class ToolLogic:
    def __init__(self, printer, config):
        self.config = config
        self.printer = printer
        self.gcode = printer.lookup_object('gcode')
        self.tool_button = printer.lookup_object('gcode_button tool_detect', None)
        self.var_macro = printer.lookup_object('gcode_macro _BT_VARIABLES')

        # Extruder config inheritance has to land before Klipper turns the
        # [extruderN] sections into objects. ToolLogic.__init__ runs from the proxy,
        # which Klipper constructs in its config-section loop (klippy.py:122) -
        # strictly earlier than toolhead.add_printer_objects() (klippy.py:125), where
        # kinematics/extruder.py scans for [extruderN] sections. So this is early
        # enough, whereas klippy:connect / klippy:ready are not.
        self._inherit_report = {}
        self._inherit_error = None
        try:
            self.apply_extruder_inheritance(config)
        except Exception as e:
            # Deliberately not fatal. A long-form config needs nothing from us, and
            # bricking Klipper startup over a bug in here would be a poor trade. A
            # trimmed config that misses out still fails loudly, via Klipper's own
            # "option must be specified" error.
            self._inherit_error = str(e)
            logging.exception("[BBox] extruder config inheritance failed")

        # Optionally set up Z probe endstop if bt_zprobe.cfg is loaded
        self._setup_zprobe(config)

        # Auto-discovery of extruder heaters for [heater_fan bt_*] must land before
        # klippy:ready, when Klipper's PrinterHeaterFan resolves heater names into
        # heater objects. klippy:connect is the last hook that still gets there in time.
        self._auto_fan_report = {}
        # BT_TEST_FAN state. The timer is created lazily and reused across tests;
        # cleanup() restores any fan still under test before a BT_RELOAD swaps us out.
        self._fan_test = None
        self._fan_test_timer = None
        # BT_HEATER_TEST state, the same way: one test at a time, one reusable timer.
        self._heater_test = None
        self._heater_test_timer = None
        # BT_CALIBRATE_Z_SWITCH state while its paper test (TESTZ/ACCEPT) is pending.
        self._zcal = None
        # Configurator (BT_CONFIG_WRITE). The rollback manifest is cleared a minute
        # after klippy:ready unless a configurator write happened since, in which case
        # it is still waiting for the restart that will prove the new config.
        self._config_written_since_ready = False
        self._last_write = None
        self._setup_status = self._setup_status_empty()
        self.printer.register_event_handler('klippy:connect', self._handle_connect)
        self.printer.register_event_handler('klippy:ready', self._handle_ready_checks)
        # klippy:connect only fires once per Klipper start, so after a BT_RELOAD the
        # handler above never runs again. Re-apply directly here so a reloaded instance
        # still reports the mapping. Idempotent: the heater set cannot change without
        # a restart, and klippy:connect overwrites this on a cold start anyway (where
        # it may find only a partial list, depending on config section ordering).
        try:
            self.apply_auto_heater_fans()
        except Exception:
            pass

        self.show_current_state()

        try:
            self.get_z_limit(config)
            self._setup_axis_config(config)
            # Attempt to sync from disk as soon as Python loads the class
            self.sync_and_init_arrays()
        except:
            # If the printer object isn't fully built yet, we'll catch it in the first command
            pass

    def get_z_limit(self, config):
        """Retrieves Z axis endstop position and homing direction to inform safe Z lift during tool changes."""
        try:
            # Access the [stepper_z] section specifically
            z_config = config.getsection('stepper_z')

            # A Z that homes on a probe (probe:z_virtual_endstop, e.g. a BLTouch)
            # has no position_endstop (the probe's z_offset stands in for it) and
            # always homes toward Z min. There is no ceiling endstop to clamp a lift
            # to, so the safe-lift clamp in BT_CHANGE_TOOL falls back to axis_maximum.
            if _bt_is_probe_pin(z_config.get('endstop_pin', '')):
                self.z_pos_endstop = None
                self.z_homing_positive_dir = False
                return

            # 1. Get position_endstop (required for homing axes)
            self.z_pos_endstop = z_config.getfloat('position_endstop', None)
            
            # 2. Get homing_positive_dir
            # If not explicitly in config, you may need to check Klipper's inferred logic
            self.z_homing_positive_dir = z_config.getboolean('homing_positive_dir', None)
            
            if self.z_homing_positive_dir is None:
                # Klipper's internal logic: default True if endstop is near max
                pos_max = z_config.getfloat('position_max')
                pos_min = z_config.getfloat('position_min', 0.0)
                self.z_homing_positive_dir = (abs(self.z_pos_endstop - pos_max) < 
                                    abs(self.z_pos_endstop - pos_min))

        except Exception:
            self.gcode.respond_info("[BBOX] WARNING: exception in get_z_limit()")
            pass

    def _setup_axis_config(self, config):
        """Read X/Y endstop positions, axis max, and homing speeds from config for
        dock calibration. Probe speeds derive from each axis's configured homing_speed
        so calibration adapts to the endstop type in use (physical vs sensorless):
        the user has already tuned homing_speed appropriately for that axis.
        Klipper's default homing_speed is 5.0 mm/s when unset."""
        try:
            x_cfg = config.getsection('stepper_x')
            self.x_min          = x_cfg.getfloat('position_min', 0.0)
            self.x_endstop_pos  = x_cfg.getfloat('position_endstop')
            self.x_max          = x_cfg.getfloat('position_max')
            self.x_homing_speed = x_cfg.getfloat('homing_speed', 5.0, above=0.)
        except Exception:
            self.x_min          = 0.0
            self.x_endstop_pos  = 0.0
            self.x_max          = 215.0
            self.x_homing_speed = 5.0
        try:
            y_cfg = config.getsection('stepper_y')
            self.y_min          = y_cfg.getfloat('position_min', 0.0)
            self.y_endstop_pos  = y_cfg.getfloat('position_endstop')
            self.y_max          = y_cfg.getfloat('position_max')
            self.y_homing_speed = y_cfg.getfloat('homing_speed', 5.0, above=0.)
            # Which end Y homes to, the same way get_z_limit reads Z: the explicit
            # homing_positive_dir, else whichever end the endstop is nearer to.
            self.y_homes_positive = y_cfg.getboolean('homing_positive_dir', None)
            if self.y_homes_positive is None:
                self.y_homes_positive = (abs(self.y_endstop_pos - self.y_max) <
                                         abs(self.y_endstop_pos - self.y_min))
        except Exception:
            self.y_min          = 0.0
            self.y_endstop_pos  = 0.0
            self.y_max          = 218.0
            self.y_homing_speed = 5.0
            # Unknown: the Y-homing rule stays quiet rather than guess from the
            # made-up numbers above.
            self.y_homes_positive = None

    def _setup_zprobe(self, config):
        """Optionally configure the Z probe endstop from bt_zprobe.cfg.
        bt_zprobe.cfg adds zprobe_pin (and related keys) to [bbox_toolchanger].
        If zprobe_pin is absent the feature is gracefully disabled."""
        self.zprobe_pin = None
        pin_desc = config.get('zprobe_pin', None)
        if pin_desc is None:
            return
        try:
            query_endstops = self.printer.load_object(config, 'query_endstops')
            # BT_RELOAD builds a new ToolLogic from the same startup config, but
            # Klipper cannot undo the first instance's pin claim, endstop
            # registration or mcu_identify handler. If it registered 'bbox_zprobe'
            # already, reuse that endstop instead of claiming the pin again.
            held = self._held_zprobe_endstop(query_endstops)
            if held is not None:
                self.zprobe_pin = held
            else:
                ppins = self.printer.lookup_object('pins')
                self.zprobe_pin = ppins.setup_pin('endstop', pin_desc)
                # Register with query_endstops so QUERY_ENDSTOPS shows the switch state
                query_endstops.register_endstop(self.zprobe_pin, 'bbox_zprobe')
            self.zprobe_speed     = config.getfloat('zprobe_speed',                    3.0,   above=0.)
            self.zprobe_lift_speed = config.getfloat('zprobe_lift_speed',              8.0,   above=0.)
            self.zprobe_samples   = config.getint(  'zprobe_samples',                  3,     minval=1)
            self.zprobe_tolerance = config.getfloat('zprobe_samples_tolerance',        0.010, minval=0.)
            self.zprobe_retries      = config.getint(  'zprobe_samples_tolerance_retries', 3,    minval=0)
            self.zprobe_max_descend  = config.getfloat('zprobe_max_descend',               20.0,  above=0.)
            if held is not None:
                # The steppers were attached at startup (klippy:mcu_identify has
                # already fired and will not fire again), so register nothing.
                self.gcode.respond_info(
                    "[BBOX] Z probe: reusing the endstop registered at startup "
                    "(pin: {})".format(pin_desc))
            else:
                # Associate Z steppers with the endstop once kinematics are available.
                # Required so HomingMove knows which stepper to stop on trigger.
                self.printer.register_event_handler(
                    'klippy:mcu_identify', self._handle_zprobe_mcu_identify)
                self.gcode.respond_info("[BBOX] Z probe configured on pin: {}".format(pin_desc))
        except Exception as e:
            self.gcode.respond_info("[BBOX] WARNING: Failed to configure Z probe: {}".format(e))
            self.zprobe_pin = None

    @staticmethod
    def _held_zprobe_endstop(query_endstops):
        """The endstop an earlier ToolLogic registered as 'bbox_zprobe', or None.
        Klipper's query_endstops keeps a public list of (mcu_endstop, name); matching
        is by name only, so another section's endstop is never taken by mistake."""
        for mcu_endstop, name in query_endstops.endstops:
            if name == 'bbox_zprobe':
                return mcu_endstop
        return None

    def _handle_zprobe_mcu_identify(self):
        """Associate all active Z steppers with the Z probe endstop.
        Called during klippy:mcu_identify, before klippy:connect, following
        the same pattern as Klipper's own probe module."""
        if self.zprobe_pin is None:
            return
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        for stepper in kin.get_steppers():
            if stepper.is_active_axis('z'):
                self.zprobe_pin.add_stepper(stepper)
                self.gcode.respond_info(
                    "[BBOX] Z probe: registered stepper '{}'".format(stepper.get_name()))

    # ------------------------------------------------------------------
    # Extruder config inheritance
    # ------------------------------------------------------------------

    def _rebuild_inherit_report(self, config):
        """Recover which options were inherited, by diffing the live config against
        what the user actually wrote.

        status_raw_config is built inside read_main_config(), before any of our
        injection runs, and already includes SAVE_CONFIG values. So options present
        in the live fileconfig but absent from it are exactly the ones we added.
        Used on the BT_RELOAD path, where re-injecting is not an option.
        """
        raw = self._raw_config()
        fileconfig = config.fileconfig
        report = {}
        for section in fileconfig.sections():
            if not section.startswith('extruder'):
                continue
            suffix = section[len('extruder'):]
            if not suffix.isdigit():
                continue
            written = set(raw.get(section, {}))
            inherited = sorted(o for o in fileconfig.options(section)
                               if o not in written)
            if inherited:
                report[section] = inherited
        return report

    def apply_extruder_inheritance(self, config):
        """Fill each [extruderN] (N>=1) with the options it left out, copied from
        [extruder], so a new tool only has to state its own heater_pin/sensor_pin.

        Called from __init__, i.e. while Klipper is still building config-section
        objects and before any extruder exists. ConfigWrapper.has_section() and
        getsection() read the live fileconfig, so sections mutated here are seen in
        full by PrinterExtruder.

        Only options a section did NOT set are added, so explicit per-tool values
        always win - including PID values written by SAVE_CONFIG, which Klipper has
        already merged into this same fileconfig (configfile.py, load_main_config ->
        append_fileconfig '*AUTOSAVE*'). That same merge is what lets T0's tuned
        control/pid_* be inherited as a usable starting point: 'control' has no
        default in heaters.py, so without it a trimmed [extruderN] would not boot.
        """
        # BT_RELOAD re-runs __init__ at runtime. By then the extruders are built and
        # the config has been validated, so injecting is pointless and unwanted.
        # toolhead does not exist yet during the startup pass, which makes it a clean
        # discriminator between the two cases. Rebuild the report rather than leaving
        # it empty, so BT_CHECK_CONFIG keeps telling the truth after a reload.
        if self.printer.lookup_object('toolhead', None) is not None:
            try:
                self._inherit_report = self._rebuild_inherit_report(config)
            except Exception:
                logging.exception("[BBox] could not rebuild inheritance report")
            return self._inherit_report

        fileconfig = config.fileconfig
        if not fileconfig.has_section('extruder'):
            return {}

        # Read through ConfigWrapper so the option is recorded in access_tracking;
        # reading it straight off fileconfig would leave Klipper's unused-option
        # check thinking it was never used, and it would reject [bbox_toolchanger].
        excluded = config.getlist('extruder_inherit_exclude', [])
        skip = _BT_NO_INHERIT.union(o.strip().lower() for o in excluded)

        source = [(opt, fileconfig.get('extruder', opt))
                  for opt in fileconfig.options('extruder')
                  if opt.lower() not in skip]
        if not source:
            return {}

        self._inherit_report = {}
        for i in range(1, 99):
            # break, not continue: this mirrors kinematics/extruder.py, which stops
            # at the first gap. Sections past a gap are ignored by Klipper, so
            # inheriting into them would only make a broken config look healthy.
            section = 'extruder%d' % (i,)
            if not fileconfig.has_section(section):
                break
            applied = []
            for option, value in source:
                if fileconfig.has_option(section, option):
                    continue
                fileconfig.set(section, option, value)
                applied.append(option)
            if applied:
                applied.sort()
                self._inherit_report[section] = applied
                logging.info("[BBox] %s inherited %d option(s) from [extruder]: %s",
                             section, len(applied), ", ".join(applied))
        return self._inherit_report

    # ------------------------------------------------------------------
    # Heater fan auto-discovery + config validation
    # ------------------------------------------------------------------

    def _handle_connect(self):
        try:
            self.apply_auto_heater_fans()
        except Exception:
            logging.exception("[BBox] auto heater_fan discovery failed")

    def _handle_ready_checks(self):
        """klippy:ready can fire before Moonraker has finished (re)subscribing
        its webhooks client to this restart's gcode output, in which case a
        respond_info() sent directly here never reaches Moonraker (no replay
        buffer - it's simply not in the callback list yet). Defer the actual
        report a few seconds so subscription has reliably completed first."""
        reactor = self.printer.get_reactor()
        reactor.register_callback(self._report_ready_checks,
                                   reactor.monotonic() + 3.0)
        # A config that has stayed up this long is proven: drop the rollback manifest.
        reactor.register_callback(self._clear_rollback_manifest,
                                   reactor.monotonic() + BT_ROLLBACK_CLEAR_DELAY)

    def _report_ready_checks(self, eventtime):
        """Run the config validator, reporting only when something is wrong
        so a healthy config adds no console noise to every boot."""
        try:
            self._refresh_setup_status()
        except Exception:
            logging.exception("[BBox] setup status refresh failed")
        try:
            self._restore_tool_without_detect()
        except Exception:
            logging.exception("[BBox] tool_detect 'none' restore failed")
        try:
            problems = self.check_config()
            self._recompute_setup_checks(problems)
            if problems:
                self.gcode.respond_info(
                    "[BBOX] Setup problems (see Setup > Checklist):\n"
                    + "\n".join(problems))
        except Exception:
            logging.exception("[BBox] config check failed")

    def _restore_tool_without_detect(self):
        """tool_detect 'none' only: with no sensor, a restart would otherwise forget
        a mounted tool. Restore current_tool from a 'settled' bt_last_tool record;
        anything else (in transit, printing, missing, out of range) leaves it at -1
        and reports the hint instead. A stale 'tool mounted' record fails safe (an
        empty dock pass); a wrong 'no tool' one would drive a mounted tool into a
        dock - which is why only 'settled' is trusted. Runs in a reactor callback,
        hence _set_var_direct rather than SET_GCODE_VARIABLE."""
        if self.tool_detect_mode() != 'none':
            return
        rec = self._get_saved_vars().get('bt_last_tool')
        n = None
        if isinstance(rec, dict) and rec.get('state') == 'settled':
            try:
                n = int(rec.get('tool'))
            except (TypeError, ValueError):
                n = None
        if n == -1:
            # Settled with no tool mounted: current_tool is already -1, which is
            # right. Silent, or every boot of an idle printer would report it.
            return
        if n is not None and 0 <= n < len(self.get_var('x_locs', [])):
            self._set_var_direct('current_tool', n)
            self.gcode.respond_info(
                "[BBOX] tool_detect is 'none': restored current_tool = T%d from the "
                "last settled record (%s). If that's wrong: BT_FORCE_TOOL_STATE TOOL=<n>."
                % (n, rec.get('time', '?')))
            return
        lines = ["[BBOX] tool_detect is 'none': current_tool not restored (no tool "
                 "mounted, as far as BBox Launchpad knows)."]
        hint = self._last_tool_hint()
        if hint:
            lines.append("    " + hint)
        lines.append("    If a tool is mounted: BT_FORCE_TOOL_STATE TOOL=<n>.")
        self.gcode.respond_info("\n".join(lines))

    def find_extruder_heaters(self):
        """All extruder heaters Klipper actually registered, in numeric order.

        available_heaters is populated during setup_heater() at config-parse time,
        so this is complete by klippy:connect. Sorted numerically rather than left
        in config-parse order so output is deterministic and reads naturally."""
        pheaters = self.printer.lookup_object('heaters')
        found = [n for n in pheaters.available_heaters if _BT_EXTRUDER_RE.match(n)]
        return sorted(found, key=lambda n: int(n[len('extruder'):] or 0))

    def apply_auto_heater_fans(self):
        """Fill in the heater list for every [heater_fan bt_*] section.

        Two kinds, picked per fan by its name, meant to be combined:
          - bt_tool_fan_N: a dedicated fan, driven only by tool N's heater.
          - any other bt_*: a shared fan, driven by every extruder heater.
            bt_hotend_fan is expected (it cools the tool on the toolhead);
            bt_dock_fan (cools every docked tool) is the alternative to
            giving each bay its own bt_tool_fan_N.

        Klipper's PrinterHeaterFan reads `heater` into self.heater_names at config-parse
        time but does not resolve it into heater objects until klippy:ready. Rewriting
        heater_names during klippy:connect therefore reaches the fan before it binds,
        leaving all of Klipper's PWM / kick-start / timer / shutdown-speed logic intact.
        """
        found = self.find_extruder_heaters()
        self._auto_fan_report = {}
        for name, fan_obj in self.printer.lookup_objects(module='heater_fan'):
            short = name.split(' ', 1)[1] if ' ' in name else name
            if not short.startswith('bt_'):
                continue
            m = _BT_TOOL_FAN_RE.match(short)
            if m:
                heater = _tool_fan_heater(int(m.group(1)))
                if heater in found:
                    fan_obj.heater_names = [heater]
                    self._auto_fan_report[short] = [heater]
                    logging.info("[BBox] %s -> %s", name, heater)
                else:
                    # Orphan fan with no tool to cool. Unlike the shared case, an
                    # empty list is right here: Klipper's default heater is
                    # 'extruder', so leaving it alone would silently run this fan
                    # off T0. check_config() reports it as an ERROR.
                    fan_obj.heater_names = []
                    self._auto_fan_report[short] = []
                    logging.warning("[BBox] %s: no [%s] section, fan held off",
                                    name, heater)
                continue
            if short.startswith('bt_tool_fan'):
                # Malformed dedicated-fan name (bt_tool_fan, bt_tool_fan_a). Must not
                # fall through to the shared branch and pick up every heater;
                # check_config() warns about it.
                logging.warning("[BBox] %s: not a valid bt_tool_fan_<N> name, "
                                "not auto-managed", name)
                continue
            if not found:
                # Never assign an empty list: that would silently disable the fan,
                # which is exactly the failure mode this feature exists to remove.
                logging.warning(
                    "[BBox] %s: no extruder heaters found, leaving %s",
                    name, fan_obj.heater_names)
                continue
            fan_obj.heater_names = found
            self._auto_fan_report[short] = found
            logging.info("[BBox] %s -> %s", name, ", ".join(found))
        return self._auto_fan_report

    def _raw_config(self):
        """Raw section/option dict as the user actually wrote it, so the validator
        can tell an explicit setting apart from a Klipper default."""
        configfile = self.printer.lookup_object('configfile')
        eventtime = self.printer.get_reactor().monotonic()
        return configfile.get_status(eventtime).get('config', {})

    def check_config(self):
        """Return a list of problem strings; empty means the config looks healthy."""
        problems = []
        found = self.find_extruder_heaters()

        # 1. Tool count mismatch. The rest of the codebase derives tool count from
        #    x_locs|length at gcode runtime, so a mismatch here is a real silent failure.
        n_locs = len(self.get_var('x_locs', []))
        if n_locs and len(found) != n_locs:
            problems.append(BTProblem(
                "  ERROR: {} but {}. Every tool needs one of each: check the Hotend Tools "
                "and Docks tabs.".format(_bt_count(len(found), 'extruder'),
                                         _bt_count(n_locs, 'docking bay')), 'extruders'))

        if self._inherit_error is not None:
            problems.append(BTProblem(
                "  ERROR: Settings could not be copied from [extruder] to the other tools "
                "({}). They may be incomplete.".format(self._inherit_error), 'extruders'))

        # Fresh-install sanity checks: x_locs/dock_y start as placeholders
        # (BT_XLOCS_PLACEHOLDER) until a dock is calibrated; any other value outside the
        # travel is one somebody set.
        x_locs = self.get_var('x_locs', [])
        if not x_locs:
            problems.append(BTProblem(
                "  ERROR: No tool dock positions are configured.", 'dock_positions'))
        else:
            unset = [i for i, x in enumerate(x_locs) if x >= BT_XLOCS_PLACEHOLDER]
            if unset:
                problems.append(BTProblem(
                    "  ERROR: {}: dock position not calibrated.".format(
                        ", ".join("T%d" % i for i in unset)), 'dock_positions'))
            for i, x in enumerate(x_locs):
                if i not in unset and not (self.x_min <= x <= self.x_max):
                    problems.append(BTProblem(
                        "  ERROR: T{}'s dock position (X {}) is outside the X travel "
                        "({} to {}).".format(i, _bt_fmt_num(x), _bt_fmt_num(self.x_min),
                                             _bt_fmt_num(self.x_max)), 'dock_positions'))

        dock_y = self.get_var('dock_y', None)
        if dock_y is not None and not (self.y_min <= dock_y <= self.y_max):
            if dock_y >= BT_XLOCS_PLACEHOLDER:
                text = "  ERROR: Docking bay Y position not calibrated."
            else:
                text = ("  ERROR: The docking bay position (Y {}) is outside the Y travel "
                        "({} to {}).".format(_bt_fmt_num(dock_y), _bt_fmt_num(self.y_min),
                                             _bt_fmt_num(self.y_max)))
            problems.append(BTProblem(text, 'dock_positions'))

        # YUDX: the in-print closing unretract on load is retract_during_dock minus
        # this delta. _BT_DO_LOAD_TOOL ignores an out-of-range delta (full unretract)
        # with a runtime warning; report it here too so it shows before a print.
        # Quiet when retract_during_dock is 0, since bt_base.cfg pre-defines the delta.
        retract = float(self.get_var('retract_during_dock', 0) or 0)
        delta = float(self.get_var('unretract_during_dock_delta', 0) or 0)
        if retract > 0 and not (0 <= delta < retract):
            problems.append(BTProblem(
                "  WARNING: \"Unretract less during prints\" ({} mm) must be at least 0 "
                "and less than \"Retract while docking\" ({} mm). It is being "
                "ignored.".format(_bt_fmt_num(delta), _bt_fmt_num(retract)),
                'retract_limit'))

        # Only BT_CALIBRATE_DOCK AUTO= reads dock_pitch_x, so zero is not reported.
        try:
            float(self.get_var('dock_pitch_x', 30.0))
        except (TypeError, ValueError):
            problems.append(BTProblem(
                "  ERROR: \"Dock spacing\" ({}) is not a number."
                .format(self.get_var('dock_pitch_x')), 'dock_positions'))

        problems.extend(_bt_tag(self._toolchanger_type_problems(), 'toolchanger_type'))
        problems.extend(self._retract_limit_problems())
        problems.extend(_bt_tag(self._dock_side_problems(), 'y_homing'))

        raw_detect = str(self.get_var('tool_detect', 'sensor')).strip().lower()
        if raw_detect not in ('sensor', 'none'):
            problems.append(BTProblem(
                "  ERROR: The tool detection setting '{}' is not recognized, so a switch "
                "is assumed. Press Change\u2026, or open the Sensors tab."
                .format(self.get_var('tool_detect', 'sensor')), 'tool_detect'))
        if self.tool_detect_mode() == 'none':
            problems.append(BTProblem(
                "  WARNING: Tool detection is off: a failed pick-up or drop-off will not "
                "be noticed.", 'tool_detect'))
        elif self.tool_detect_ignored():
            problems.append(BTProblem(
                "  WARNING: Tool detection is being ignored until Klipper restarts.",
                'tool_detect'))
        elif self.tool_button is None:
            problems.append(BTProblem(
                "  ERROR: Tool detection switch is not configured. Press Set up\u2026, or "
                "open the Sensors tab. BBox Launchpad can also run without one.", 'tool_detect'))

        problems.extend(_bt_tag(self._z_switch_config_problems(), 'z_switch'))

        park = str(self.get_var('idle_park_z', 'home')).strip().lower()
        if park not in ('home', 'none'):
            problems.append(BTProblem(
                "  WARNING: The \"Z when idle\" setting '{}' is not recognized, so Z is "
                "homed. Choose on the Toolchanger tab."
                .format(self.get_var('idle_park_z', 'home')), 'z_switch'))

        if self.printer.lookup_object('pause_resume', None) is None:
            problems.append(BTProblem(
                "  WARNING: [pause_resume] is missing, so a failed tool change stops the "
                "print instead of pausing it.",
                'pause_resume'))

        raw = self._raw_config()
        numbered = sorted(int(s[len('extruder'):]) for s in raw
                          if s.startswith('extruder')
                          and s[len('extruder'):].isdigit())

        # 5. Gap in the extruder numbering. Klipper stops at the first gap, so any
        #    section past it is silently ignored - easy to hit now that a tool is
        #    only a couple of lines and simple to overlook when deleting one.
        if numbered:
            missing = [n for n in range(1, max(numbered) + 1) if n not in numbered]
            if missing:
                problems.append(BTProblem(
                    "  ERROR: {} {} missing. Klipper ignores every tool after a gap in "
                    "the numbering, up to [extruder{}]."
                    .format(", ".join("[extruder%d]" % (n,) for n in missing),
                            "is" if len(missing) == 1 else "are", max(numbered)),
                    'extruders'))

        # No check is needed for a tool that failed to declare its own heater_pin or
        # sensor_pin. Both are in _BT_NO_INHERIT, so a tool can never pick up T0's
        # pin and end up silently sharing it; Klipper rejects the section outright
        # at startup with "option must be specified", long before this ever runs.

        # Cooling answers, and whether there is anything at all to judge them by.
        raw_location = str(self.get_var('hotend_fan_location', '') or '').strip()
        location = raw_location.lower() if raw_location.lower() in BT_FAN_LOCATIONS else ''
        if raw_location and not location:
            problems.append(BTProblem(
                "  WARNING: The hotend fan location '{}' is not recognized. Choose it on "
                "the Hotend Tools tab.".format(raw_location), 'hotend_cooling'))
        toolhead_external = self.get_var('toolhead_fan_external', 0)
        docked_external = self.get_var('docked_fan_external', 0)
        cooling_set_up = self._cooling_set_up(raw)

        tool_fans = {}   # tool index -> [section, ...]
        shared_fans = []
        for section, options in raw.items():
            if not section.startswith('heater_fan '):
                continue
            short = section.split(' ', 1)[1]
            heater_opt = options.get('heater')
            if short.startswith('bt_'):
                m = _BT_TOOL_FAN_RE.match(short)
                if m:
                    tool_fans.setdefault(int(m.group(1)), []).append(section)
                elif short.startswith('bt_tool_fan'):
                    problems.append(BTProblem(
                        "  WARNING: [{}] is not driven by BBox Launchpad: a tool's own fan is named "
                        "bt_tool_fan_ plus the tool number.".format(section),
                        'hotend_cooling'))
                    continue
                else:
                    shared_fans.append(section)
                # 3. Redundant heater: on a managed fan - it is being overridden.
                if heater_opt is not None:
                    problems.append(BTProblem(
                        "  WARNING: [{}] has its own 'heater:' line, which BBox Launchpad ignores."
                        .format(section), 'hotend_cooling'))
            elif cooling_set_up and (heater_opt is None or 'extruder' in heater_opt):
                # With nothing set up, one message covers everything (7, below).
                # 2. Legacy un-migrated fan - catches a rename missed on one printer.
                #    Klipper gives a [heater_fan] with no heater: line 'extruder'.
                #    A fan on exactly one extruder is a dedicated fan, not a shared one.
                heaters = [h.strip() for h in (heater_opt or 'extruder').split(',')
                           if h.strip()]
                if heaters == ['extruder']:
                    # The plain extruder heater is T0's. What the fan can become
                    # follows where the user says their fans are.
                    problems.append(BTProblem(
                        "  WARNING: [{}] follows only T0's heater, so BBox Launchpad doesn't drive "
                        "it for other tools. {}".format(section, _BT_STOCK_FAN_ADVICE[location]),
                        'hotend_cooling'))
                    continue
                problems.append(BTProblem(
                    "  WARNING: [{}] names its own heaters, so BBox Launchpad doesn't manage it. Set "
                    "up the fans on the Hotend Tools tab.".format(section),
                    'hotend_cooling'))

        # 6. Dedicated per-tool fans (bt_tool_fan_N).
        if tool_fans:
            for n, sections in sorted(tool_fans.items()):
                heater = _tool_fan_heater(n)
                if heater not in found:
                    problems.append(BTProblem(
                        "  ERROR: [{}] is for T{}, but there is no T{}. The fan stays "
                        "off.".format(sections[0], n, n),
                        'hotend_cooling'))
                if len(sections) > 1:
                    problems.append(BTProblem(
                        "  WARNING: {} are all T{}'s own fan. Only one is needed."
                        .format(", ".join("[%s]" % s for s in sections), n),
                        'hotend_cooling'))

        # 7. Hotend cooling.
        if found:
            if not cooling_set_up:
                problems.append(BTProblem(_BT_COOLING_NOT_SET_UP, 'hotend_cooling'))
            else:
                problems.extend(_bt_tag(self._cooling_gaps(
                    found, shared_fans, tool_fans, location,
                    toolhead_external, docked_external), 'hotend_cooling'))

        # Nozzle wipe (optional bt_nozzle_wipe.cfg): a rectangle left at the shipped
        # zeros, or narrower than the margin, makes every hot pickup fail.
        wipe_macro = self.printer.lookup_object('gcode_macro _BT_WIPE_VARIABLES', None)
        if wipe_macro is not None:
            w = wipe_macro.variables
            try:
                m = float(w.get('margin', 1.0))
                x0, x1 = float(w.get('x_min', 0)), float(w.get('x_max', 0))
                y0, y1 = float(w.get('y_min', 0)), float(w.get('y_max', 0))
            except (TypeError, ValueError):
                problems.append(BTProblem(
                    "  ERROR: A nozzle wipe setting is not a number. Check the brush "
                    "position on the Modules tab.", 'nozzle_wipe'))
            else:
                area = "X {} to {}, Y {} to {}".format(*[_bt_fmt_num(v)
                                                         for v in (x0, x1, y0, y1)])
                if x0 == x1 == y0 == y1 == 0:
                    problems.append(BTProblem(
                        "  ERROR: The nozzle wipe brush position is not set. Set it on "
                        "the Modules tab.", 'nozzle_wipe'))
                elif x1 - x0 <= 2 * m or y1 - y0 <= 2 * m:
                    problems.append(BTProblem(
                        "  ERROR: The nozzle wipe brush area ({}) is too small for its "
                        "{} mm margin.".format(area, _bt_fmt_num(m)), 'nozzle_wipe'))
                elif not (self.x_min <= x0 and x1 <= self.x_max
                          and self.y_min <= y0 and y1 <= self.y_max):
                    problems.append(BTProblem(
                        "  ERROR: The nozzle wipe brush area ({}) is outside the axis "
                        "travel (X {} to {}, Y {} to {}).".format(
                            area, *[_bt_fmt_num(v) for v in
                                    (self.x_min, self.x_max, self.y_min, self.y_max)]),
                        'nozzle_wipe'))

        problems.extend(_bt_tag(self._prime_config_problems(), 'prime_tools'))
        problems.extend(self._prime_limit_problems())
        problems.extend(self._cold_extrusion_problems())
        problems.extend(self._hotend_tool_problems())
        problems.extend(self._printer_setup_problems())

        return problems

    def _cooling_set_up(self, raw):
        """False only when nothing about hotend cooling has been said or wired for BBox:
        no answer to where the fans are, neither "cooled elsewhere" flag, and no
        [heater_fan bt_*] section. A user's own [heater_fan] doesn't count."""
        return bool(str(self.get_var('hotend_fan_location', '') or '').strip()
                    or self.get_var('toolhead_fan_external', 0)
                    or self.get_var('docked_fan_external', 0)
                    or any(str(s).startswith('heater_fan bt_') for s in raw))

    def _cooling_gaps(self, found, shared_fans, tool_fans, location,
                      toolhead_external, docked_external):
        """The warnings for a partly set up hotend cooling. There are two layouts, and a
        printer is one or the other.

        A toolhead fan ('toolhead', and an unanswered location): the tools carry no fan of
        their own, so each also needs cooling at its dock. [heater_fan bt_hotend_fan] (or
        toolhead_external) covers the mounted tool. Docked tools are covered by
        [heater_fan bt_dock_fan] (every bay), a bt_tool_fan_N (its own bay only), or
        docked_external.
        Fans on the tools ('on_tool'): there is no toolhead fan and no dock fan. A tool's
        fan goes where the tool goes, so its bt_tool_fan_N, or one shared bt_* fan other
        than bt_dock_fan, covers it mounted and docked. Fans that are always powered are
        both "external" flags; one flag alone says nothing and is ignored."""
        own = set(_tool_fan_heater(n) for n in tool_fans)
        problems = []
        if location == 'on_tool':
            if 'heater_fan bt_dock_fan' in shared_fans:
                problems.append(BTProblem(
                    "  WARNING: [heater_fan bt_dock_fan] is a dock fan, but your fans are "
                    "on the tools, so it isn't counted as their cooling. Check the fans on "
                    "the Hotend Tools tab."))
            covered = (any(f != 'heater_fan bt_dock_fan' for f in shared_fans)
                       or (toolhead_external and docked_external))
            bare = [] if covered else [h for h in found if h not in own]
            if bare:
                problems.append(BTProblem(
                    "  WARNING: No fan cools {}, mounted or docked (heat-creep risk). Set "
                    "up the fans on the Hotend Tools tab.".format(self._tool_list(bare))))
            return problems
        if 'heater_fan bt_hotend_fan' not in shared_fans and not toolhead_external:
            problems.append(BTProblem(
                "  WARNING: BBox Launchpad drives no fan for the tool on the toolhead. Set one up on "
                "the Hotend Tools tab. If another output already drives it, say so there."))
        if 'heater_fan bt_dock_fan' not in shared_fans and not docked_external:
            missing = [h for h in found if h not in own]
            if missing:
                problems.append(BTProblem(
                    "  WARNING: No fan cools {} while docked (heat-creep risk). Set up the "
                    "fans on the Hotend Tools tab.".format(self._tool_list(missing))))
        return problems

    def _tool_list(self, heaters):
        return ", ".join(self._tool_label(h) for h in heaters)

    def _settings_config(self):
        """Klipper's loaded settings (defaults filled in), as opposed to _raw_config()'s
        as-written view. Empty when unavailable."""
        configfile = self.printer.lookup_object('configfile')
        eventtime = self.printer.get_reactor().monotonic()
        return configfile.get_status(eventtime).get('settings', {}) or {}

    @staticmethod
    def _tool_label(heater):
        return 'T%d' % (int(heater[len('extruder'):] or 0),)

    def _retract_limit_problems(self):
        """YUDX limits: more than 12mm of retract, or more than 3mm of unretract delta,
        works but is almost certainly a typo. The writer refuses a retract above 12
        outright; this reports it when it came in some other way."""
        problems = []
        if self._toolchanger_type() != 'yudx':
            return problems
        retract = float(self.get_var('retract_during_dock', 0) or 0)
        delta = float(self.get_var('unretract_during_dock_delta', 0) or 0)
        if retract > 12:
            problems.append(BTProblem(
                "  WARNING: \"Retract while docking\" is {} mm. More than 12 mm is very "
                "unusual: check it.".format(_bt_fmt_num(retract)), 'retract_limit'))
        # An out-of-range delta (negative, or not below the retract) already has its
        # own warning in check_config; don't add a second for the same value.
        if 3 < delta < retract:
            problems.append(BTProblem(
                "  WARNING: \"Unretract less during prints\" is {} mm. More than 3 mm "
                "is very unusual: check it.".format(_bt_fmt_num(delta)), 'retract_limit'))
        return problems

    def _cold_extrusion_problems(self):
        """YUDX moves filament with the tool cold, which Klipper only allows when
        min_extrude_temp is 0 or below on every tool."""
        problems = []
        if self._toolchanger_type() != 'yudx':
            return problems
        settings = self._settings_config()
        blocked = []
        for heater in self.find_extruder_heaters():
            try:
                temp = float(settings.get(heater, {}).get('min_extrude_temp'))
            except (TypeError, ValueError):
                continue
            if temp > 0:
                blocked.append(self._tool_label(heater))
        if blocked:
            problems.append(BTProblem(
                "  WARNING: YUDX moves filament while the tool is cold, which Klipper "
                "refuses on {}. The Setup checklist can allow it."
                .format(", ".join(blocked)), 'cold_extrusion'))
        return problems

    def _prime_limit_scan(self):
        """(amount, length, over, worst) for prime tools, or None when it isn't in use or
        the numbers are unavailable. `over` is {limit: [tool labels]} for the tools whose
        extrusion cross-section limit the purge would exceed; `worst` is the largest
        cross-section the purge needs (mm^2) among them, 0.0 when none is over."""
        macro = self.printer.lookup_object('gcode_macro _BT_PRIME_VARIABLES', None)
        if macro is None:
            return None
        try:
            if float(macro.variables.get('enabled', 1)) == 0:
                return None
            amount = float(macro.variables.get('extrude_amt'))
            length = float(macro.variables.get('line_length'))
        except (TypeError, ValueError):
            return None
        if length <= 0 or amount <= 0:
            return None
        settings = self._settings_config()
        over = {}      # limit -> [labels]
        worst = 0.0
        for i in range(len(self.get_var('x_locs', []))):
            heater = 'extruder' if i == 0 else 'extruder%d' % (i,)
            sect = settings.get(heater, {})
            try:
                diameter = float(sect.get('filament_diameter'))
                limit = float(sect.get('max_extrude_cross_section'))
            except (TypeError, ValueError):
                continue
            area = amount * math.pi * (diameter / 2.0) ** 2 / length
            if area > limit:
                over.setdefault(limit, []).append('T%d' % (i,))
                worst = max(worst, area)
        return amount, length, over, worst

    def _prime_limit_problems(self):
        """BT_PRIME_TOOLS purges a line while extruding, and Klipper rejects any move
        whose extrusion cross-section (filament pushed per mm of travel, as an area)
        exceeds the extruder's max_extrude_cross_section. Only checked when prime
        tools is included and enabled. Silent when the numbers are unavailable."""
        problems = []
        scan = self._prime_limit_scan()
        if scan is None:
            return problems
        _, _, over, worst = scan
        if over:
            groups = "; ".join("{} (limit {:.2f} mm\u00b2)".format(", ".join(tools), limit)
                               for limit, tools in sorted(over.items()))
            problems.append(BTProblem(
                "  WARNING: The prime tools purge needs an extrusion limit of about "
                "{:.2f} mm\u00b2, more than {} allow. Klipper will reject it. The Setup "
                "checklist can raise the limit.".format(worst, groups), 'prime_limits'))
        return problems

    def _section_files(self):
        """{section name: [files that define it]} across the include tree, in read
        order. A commented-out section (or one BBox turned off with a '#BBox# ' prefix)
        is not a header, so it doesn't count."""
        found = {}
        real_root = os.path.realpath(self.printer.get_start_args()['config_file'])
        for path in self._walk_includes():
            try:
                lines = _bt_split_lines(self._cfg_read_text(path))
            except BTConfigError:
                continue
            is_root = os.path.realpath(path) == real_root
            for line in lines:
                if is_root and line.startswith(_BT_SAVE_CONFIG_MARKER):
                    break
                m = _BT_HEADER_RE.match(line)
                if not m:
                    continue
                files = found.setdefault(' '.join(m.group(1).split()), [])
                if path not in files:
                    files.append(path)
        return found

    def _duplicate_section_problems(self):
        problems = []
        try:
            sections = self._section_files()
        except Exception:
            logging.exception("[BBox] could not scan the config files for duplicates")
            return problems
        tree = list(self._walk_includes()) if sections else []
        holders = self._pid_placeholder_tools(tree, self._read_lines)
        root = os.path.realpath(self.printer.get_start_args()['config_file'])
        for name, files in sections.items():
            if _bt_tool_of_section(name) in holders:
                # printer.cfg's PID-only section is not a second definition of the tool,
                # but a PID option live there and in another file still is a clash.
                overlap = self._pid_overlap(name, tree, self._read_lines)
                if overlap:
                    others = []
                    for _, paths in overlap:
                        others += [p for p in paths if p not in others]
                    problems.append(BTProblem(
                        "  WARNING: [{}] {} is set in both printer.cfg and {}. Klipper "
                        "silently uses only one."
                        .format(name, ", ".join(o for o, _ in overlap),
                                ", ".join(self._cfg_rel(p) for p in others)),
                        'duplicate_section'))
                files = [f for f in files if os.path.realpath(f) != root]
            if len(files) < 2:
                continue
            # [extruder] is exempt: splitting it across files is a deliberate pattern.
            if not (re.match(r'^extruder[1-9]\d*$', name)
                    or name.startswith('heater_fan bt_')
                    or name == 'gcode_button tool_detect'
                    or re.match(r'^mcu \S+$', name)):
                continue
            problems.append(BTProblem(
                "  WARNING: [{}] is defined in more than one file ({}). Klipper merges "
                "them silently, which can hide a pin conflict."
                .format(name, ", ".join(self._cfg_rel(f) for f in files)),
                'duplicate_section'))
        return problems

    def _printer_setup_problems(self):
        """The printer's own prerequisites: sections BBox relies on, the homing override
        and the print macros, and sections defined twice."""
        problems = []
        for name, why in (
                ('save_variables', "BBox Launchpad keeps its tool state in it"),
                ('virtual_sdcard', "printing needs it"),
                ('respond', "BBox Launchpad's console messages need it"),
                ('fan', "the part fan macros need it")):
            if self.printer.lookup_object(name, None) is None:
                problems.append(BTProblem(
                    "  ERROR: [{}] is missing: {}.".format(name, why),
                    'required_sections'))

        raw = self._raw_config()
        start = self._print_macro_name(raw, _BT_PRINT_START_NAMES)
        end = self._print_macro_name(raw, _BT_PRINT_END_NAMES)
        missing = ['%s (or %s)' % names
                   for found, names in ((start, _BT_PRINT_START_NAMES),
                                        (end, _BT_PRINT_END_NAMES)) if found is None]
        if missing:
            problems.append(BTProblem(
                "  WARNING: Missing print macro{}: {}. BBox Launchpad needs {} to start and end "
                "prints.".format("" if len(missing) == 1 else "s", ", ".join(missing),
                                 "it" if len(missing) == 1 else "both"),
                'homing_macros'))
        problems.extend(self._print_macro_call_problems(raw, start, end))

        problems.extend(self._y_first_problems())
        problems.extend(self._duplicate_section_problems())
        problems.extend(self._saved_values_problems(raw))
        return problems

    def _saved_in_includes(self):
        """Values Klipper would store with SAVE_CONFIG that an included file defines.
        Read-only. Returns a new dict
        each call: {section: {option: {'files': [{'file', 'line'}], 'saved': bool}}}, only
        for allow-listed pairs (_BT_SAVED_VALUE_OPTIONS) that at least one include file
        defines. `files` are relative to the config folder, never printer.cfg itself (its
        own text is rewritten by SAVE_CONFIG; only an include conflicts), in the order
        Klipper reads them, `line` counted from 1. `saved` is True when printer.cfg's
        SAVE_CONFIG block holds the option too (the include silently wins then).
        Built on _walk_includes_ordered(), so the include rule is Klipper's. The options are
        found as Klipper's parser reads them (_bt_klipper_option_defs): the name without
        regard to case, an indented option, a file whose lines end in a bare CR, and an
        included file past a `#*#` marker. A symlinked include is named as written in the
        config, not by its real path."""
        root = self.printer.get_start_args()['config_file']
        real_root = os.path.realpath(root)
        pieces = [(path, start, lines) for path, start, lines in self._walk_includes_ordered()
                  if os.path.realpath(path) != real_root]
        names = _bt_saved_candidate_sections(lines for _, _, lines in pieces)
        try:
            root_lines = _bt_split_lines(self._cfg_read_text(root))
        except BTConfigError:
            root_lines = []
        found = {}
        for section in sorted(names, key=self._natural_key):
            for option in _bt_saved_value_options(section):
                files, seen = [], set()
                for path, start, lines in pieces:
                    for i in _bt_klipper_option_defs(lines, section, option, strict=False):
                        key = (os.path.realpath(path), start + i)
                        if key not in seen:
                            seen.add(key)
                            files.append({'file': self._cfg_rel_link(path),
                                          'line': start + i + 1})
                if files:
                    entry = {'files': files,
                             'saved': _bt_saved_block_has(root_lines, section, option, fold=True)}
                    if self._runs_watermark(section):
                        entry['watermark'] = True
                    found.setdefault(section, {})[option] = entry
        return found

    def _saved_shadowed_by_own_text(self):
        """Values the SAVE_CONFIG block holds that printer.cfg's OWN text (above the marker)
        defines too. Klipper uses the regular line and silently drops the saved one, the same
        symptom as an include's shadow, but SAVE_CONFIG itself is not blocked (it comments
        the own copy out), which is why _saved_in_includes() leaves printer.cfg out. Read-only,
        a new dict each call: {section: {option: {'file': 'printer.cfg', 'lines': [n, ...]}}},
        `lines` counted from 1, for the allow-listed pairs (_BT_SAVED_VALUE_OPTIONS) only.
        Read as Klipper reads it (_bt_klipper_option_defs)."""
        root = self.printer.get_start_args()['config_file']
        try:
            lines = _bt_split_lines(self._cfg_read_text(root))
        except BTConfigError:
            return {}
        cut = next((i for i, l in enumerate(lines) if l.startswith(_BT_SAVE_CONFIG_MARKER)),
                   len(lines))
        body = lines[:cut]
        found = {}
        for section in sorted(_bt_saved_candidate_sections([body]), key=self._natural_key):
            for option in _bt_saved_value_options(section):
                at = _bt_klipper_option_defs(body, section, option, strict=False)
                if at and _bt_saved_block_has(lines, section, option, fold=True):
                    entry = {'file': self._cfg_rel_link(root), 'lines': [i + 1 for i in at]}
                    if self._runs_watermark(section):
                        entry['watermark'] = True
                    found.setdefault(section, {})[option] = entry
        return found

    def _runs_watermark(self, section):
        """True when Klipper is running `section` on watermark control. BBox leaves such a
        heater alone: changing its control strands options (max_delta, the gains) that stop
        Klipper from starting."""
        try:
            return self._settings_config().get(section, {}).get('control') == 'watermark'
        except Exception:
            return False

    def _saved_values_problems(self, raw):
        """The "Saved values" Checklist row (1.3, decided option c). A value an include and
        the SAVE_CONFIG block both hold is always a warning: the saved one is ignored. A value
        only an include holds is a warning only for the two a BBox feature saves (the Z
        calibration's z_offset and position_endstop) while the Z switch is in use with a
        [probe]; PID is never reported that way. One problem per section."""
        try:
            found = self._saved_in_includes()
        except Exception:
            logging.exception("[BBox] saved-values scan failed")
            return []

        def items(section, options):
            return "; ".join("{} is set in {}".format(o, ", ".join(
                "{} (line {})".format(f['file'], f['line']) for f in options[o]['files']))
                for o in options)
        z_in_use = self._z_switch_setting() == BT_Z_SWITCH_ON and 'probe' in raw
        problems = []
        for section, options in found.items():
            shadowed = {o: e for o, e in options.items() if e['saved']}
            if shadowed:
                message = ("  WARNING: [{}] {}, so the {} SAVE_CONFIG saved {} ignored."
                           .format(section, items(section, shadowed),
                                   *(("value", "is") if len(shadowed) == 1
                                     else ("values", "are"))))
                if any(e.get('watermark') for e in shadowed.values()):
                    message += " BBox Launchpad leaves a heater on watermark control alone."
                problems.append(BTProblem(message, 'saved_values'))
            needed = {o: e for o, e in options.items()
                      if not e['saved'] and z_in_use and (section, o) in _BT_SAVED_Z_PAIRS}
            if needed:
                problems.append(BTProblem(
                    "  WARNING: SAVE_CONFIG can't store {} yet: [{}] {}. BBox Launchpad's Z "
                    "calibration needs to save {}.".format(
                        "this" if len(needed) == 1 else "these", section,
                        items(section, needed), "it" if len(needed) == 1 else "them"),
                    'saved_values'))
        try:
            own = self._saved_shadowed_by_own_text()
        except Exception:
            logging.exception("[BBox] saved-values own-text scan failed")
            own = {}
        def own_items(options):
            return "; ".join("{} is set in {} (line {})".format(
                o, e['file'], ", ".join(str(n) for n in e['lines']))
                for o, e in options.items())
        def ignored(options):
            return ("the saved value is ignored, and the next SAVE_CONFIG drops it"
                    if len(options) == 1 else
                    "the saved values are ignored, and the next SAVE_CONFIG drops them")
        for section, options in own.items():
            included = found.get(section, {})
            alone = {o: e for o, e in options.items() if o not in included}
            if alone:
                message = "  WARNING: [{}] {}, so {}.".format(
                    section, own_items(alone), ignored(alone))
                if not any(e.get('watermark') for e in alone.values()):
                    one = sum(len(e['lines']) for e in alone.values()) == 1
                    message += " To keep the saved {}, remove {} and restart first.".format(
                        "value" if len(alone) == 1 else "values",
                        "that line" if one else "those lines")
                problems.append(BTProblem(message, 'saved_values'))
            both = {o: e for o, e in options.items() if o in included}
            if both:
                # removing printer.cfg's line would only hand the option to the include
                problems.append(BTProblem(
                    "  WARNING: [{}] {} and in an included file, so {}.".format(
                        section, own_items(both), ignored(both)), 'saved_values'))
        return problems

    def _print_macro_call_problems(self, raw, start, end):
        """What the user's own print macros have to call for BBox.
        Read-only: it warns and shows the line.
        It never edits the macro; the user's own macro is changed only by the
        `macro_lines` op, from a preview the user accepted.
        `start` / `end` are the macro names found (or None), each
        judged on its own. A feature that is off says nothing, and neither does a call
        that is present while it is off (BT_REFINE_Z then reports "not needed")."""
        problems = []
        # Where the user adds a line: their own macro, even when BBox's alias is in front.
        start_own = self._print_macro_own_name(raw, start)
        end_own = self._print_macro_own_name(raw, end)
        if end and not self._macro_calls_command(raw, end, 'BT_PRINT_END'):
            problems.append(BTProblem(
                "  WARNING: {0} never calls BT_PRINT_END. Add the line BT_PRINT_END to "
                "{1}, before TURN_OFF_HEATERS. This ensures any loaded tool will be "
                "docked and that toolchanger states are reset."
                .format(end, end_own), 'print_end_calls'))
        if (start and self._z_switch_setting() == BT_Z_SWITCH_ON and 'probe' in raw
                and not self._macro_calls_command(raw, start, 'BT_REFINE_Z')):
            problems.append(BTProblem(
                "  WARNING: {0} never calls BT_REFINE_Z. Add the line BT_REFINE_Z to {1}, "
                "after G28 and after the bed has heated. This refines Z for each print."
                .format(start, start_own), 'print_start_refine'))
        if (start and self._module_state('_BT_PRIME_VARIABLES') == 'enabled'
                and not self._macro_calls_command(raw, start, 'BT_PRIME_TOOLS')):
            problems.append(BTProblem(
                "  WARNING: {0} never calls BT_PRIME_TOOLS. Add the line BT_PRIME_TOOLS "
                "TOOLS={{used_tools}} to {1}, before its final M109. If it has no "
                "used_tools list, put {{% set used_tools = params.USED_TOOLS|default(([0] "
                "* initial_tool + [1]) | join(',')) %}} above it."
                .format(start, start_own), 'print_start_prime'))
        if start and self._heats_without_tool(raw, start_own):
            problems.append(BTProblem(
                "  WARNING: {0} heats a hotend without a T, so it heats nothing until a tool "
                "is picked up. Give its M104 and M109 the first tool's T, for example M109 "
                "S{{extruder_temp}} T{{params.INITIAL_TOOL|default(0)|int}} in {0}."
                .format(start_own), 'print_start_heat_tool'))
        if start and not self._macro_reads_word(raw, start, 'INITIAL_TOOL'):
            problems.append(BTProblem(
                "  WARNING: {0} never reads INITIAL_TOOL, so the print's first tool is not "
                "picked up. Add T{{params.INITIAL_TOOL|default(0)|int}} to {1} after its "
                "final M109, and give its M104 and M109 the same T."
                .format(start, start_own), 'print_start_tool'))
        return problems

    @classmethod
    def _heats_without_tool(cls, raw, macro):
        """True when the macro's own text has an M104/M109 that heats (S other than a literal
        0) and names no T. Its helpers are not read: BBox edits only the macro the user owns."""
        return any(
            _bt_heat_line(line.strip()) in ('plain', 'mixed')
            for gcode in cls._gcode_macros(raw).get(str(macro).upper(), ())
            for line in cls._uncommented_lines(gcode, upper=False))

    def _y_first_problems(self):
        """The Y-first homing requirement: Klipper's G28 homes X before Y
        whatever order it is written in, and a head that starts inside a dock bay must not
        move in X first. Met by BBox's own generated [homing_override], or by the user's own
        once they confirm it (BBox can't verify a user's override by reading its text)."""
        try:
            homing = self._homing_facts()
        except Exception:
            logging.exception("[BBox] could not work out the homing state")
            return []
        if homing['y_first_met']:
            return []
        if homing['override']:
            text = ("  WARNING: BBox Launchpad can't tell whether your [homing_override] homes Y "
                    "before X. If it does, tick \"My homing homes Y before X\" on the "
                    "Setup checklist.")
        elif homing['safe_z_home'] is not None:
            text = ("  WARNING: With [safe_z_home], X homes before Y, which can drag the "
                    "toolhead through docked tools. The Setup checklist can replace it, or "
                    "show the lines to merge.")
        else:
            text = ("  WARNING: Homing moves X before Y, which can drag the toolhead "
                    "through docked tools. The Setup checklist can add a homing override "
                    "that homes Y first.")
        return [BTProblem(text, 'y_first_homing')]

    def _homing_generated(self):
        """True when bt_customize.cfg holds BBox's marked, generated homing block."""
        try:
            lines = _bt_split_lines(self._cfg_read_text(self._bt_customize_path()))
        except Exception:
            return False
        begin = _bt_generated_begin('homing')
        return any(line.rstrip('\r\n') == begin for line in lines)

    def _homing_facts(self):
        """What the Y-first check and the Z switch page read about homing:
        override (a [homing_override] is loaded), safe_z_home (its settings, z_hop_speed
        included, or None), z_travel and z_homes (for the lift field),
        generated (BBox's marked block is in bt_customize.cfg), confirmed (the user's tick
        AND an override is loaded), calls_home_z (a loaded override reaches BT_HOME_Z) and
        y_first_met (BBox's block with an override actually loaded, or confirmed). The marker
        alone isn't enough: with its header deleted, or before the restart that loads it,
        Klipper is still homing X first."""
        raw = self._raw_config()
        lower = {str(k).lower() for k in raw}
        override = 'homing_override' in lower
        szh = None
        if 'safe_z_home' in lower:
            loaded = self._settings_config().get('safe_z_home', {}) or {}

            def num(value, default):
                try:
                    return float(value)
                except (TypeError, ValueError):
                    return default
            xy = loaded.get('home_xy_position')
            try:
                xy = [float(v) for v in xy] if xy is not None else None
            except (TypeError, ValueError):
                xy = None
            szh = {'z_hop': num(loaded.get('z_hop'), 0.0), 'home_xy_position': xy,
                   'z_hop_speed': num(loaded.get('z_hop_speed'), _BT_LIFT_SPEED_DEFAULT),
                   'speed': num(loaded.get('speed'), 50.0),
                   'move_to_previous': bool(loaded.get('move_to_previous', False))}
        generated = self._homing_generated()
        confirmed = bool(override and self.get_var('homing_y_first_confirmed', 0))
        try:
            z_homes = self._z_homes_to()
        except Exception:
            z_homes = None
        return {'override': override, 'safe_z_home': szh, 'generated': generated,
                'confirmed': confirmed,
                # What the lift field of the homing dialog needs: the Z travel for its
                # upper limit, and which end Z homes at ('min', 'max', 'probe' or None).
                'z_travel': self._z_travel(), 'z_homes': z_homes,
                'calls_home_z': bool(override and self._calls_bt_home_z(raw)),
                'y_first_met': bool((generated and override) or confirmed)}

    @staticmethod
    def _uncommented_lines(gcode, upper=True):
        """The lines of one `gcode` option with the comments taken out (a {# jinja comment
        #}, text after `;` or ` #`), upper-cased unless `upper` is False. The one comment
        rule every scan of a macro's text shares."""
        text = re.sub(r'\{#.*?#\}', '', str(gcode or ''), flags=re.S)
        for line in text.splitlines():
            line = re.split(r';|(?:^|\s)#', line, maxsplit=1)[0]
            yield line.upper() if upper else line

    @classmethod
    def _code_lines(cls, gcode):
        """The lines of one `gcode` option as the call checks read them: comments out
        (_uncommented_lines) and Jinja tags and expressions ({% ... %}, {{ ... }},
        { ... }) taken out so a name inside one (`params.BED`) is not read as a macro.
        Quoted strings are left in: the one quoted form that counts (a wrapper macro
        called as W MACRO="X") needs them, so _line_has_command takes them out itself."""
        for line in cls._uncommented_lines(gcode):
            line = re.sub(r'\{%.*?%\}|\{\{.*?\}\}', ' ', line)
            yield re.sub(r'\{[^{}]*\}', ' ', line)

    @staticmethod
    def _line_has_command(line, command):
        """True when `line` (from _code_lines) calls `command` (upper case). Not the
        command as part of a longer name (`BT_REFINE_Z_X`, `XBT_REFINE_Z`), and not inside
        a quoted string (`RESPOND MSG="run BT_REFINE_Z"`). The one quoted form that does
        count is a `MACRO=` argument (a user wrapper macro that runs another): `MACRO=BT_REFINE_Z` or
        `MACRO="BT_REFINE_Z"`."""
        name = r'(?<![A-Z0-9_])' + re.escape(command) + r'(?![A-Z0-9_])'
        if re.search(r'\bMACRO\s*=\s*["\']?' + name, line):
            return True
        return bool(re.search(name, re.sub(r'"[^"]*"|\'[^\']*\'', ' ', line)))

    @classmethod
    def _calls_command(cls, raw, command):
        """True when any section's `gcode` option calls `command` (upper case), through a
        helper macro or not. The line rule is _line_has_command's; for one macro and what
        it calls, use _macro_calls_command."""
        for opts in raw.values():
            for line in cls._code_lines(opts.get('gcode', '')):
                if cls._line_has_command(line, command):
                    return True
        return False

    @staticmethod
    def _gcode_macros(raw):
        """{NAME: [gcode, ...]} for every [gcode_macro NAME] in a raw config. Klipper
        registers the command as the section's name upper-cased (gcode_macro.py:
        `self.alias = name.upper()`), so that is the key; a name written twice in
        different cases keeps both bodies."""
        out = {}
        for section, opts in raw.items():
            parts = str(section).split()
            if len(parts) != 2 or parts[0] != 'gcode_macro':
                continue
            gcode = opts.get('gcode', '') if isinstance(opts, dict) else ''
            out.setdefault(parts[1].upper(), []).append(gcode)
        return out

    @classmethod
    def _line_invokes(cls, line, command):
        """Stricter than _line_has_command: `command` is the line's own command word, or
        a wrapper's MACRO= argument. A name that is only passed along (`M117 PRINT_START`)
        is not a call."""
        words = line.split()
        if words and words[0] == command:
            return True
        return bool(re.search(r'\bMACRO\s*=\s*["\']?' + re.escape(command)
                              + r'(?![A-Z0-9_])', line))

    @classmethod
    def _macro_chain(cls, raw, macro, calls=None):
        """`macro` and the macros it calls, as (names in the order found, {NAME: [gcode]}).
        A call is a `MACRO=` argument to a wrapper macro or a plain macro-call line, which
        includes the PRINT_START -> START_PRINT alias; the line rule is _line_has_command's,
        so comments, quoted text and longer names do not count and a call inside a Jinja
        {% if %} does (it cannot be evaluated). Helpers are followed at most
        _BT_MACRO_CALL_DEPTH deep, each macro once, so a cycle ends. Names are
        case-insensitive, like Klipper's. `calls(code_line, text_line, NAME)` narrows
        which calls are followed; text_line is the same line with its Jinja left in."""
        if calls is None:
            def calls(code_line, text_line, name):
                return cls._line_has_command(code_line, name)
        macros = cls._gcode_macros(raw)
        start = str(macro).upper()
        seen = {start}
        order = []
        level = [start]
        for _ in range(_BT_MACRO_CALL_DEPTH):
            order.extend(level)
            following = []
            for name in level:
                for gcode in macros.get(name, ()):
                    for text, line in zip(cls._uncommented_lines(gcode, upper=False),
                                          cls._code_lines(gcode)):
                        for callee in macros:
                            if (callee not in seen and callee in line
                                    and calls(line, text, callee)):
                                seen.add(callee)
                                following.append(callee)
            level = following
            if not level:
                break
        return order, macros

    @classmethod
    def _macro_calls_command(cls, raw, macro, command):
        """True when the gcode of `macro` calls `command`, directly or through the macros
        it calls (see _macro_chain). More precise than _calls_command, which any macro
        can satisfy."""
        command = str(command).upper()
        order, macros = cls._macro_chain(raw, macro)
        return any(cls._line_has_command(line, command)
                   for name in order for gcode in macros.get(name, ())
                   for line in cls._code_lines(gcode))

    @classmethod
    def _macro_reads_word(cls, raw, macro, word):
        """True when `macro`, or a macro it calls (see _macro_chain), mentions `word` as a
        whole word in code: `params.INITIAL_TOOL`, `params['INITIAL_TOOL']` and the like.
        Case-sensitive, because Klipper upper-cases a command's parameter names: only the
        upper-case spelling reads the value, and a local `{% set initial_tool = 0 %}` does
        not. Comments do not count (_uncommented_lines); quotes and Jinja tags are kept,
        since that is where a parameter is read. A mention is all it can tell: whether the
        value is then used well is the user's to check."""
        pattern = re.compile(r'(?<![A-Za-z0-9_])' + re.escape(str(word))
                             + r'(?![A-Za-z0-9_])')
        order, macros = cls._macro_chain(raw, macro)
        return any(pattern.search(line)
                   for name in order for gcode in macros.get(name, ())
                   for line in cls._uncommented_lines(gcode, upper=False))

    @classmethod
    def _print_macro_name(cls, raw, spellings):
        """The first of `spellings` (upper case, in order of preference) that is a
        [gcode_macro] in `raw`, or None."""
        macros = cls._gcode_macros(raw)
        for name in spellings:
            if name in macros:
                return name
        return None

    @classmethod
    def _print_macro_own_name(cls, raw, name):
        """The macro the user edits behind `name`: the Klipper-style one when `name` is
        only an alias for it (its one line of code calls it), else `name` itself."""
        target = {_BT_PRINT_START_NAMES[0]: _BT_PRINT_START_NAMES[1],
                  _BT_PRINT_END_NAMES[0]: _BT_PRINT_END_NAMES[1]}.get(name)
        macros = cls._gcode_macros(raw)
        if target not in macros:
            return name
        code = [line.split() for gcode in macros.get(name, ())
                for line in cls._code_lines(gcode) if line.strip()]
        return target if len(code) == 1 and code[0][0] == target else name

    @classmethod
    def _macro_params_read(cls, raw, macro):
        """The parameter names of `macro`'s own command that are read: params.NAME,
        params['NAME'], params["NAME"] and params.get('NAME'), upper-case only, since
        Klipper upper-cases them. A helper counts only when the calling line hands it
        {rawparams}: otherwise its params are the ones that line gives it (BBox's own
        M109 override reads S and T, say)."""
        def forwards(code_line, text_line, name):
            return (cls._line_has_command(code_line, name)
                    and re.search(r'(?<![A-Za-z0-9_])rawparams(?![A-Za-z0-9_])', text_line)
                    is not None)
        pattern = re.compile(
            r"(?<![A-Za-z0-9_.])params(?:\.|\[\s*['\"]|\.get\(\s*['\"])"
            r"([A-Z_][A-Z0-9_]*)(?![A-Za-z0-9_])")
        order, macros = cls._macro_chain(raw, macro, forwards)
        return sorted({found for name in order for gcode in macros.get(name, ())
                       for line in cls._uncommented_lines(gcode, upper=False)
                       for found in pattern.findall(line)})

    @classmethod
    def _calls_bt_home_z(cls, raw):
        """Anywhere in a gcode option counts: the override may reach BT_HOME_Z through a
        helper macro (e.g. a _HOME macro)."""
        return cls._calls_command(raw, 'BT_HOME_Z')

    def _prime_config_problems(self):
        """Config problems for the user-owned bt_prime_tools.cfg template
        ([gcode_macro _BT_PRIME_VARIABLES]). Reads the live object, so it works
        wherever the user included the file. Silent when the file isn't included."""
        problems = []
        macro = self.printer.lookup_object('gcode_macro _BT_PRIME_VARIABLES', None)
        if macro is None:
            return problems
        names = ('start_x', 'max_x', 'purge_y', 'row_step_y', 'line_length',
                 'wipe_dist', 'gap', 'park_x', 'park_y', 'park_z')
        try:
            v = {n: float(macro.variables.get(n)) for n in names}
        except (TypeError, ValueError):
            problems.append(
                "  ERROR: A prime tools setting in bt_config/bt_prime_tools.cfg is not a "
                "number.")
            return problems

        def n_(value):
            return _bt_fmt_num(round(value, 3))
        if v['start_x'] < self.x_min:
            problems.append(
                "  ERROR: Prime tools \"First line X\" ({}) is below the X travel ({})."
                .format(n_(v['start_x']), n_(self.x_min)))
        if v['max_x'] > self.x_max:
            problems.append(
                "  ERROR: Prime tools \"Row limit X\" ({}) is beyond the X travel ({})."
                .format(n_(v['max_x']), n_(self.x_max)))
        if not (self.x_min <= v['park_x'] <= self.x_max
                and self.y_min <= v['park_y'] <= self.y_max):
            problems.append(
                "  ERROR: The prime tools park point (X {}, Y {}) is outside the axis "
                "travel (X {} to {}, Y {} to {})."
                .format(n_(v['park_x']), n_(v['park_y']), n_(self.x_min),
                        n_(self.x_max), n_(self.y_min), n_(self.y_max)))

        # Rows the macro will use for N tools (it always puts the first line of a row
        # down even if it doesn't fit, hence the max(1, ...)).
        n_tools = len(self.get_var('x_locs', []))
        pitch = v['line_length'] + v['wipe_dist'] + v['gap']
        row_ys = [v['purge_y']]
        if n_tools > 0:
            per_row = 1
            if pitch > 0:
                per_row = max(1, int(math.floor((v['max_x'] - v['start_x'] + v['gap']) / pitch)))
            rows = int(math.ceil(n_tools / float(per_row)))
            row_ys = [v['purge_y'] + v['row_step_y'] * r for r in range(rows)]
            bad = [y for y in row_ys if not (self.y_min <= y <= self.y_max)]
            if bad:
                problems.append(
                    "  ERROR: {} need {} at Y {} to {}, outside the Y travel ({} to {}). "
                    "Check \"First row Y\" and \"Row step Y\" on the Modules tab."
                    .format(_bt_count(n_tools, 'tool'), _bt_count(rows, 'prime row'),
                            n_(row_ys[0]), n_(row_ys[-1]), n_(self.y_min),
                            n_(self.y_max)))

        # A purge row or the park point on the dock side of the entrance line would
        # drive a tool into the docks.
        x_locs = self.get_var('x_locs', [])
        dock_y = self.get_var('dock_y', None)
        safe_y = float(self.get_var('dock_safe_y', 0) or 0)
        if x_locs and dock_y is not None and dock_y < 10000 and safe_y != 0:
            entrance = dock_y + safe_y
            s = 1.0 if safe_y > 0 else -1.0
            risky = [y for y in row_ys + [v['park_y']] if (y - entrance) * s < 0]
            if risky:
                problems.append(
                    "  WARNING: Prime rows or the park point (Y {}) are on the dock side "
                    "of the dock entrance (Y {}). They must be in front of the docks."
                    .format(", ".join(n_(y) for y in sorted(set(risky))), n_(entrance)))
        return problems

    def _toolchanger_type(self):
        """The chosen type, case-folded but not trimmed, exactly like the dispatch in
        _BT_DO_LOAD_TOOL / _BT_DO_UNLOAD_TOOL (bt_base.cfg), so this never passes a value
        the macros would then reject. '' = not chosen."""
        return str(self.get_var('toolchanger_type', '') or '').lower()

    def _require_type(self, gcmd):
        """Called before a request that would dock or pick up a tool saves, heats or moves
        anything."""
        if self._toolchanger_type() not in BT_TOOLCHANGER_TYPES:
            raise gcmd.error(_BT_NO_TYPE_REFUSAL)

    def _toolchanger_type_problems(self):
        """Config problems for the toolchanger type (bt_base.cfg, _BT_VARIABLES)."""
        problems = []
        kind = self._toolchanger_type()
        retract = float(self.get_var('retract_during_dock', 0) or 0)
        if not kind:
            problems.append(
                "  WARNING: Choose your toolchanger type. Tools can't be changed until "
                "you do.")
        elif kind not in BT_TOOLCHANGER_TYPES:
            problems.append(
                "  ERROR: The toolchanger type '{}' is not recognized. Choose one on the "
                "Toolchanger tab.".format(kind))
        elif kind == 'yudx' and retract <= 0:
            problems.append("  ERROR: YUDX needs \"Retract while docking\" above 0.")
        elif kind in ('bbox', 'cxchanger') and retract > 0:
            problems.append("  WARNING: \"Retract while docking\" is not used by {}."
                            .format(_BT_TYPE_NAMES[kind]))
        elif kind == 'custom':
            for var, label, what in (('dock_custom_load', 'Pick-up macro', 'pick-up'),
                                     ('dock_custom_unload', 'Drop-off macro', 'drop-off')):
                name = str(self.get_var(var, '') or '').strip()
                if not name:
                    problems.append("  ERROR: Custom needs a \"{}\".".format(label))
                elif self.printer.lookup_object('gcode_macro ' + name, None) is None:
                    problems.append(
                        "  ERROR: Custom's {} macro [gcode_macro {}] does not exist."
                        .format(what, name))
        return problems

    # --- Which side the docks are on, and Y homing ----------------------------------

    def _dock_side(self):
        """'min_y' or 'max_y' as the user answered it; '' when not answered (or not a
        value BBox knows)."""
        side = str(self.get_var('dock_side', '') or '').strip().lower()
        return side if side in BT_DOCK_SIDES else ''

    def _dock_distance(self, name):
        """A dock distance as a number, or None when it isn't one."""
        try:
            return float(self.get_var(name, 0) or 0)
        except (TypeError, ValueError):
            return None

    def _homes_to_dock_side(self):
        """True when the answered side is the end Y homes to."""
        side, positive = self._dock_side(), getattr(self, 'y_homes_positive', None)
        return bool(side) and positive is not None and bool(positive) == (side == 'max_y')

    def _entrance_distance_error(self):
        """What is wrong with the dock entrance distance for the answered side, or ''.
        It points from the bays out to the entrance: negative for docks at Y max."""
        side, safe_y = self._dock_side(), self._dock_distance('dock_safe_y')
        if not side or safe_y is None:
            return ''
        if safe_y == 0:
            return "The dock entrance distance is zero."
        if (safe_y < 0) != (side == 'max_y'):
            return ("The dock entrance distance points the wrong way for docks at {}."
                    .format(_BT_SIDE_NAMES[side]))
        return ''

    def _offset_error(self):
        """What is wrong with the open/close offset (dock_dodge_y) for the answered side, or
        ''. It is a pause on the way from the bay out to the entrance, so it points the same
        way as the entrance distance: the other way drives past the docked position. Only the
        built-in motions are judged (your own macros may not use it)."""
        side, offset = self._dock_side(), self._dock_distance('dock_dodge_y')
        if not side or not offset or self._toolchanger_type() not in _BT_BUILT_IN_MOTION:
            return ''
        if (offset < 0) != (side == 'max_y'):
            return ("The open/close offset points the wrong way for docks at {}."
                    .format(_BT_SIDE_NAMES[side]))
        return ''

    def _dock_side_problems(self):
        """The Y homing row. With the side answered: Y must home away from it, and the
        entrance distance and the open/close offset must point the right way. BBox Rocket
        and CxChanger also warn when the latch shift seems not to (it blocks nothing). Not
        answered: says so, and keeps the check that goes by the entrance distance's sign
        (quiet while dock_y is still the placeholder, since the side is then a guess)."""
        problems = []
        side = self._dock_side()
        if not side:
            dock_y = self.get_var('dock_y', None)
            if dock_y is not None and dock_y < 10000 and self._y_homes_toward_docks():
                problems.append("  ERROR: " + self._y_homing_explanation())
            raw = str(self.get_var('dock_side', '') or '').strip()
            if raw:
                problems.append("  ERROR: The dock side '{}' is not recognized. Choose it "
                                "on the Toolchanger tab.".format(raw))
            else:
                problems.append("  WARNING: Say which side of Y your docks are on.")
            return problems
        if self._homes_to_dock_side():
            problems.append("  ERROR: " + self._y_homing_explanation())
        error = self._entrance_distance_error()
        if error:
            problems.append("  ERROR: " + error)
        error = self._offset_error()
        if error:
            problems.append("  ERROR: " + error)
        # The latch shift goes +X for docks at Y max and -X at Y min, on these two types.
        shift_x = self._dock_distance('dock_shift_x')
        if (self._toolchanger_type() in ('bbox', 'cxchanger') and shift_x
                and (shift_x > 0) != (side == 'max_y')):
            problems.append("  WARNING: The latch shift seems to point the wrong way for "
                            "docks at {}.".format(_BT_SIDE_NAMES[side]))
        return problems

    def _dock_setup_blockers(self):
        """What is still missing before Dock Calibrate, the dock and undock tests and the
        cycle tests may run: [(id, message)], empty when ready. The ids tell the
        sidecar which page fixes each."""
        out = []
        if self._toolchanger_type() not in BT_TOOLCHANGER_TYPES:
            out.append(('type', "Choose your toolchanger type."))
        if not self._dock_side():
            out.append(('side', "Say which side of Y your docks are on."))
        # The motion guard's own test: the answer, or the entrance distance's sign.
        if self._homes_to_dock_side() \
                or (not self._dock_side() and self._y_homes_toward_docks()):
            out.append(('y_homing', self._y_homing_explanation()))
        error = self._entrance_distance_error()
        if error:
            out.append(('distance', error))
        error = self._offset_error()
        if error:
            out.append(('offset', error))
        try:
            y_first = self._homing_facts()['y_first_met']
        except Exception:
            logging.exception("[BBox] could not work out the homing state")
            y_first = False                 # not known is not good enough to move a tool
        if not y_first:
            out.append(('y_first', "BBox Launchpad can't tell that your homing homes Y before X: see "
                                   "\"Y homes first\" on the Setup checklist."))
        return out

    def _require_dock_setup(self, gcmd, cmd):
        """Refuses, before anything is saved or moved, until _dock_setup_blockers is empty."""
        blockers = self._dock_setup_blockers()
        if blockers:
            raise gcmd.error("{}: finish the dock setup first. {} Nothing was moved.".format(
                cmd, " ".join(message for _, message in blockers)))

    def BT_CHECK_CONFIG(self, gcmd):
        """Report discovered extruders, the bt_* fan mapping, and any problems.
        QUIET=1 prints nothing and only refreshes the checklist the sidecar reads."""
        if gcmd.get_int('QUIET', 0):
            self._recompute_setup_checks()
            return
        found = self.find_extruder_heaters()
        lines = ["========== BBox Config Check =========="]
        lines.append("Extruder heaters ({}): {}".format(
            len(found), ", ".join(found) if found else "none"))
        lines.append("Docking bays: {}".format(len(self.get_var('x_locs', []))))
        kind = self._toolchanger_type()
        lines.append("Toolchanger type: {}".format(
            _BT_TYPE_NAMES.get(kind, kind) or "not chosen"))
        lines.extend(self._z_switch_report_lines())

        # 4. Informational mapping, so a newly added tool can be eyeballed as picked up.
        if self._auto_fan_report:
            for fan_name in self._sorted_bt_fan_names(self._auto_fan_report):
                heaters = self._auto_fan_report[fan_name]
                lines.append("Fan [heater_fan {}]: {}".format(
                    fan_name, ", ".join(heaters) if heaters
                    else "none (no such tool, held off)"))
        else:
            lines.append("Fans managed by BBox Launchpad: none")

        # 5. Informational: what each tool picked up from [extruder]. Answers
        #    "why does T5 have a max_temp I never typed?" without reading this file.
        #    Sections are grouped by their inherited set, which is normally identical
        #    across every tool, so this stays one line on a healthy printer.
        if self._inherit_report:
            groups = {}
            for section, options in self._inherit_report.items():
                groups.setdefault(tuple(options), []).append(section)
            lines.append("Inherited from [extruder]:")
            for options, sections in groups.items():
                sections.sort(key=lambda s: int(s[len('extruder'):] or 0))
                lines.append("  {}: {} option(s) - {}".format(
                    ", ".join(sections), len(options), ", ".join(options)))
        else:
            lines.append("Inherited from [extruder]: nothing "
                         "(every [extruderN] sets all of its own options)")

        problems = self.check_config()
        self._recompute_setup_checks(problems)
        if problems:
            lines.append("---------------------------------------")
            lines.extend(problems)
        else:
            lines.append("No problems found.")
        lines.append("=======================================")
        gcmd.respond_info("\n".join(lines))

    @staticmethod
    def _sorted_bt_fan_names(names):
        """Shared fans first (in the order given), then bt_tool_fan_N by N."""
        names = list(names)
        shared = [n for n in names if not _BT_TOOL_FAN_RE.match(n)]
        tools = sorted((n for n in names if _BT_TOOL_FAN_RE.match(n)),
                       key=lambda n: int(_BT_TOOL_FAN_RE.match(n).group(1)))
        return shared + tools

    # ------------------------------------------------------------------
    # BT_TEST_FAN - spin a bt_* heater fan with no heat, to check wiring
    # ------------------------------------------------------------------

    def _bt_heater_fans(self):
        """{short_name: PrinterHeaterFan} for every heater_fan BBox manages."""
        fans = {}
        for name, fan_obj in self.printer.lookup_objects(module='heater_fan'):
            short = name.split(' ', 1)[1] if ' ' in name else name
            if short.startswith('bt_'):
                fans[short] = fan_obj
        return fans

    def _set_fan_speed(self, heater_fan, speed):
        """Drive a heater_fan's inner Fan directly.

        Fan.set_speed changed signature around 2024: newer Klipper takes
        (value, print_time=None) and queues the request itself; older Klipper takes
        (print_time, value) and needs a print_time, which is computed here the way
        the old heater_fan callback did it."""
        fan = heater_fan.fan
        params = list(inspect.signature(fan.set_speed).parameters)
        if params and params[0] == 'value':
            fan.set_speed(speed)
        else:
            curtime = self.printer.get_reactor().monotonic()
            print_time = fan.get_mcu().estimated_print_time(curtime) + 0.100
            fan.set_speed(print_time, speed)

    def _fan_test_label(self, short):
        m = _BT_TOOL_FAN_RE.match(short)
        pin = self._raw_config().get('heater_fan ' + short, {}).get('pin', '?')
        prefix = "T%s " % (m.group(1),) if m else ""
        return "{}[{}] pin {}".format(prefix, short, pin)

    def _restore_fan_under_test(self):
        """Hand the fan under test back to Klipper's heater logic.

        PrinterHeaterFan only calls set_speed when the speed it wants changes, so
        it never overrides a test on its own. last_speed is what it currently wants
        (normally 0, or fan_speed if a heater came on mid-test), so restoring to it
        leaves the two back in agreement."""
        t = self._fan_test
        if t is None or t['current'] is None:
            return
        short, fan_obj = t['current']
        t['current'] = None
        self._set_fan_speed(fan_obj, fan_obj.last_speed)

    def _stop_fan_test(self):
        """Cancel any running test and restore its fan. Returns True if one ran."""
        if self._fan_test is None:
            return False
        try:
            self._restore_fan_under_test()
        finally:
            self._fan_test = None
            if self._fan_test_timer is not None:
                reactor = self.printer.get_reactor()
                reactor.update_timer(self._fan_test_timer, reactor.NEVER)
        return True

    def _fan_test_step(self, eventtime):
        """Timer: end the current fan's test, then start the next one queued."""
        reactor = self.printer.get_reactor()
        t = self._fan_test
        if t is None:
            return reactor.NEVER
        try:
            self._restore_fan_under_test()
            while t['queue']:
                short, fan_obj = t['queue'].pop(0)
                if fan_obj.last_speed > 0:
                    self.gcode.respond_info(
                        "[BBOX] Fan test: {} skipped - already on (its heater is "
                        "warm)".format(self._fan_test_label(short)))
                    continue
                self._set_fan_speed(fan_obj, t['speed'])
                t['current'] = (short, fan_obj)
                self.gcode.respond_info(
                    "[BBOX] Fan test: {} -> {:.0f}% for {:g}s".format(
                        self._fan_test_label(short), t['speed'] * 100.,
                        t['duration']))
                return eventtime + t['duration']
            self.gcode.respond_info("[BBOX] Fan test complete")
        except Exception:
            logging.exception("[BBox] fan test step failed")
            self.gcode.respond_info("!! [BBOX] Fan test failed - see klippy.log")
        self._fan_test = None
        return reactor.NEVER

    def BT_TEST_FAN(self, gcmd):
        """Spin one or every bt_* heater fan with no heater involved.

        TOOL=<n> tests bt_tool_fan_<n>, FAN=<name> any bt_* heater_fan, and no
        argument walks every bt_* fan in turn, announcing each one's pin so the
        board port -> tool wiring can be read off as it goes. Returns at once; a
        reactor timer ends each test. STOP=1 cancels."""
        if gcmd.get_int('STOP', 0):
            if self._stop_fan_test():
                gcmd.respond_info("[BBOX] Fan test stopped")
            else:
                gcmd.respond_info("[BBOX] No fan test running")
            return
        if self.is_printing():
            raise gcmd.error("BT_TEST_FAN: not allowed while printing")

        tool = gcmd.get_int('TOOL', None, minval=0)
        fan = gcmd.get('FAN', None)
        speed = min(1.0, max(0.0, gcmd.get_float('SPEED', 1.0)))
        duration = min(_BT_FAN_TEST_MAX_DURATION,
                       max(1.0, gcmd.get_float('DURATION', 5.0)))
        if tool is not None and fan is not None:
            raise gcmd.error("BT_TEST_FAN: use TOOL or FAN, not both")

        fans = self._bt_heater_fans()
        if tool is not None or fan is not None:
            if tool is not None:
                short = 'bt_tool_fan_%d' % (tool,)
            else:
                short = fan if fan.startswith('bt_') else 'bt_' + fan
            if short not in fans:
                raise gcmd.error(
                    "BT_TEST_FAN: no [heater_fan {}]. Only bt_* heater fans can be "
                    "tested.".format(short))
            if fans[short].last_speed > 0:
                raise gcmd.error(
                    "BT_TEST_FAN: [heater_fan {}] is already on (its heater is warm)"
                    .format(short))
            queue = [(short, fans[short])]
        else:
            if not fans:
                raise gcmd.error("BT_TEST_FAN: no [heater_fan bt_*] sections found")
            queue = [(s, fans[s]) for s in self._sorted_bt_fan_names(fans)]

        # A new test replaces one still running.
        self._stop_fan_test()
        reactor = self.printer.get_reactor()
        if self._fan_test_timer is None:
            self._fan_test_timer = reactor.register_timer(self._fan_test_step,
                                                          reactor.NEVER)
        self._fan_test = {'queue': queue, 'current': None,
                          'speed': speed, 'duration': duration}
        reactor.update_timer(self._fan_test_timer, reactor.NOW)

    def show_current_state(self):
        # Pull current state for the report
        curr_t = self.get_var('current_tool', -1)
        curr_t = "None" if curr_t == -1 else f"T{curr_t}"
        if self.tool_detect_mode() == 'none':
            det_state = "NOT MONITORED (tool_detect none)"
        elif self.tool_detect_ignored():
            det_state = "NOT MONITORED (ignored)"
        else:
            det_state = "DETECTED" if self.is_tool_present() else "EMPTY"
       
        # Construct the reload message
        # Using a multi-line string for a clean "Header" look in the console
        report = (
            "========================================\n"
            f"Current Tool: {curr_t}\n"
            f"Extruder Tool State: {det_state}\n"
            "========================================"
        )
        # Send to the console
        self.gcode.respond_info(report)


    def get_var(self, name, default=None):
        """Internal helper to read from _BT_VARIABLES macro."""
        return self.var_macro.variables.get(name, default)

    # def set_var(self, name, value):
    #     """Internal helper to write to _BT_VARIABLES macro."""
    #     self.gcode.run_script_from_command(
    #         f"SET_GCODE_VARIABLE MACRO=_BT_VARIABLES VARIABLE={name} VALUE={value}"
    #     )

    def set_var(self, name, value):
        # We use repr(value) to turn [0, 0, 0, 0] into "[0, 0, 0, 0]"
        # Then we wrap the whole thing in single quotes for the G-code command
        self.gcode.run_script_from_command(
            f"SET_GCODE_VARIABLE MACRO=_BT_VARIABLES VARIABLE={name} VALUE=\"{repr(value)}\""
        )

    def _parse_tool_index_list(self, gcmd, param_name, num_tools, exclude=None):
        """Parse a comma-separated tool-index gcode param, e.g. TOOLS=0,1,3.
        Returns [] if the param wasn't given. Validates each index is in
        range; if `exclude` is given, that index is silently dropped from the
        result (e.g. AUTO redundantly listing TOOL)."""
        raw = gcmd.get(param_name, None)
        if raw is None:
            return []
        raw = raw.strip('"\'')
        try:
            indices = [int(t.strip()) for t in raw.split(',')]
        except ValueError:
            raise gcmd.error(
                f"{param_name} must be a comma-separated list of integers, "
                f"e.g. {param_name}=0,1,3")
        result = []
        for idx in indices:
            if idx < 0 or idx >= num_tools:
                raise gcmd.error(
                    f"{param_name}: index {idx} is out of range (0-{num_tools - 1})")
            if exclude is not None and idx == exclude:
                continue
            result.append(idx)
        return result

    def is_tool_present(self):
        """Live check of the tool detection switch. Always reports "not present"
        if [gcode_button tool_detect] isn't configured."""
        return self.tool_button is not None and self.tool_button.last_state == 1

    def tool_detect_mode(self):
        """'sensor' or 'none'. An unrecognized value is treated as 'sensor' (the
        safe reading; BT_CHECK_CONFIG reports it as an ERROR)."""
        mode = str(self.get_var('tool_detect', 'sensor')).strip().lower()
        return 'none' if mode == 'none' else 'sensor'

    def tool_detect_ignored(self):
        """True while BT_TOOL_DETECT IGNORE=1 is armed (cleared by any restart)."""
        try:
            return int(self.get_var('tool_detect_ignored', 0) or 0) == 1
        except (TypeError, ValueError):
            return False

    def tool_detect_bypassed(self):
        """True when tool detection is deliberately off (tool_detect: 'none') or
        temporarily ignored (BT_TOOL_DETECT IGNORE=1). A missing switch in 'sensor' mode
        is NOT bypassed - that stays a hard failure."""
        return self.tool_detect_mode() == 'none' or self.tool_detect_ignored()

    def tool_present_or_assumed(self):
        """The sensor, or - when bypassed - current_tool >= 0."""
        if self.tool_detect_bypassed():
            return self.get_var('current_tool', -1) >= 0
        return self.is_tool_present()

    def wait_for_tool_confirmed(self, expected_state, timeout=1.0, stable_time=0.2):
        """
        Waits for the tool sensor to reach and maintain expected_state.
        Crucially: This should be called AFTER the move has finished.
        When tool detection is bypassed there is nothing to wait for: BBox trusts
        that the change did what it was told.
        """
        if self.tool_detect_bypassed():
            return True
        if True:    # XXX, currently testing if we can simply use tool_button.last_state without the additional debounce logic as Klipper should already be debouncing for us
            return self.is_tool_present() == expected_state
        else:
            start_time = time.time()
            last_change_time = time.time()
            current_stable_state = self.is_tool_present()

            while (time.time() - start_time) < timeout:
                actual_now = self.is_tool_present()
                
                # If the state flips, reset the stability timer
                if actual_now != current_stable_state:
                    current_stable_state = actual_now
                    last_change_time = time.time()
                
                # If we are in the state we want...
                if current_stable_state == expected_state:
                    # ...check if it has been steady long enough (debounce)
                    if (time.time() - last_change_time) >= stable_time:
                        return True # Success!
                
                time.sleep(0.05) # Yield to CPU
                
            return False # Timed out

    def cleanup(self):
        """Called by the proxy before BT_RELOAD replaces this instance."""
        # This instance's klippy:ready callbacks are still scheduled and Klipper can't
        # cancel them. Its rollback-manifest clear must not run: it knows nothing about
        # writes the new instance makes, and would delete a manifest no restart has
        # proven yet. The manifest then stays until the next restart's healthy minute.
        self._retired = True
        try:
            self._stop_fan_test()
        except Exception:
            logging.exception("[BBox] fan test cleanup failed")
        if self._fan_test_timer is not None:
            self.printer.get_reactor().unregister_timer(self._fan_test_timer)
            self._fan_test_timer = None
        # A heater under test must be switched off before this instance is replaced.
        try:
            self._stop_heater_test()
        except Exception:
            logging.exception("[BBox] heater test cleanup failed")
        if getattr(self, '_heater_test_timer', None) is not None:
            self.printer.get_reactor().unregister_timer(self._heater_test_timer)
            self._heater_test_timer = None

    def get_status(self, eventtime):
        """Status for ToolMacroProxy: per-tool color + which tool is active
        (used by Mainsail's extruder panel to color/highlight T-buttons)."""
        filament_colors = self.get_var('filament_colors', [])
        current_tool    = self.get_var('current_tool', -1)
        gate_colors = [c.lstrip('#').lower() if c else '' for c in filament_colors]
        # 'setup' is a cached dict, never computed here: the Tool macro proxies call
        # this often. It is refreshed by _refresh_setup_status.
        setup = getattr(self, '_setup_status', None) or self._setup_status_empty()
        return {'gate_color': gate_colors, 'tool': current_tool, 'setup': setup}


    # --- INITIALIZATION & SYNC ---

    def sync_and_init_arrays(self):
        sv = self._get_saved_vars()

        x_locs = self.get_var('x_locs', [])
        num_tools = len(x_locs)

        # One-time migration of legacy tc_* persisted keys -> bt_* (idempotent).
        # Re-read save_variables afterward so the loads below see migrated values.
        if self._migrate_legacy_variables(sv, num_tools):
            sv = self._get_saved_vars()

        # --- Stats (guarded) ---
        # Only load stats if bt_total_changes is present; if the file is
        # missing or freshly cleared the save_variables dict may be empty
        # and we don't want to overwrite in-memory stats with zeros.
        if 'bt_total_changes' in sv:
            self.set_var('total_changes', sv.get('bt_total_changes', 0))
            self.set_var('success_streak', sv.get('bt_success_streak', 0))
            self.set_var('record_high', sv.get('bt_record_high', 0))
            new_usage = [sv.get(f'bt_usage_t{i}', 0) for i in range(num_tools)]
            self.set_var('tool_usage', new_usage)

        # --- Virtual map (always load) ---
        # Stored as per-slot scalars bt_map_0, bt_map_1, ...
        # Defaults to identity mapping if not yet saved.
        virtual_map = [sv.get(f'bt_map_{i}', i) for i in range(num_tools)]
        self.set_var('virtual_map', virtual_map)

        # --- Filament colors (always load) ---
        # Stored as per-slot 24-bit integers bt_color_0, ... (-1 = unset).
        filament_colors = []
        for i in range(num_tools):
            color_int = sv.get(f'bt_color_{i}', -1)
            if isinstance(color_int, int) and color_int >= 0:
                filament_colors.append(f'#{color_int:06X}')
            else:
                filament_colors.append('')
        self.set_var('filament_colors', filament_colors)

        # --- Gate metadata ---
        gate_material = [str(sv.get(f'bt_material_{i}', '')) for i in range(num_tools)]
        gate_name     = [str(sv.get(f'bt_name_{i}', ''))     for i in range(num_tools)]
        gate_temp     = [int(sv.get(f'bt_temp_{i}', 0) or 0)              for i in range(num_tools)]
        self.set_var('gate_material', gate_material)
        self.set_var('gate_name',     gate_name)
        self.set_var('gate_temp',     gate_temp)

        # --- Tool offsets ---
        # Stored per-tool as variable_tool_offset_N: [x, y, z] lines in bt_customize.cfg
        # (bt_customize.cfg is the single source of truth). Migrate any legacy
        # bt_xoffset_N/bt_yoffset_N/bt_zoffset_N values out of save_variables first,
        # then read the (now up to date) per-tool config vars; tools with no entry
        # default to [0, 0, 0].
        self._migrate_tool_offsets_to_customize(sv, num_tools)
        self._migrate_tool_offsets_to_dedicated_file()
        new_offsets = [list(self.get_var(f'tool_offset_{i}', [0.0, 0.0, 0.0]))
                       for i in range(num_tools)]
        self.set_var('tool_offsets', new_offsets)

        # --- Eddy calibration baselines (camera+eddy hybrid) ---
        # tool_eddy_N is tool N's eddy offset vs T0 as measured at the last
        # accepted sync; pairing it with tool_offset_N above is what defines
        # that tool's correction delta. Assembled here the same way as
        # tool_offsets so the sidecar has one array to read.
        new_baselines = [list(self.get_var(f'tool_eddy_{i}', [0.0, 0.0]))
                         for i in range(num_tools)]
        self.set_var('tool_eddy_baselines', new_baselines)
        # Z baselines, same shape of assembly. An empty list means this tool has
        # no Z baseline, which is the normal state for a tool whose XY baseline
        # predates the Z work - not an error, just nothing to propose Z from.
        new_z = [list(self.get_var(f'tool_eddy_z_{i}', []))
                 for i in range(num_tools)]
        self.set_var('tool_eddy_z_baselines', new_z)
        synced = [str(v) for v in self.get_var('tool_eddy_synced', [])]
        synced = (synced + [''] * num_tools)[:num_tools]
        self.set_var('tool_eddy_synced', synced)
        z_synced = [str(v) for v in self.get_var('tool_eddy_z_synced', [])]
        z_synced = (z_synced + [''] * num_tools)[:num_tools]
        self.set_var('tool_eddy_z_synced', z_synced)

    # --- STATISTICS & LOGGING ---

    def _migrate_legacy_variables(self, sv, num_tools):
        """Copy any legacy tc_* save_variables to their bt_* equivalents.

        The BT naming rename changed the persisted save_variables keys from the
        tc_ prefix to bt_. Existing printers still hold data (stats, tool map,
        colors, gate metadata, and calibrated x/y/z offsets) under the old tc_*
        keys. This runs once at load: for each key, if the old tc_* value is
        present and the new bt_* key is absent, it re-saves the value under bt_*.
        Old keys are left in place so the migration is safe to re-run.

        Returns True if at least one key was migrated (caller re-reads sv).
        """
        # Scalar keys (bare old -> new base name)
        scalar_bases = ['total_changes', 'success_streak', 'record_high']
        # Per-slot indexed families, keyed 0..num_tools-1
        indexed_bases = ['usage_t', 'map_', 'color_',
                         'material_', 'name_', 'temp_',
                         'xoffset_', 'yoffset_', 'zoffset_']

        migrated = False

        def migrate_one(base, suffix=''):
            nonlocal migrated
            old_key = f'tc_{base}{suffix}'
            new_key = f'bt_{base}{suffix}'
            if old_key in sv and new_key not in sv:
                val = sv[old_key]
                # Strings must round-trip through SAVE_VARIABLE quoted (materials/names).
                val_repr = f"'\"{val}\"'" if isinstance(val, str) else val
                self.gcode.run_script_from_command(
                    f"SAVE_VARIABLE VARIABLE={new_key} VALUE={val_repr}")
                migrated = True

        for base in scalar_bases:
            migrate_one(base)
        for base in indexed_bases:
            for i in range(num_tools):
                migrate_one(base, i)

        return migrated

    def _migrate_tool_offsets_to_customize(self, sv, num_tools):
        """One-time migration: copy any legacy bt_xoffset_N/bt_yoffset_N/
        bt_zoffset_N save_variables scalars into bt_customize.cfg's new
        variable_tool_offset_N triplets.

        Skips a tool entirely if bt_customize.cfg's file content already has
        a tool_offset_N line (never overwrite a value someone already moved
        over or recalibrated) or if its legacy scalars are all exactly 0.0
        (nothing meaningful to carry over). Deliberately checks the file
        itself rather than get_var()/the live merged variable — tool_offset_N
        is now pre-declared with a [0,0,0] default in bt_base.cfg (see
        BT_SAVE_TOOL_OFFSET below for why), so get_var() would always see a
        value and never signal "not yet migrated".

        All migrated tools are batched into a single bt_customize.cfg
        rewrite. Old bt_xoffset_N/etc. keys
        are left in variables.cfg untouched; Klipper has no native "delete a
        saved variable" command, same as the tc_* -> bt_* legacy migration
        above.
        """
        if not any(f'bt_xoffset_{i}' in sv for i in range(num_tools)):
            return

        try:
            path = self._bt_customize_path()
            with open(path, 'r') as f:
                existing_lines = f.readlines()
        except Exception as e:
            logging.exception("BBox tool-offset migration: couldn't read bt_customize.cfg")
            self.gcode.respond_info(
                f"[BBOX] WARNING: failed to migrate tool offsets into bt_customize.cfg: {e}")
            return

        def already_in_file(i):
            key_re = re.compile(r'^\s*variable_tool_offset_%d\s*:' % i)
            return any(key_re.match(l) for l in existing_lines if not l.lstrip().startswith('#'))

        updates = {}
        live = {}
        for i in range(num_tools):
            if already_in_file(i):
                continue
            x = round(float(sv.get(f'bt_xoffset_{i}', 0.0)), 4)
            y = round(float(sv.get(f'bt_yoffset_{i}', 0.0)), 4)
            z = round(float(sv.get(f'bt_zoffset_{i}', 0.0)), 4)
            if x == 0.0 and y == 0.0 and z == 0.0:
                continue
            updates[f'tool_offset_{i}'] = "[%.4f, %.4f, %.4f]" % (x, y, z)
            live[i] = [x, y, z]

        if not updates:
            return

        try:
            self._write_customize_updates(updates, insert_missing=True)
        except Exception as e:
            logging.exception("BBox tool-offset migration to bt_customize.cfg failed")
            self.gcode.respond_info(
                f"[BBOX] WARNING: failed to migrate tool offsets into bt_customize.cfg: {e}")
            return

        self.gcode.respond_info(
            f"[BBOX] Migrated {len(updates)} legacy tool offset(s) from "
            f"variables.cfg into bt_customize.cfg.")
        # Live push is best-effort — only tool_offset_0..7 are pre-declared in
        # bt_base.cfg (SET_GCODE_VARIABLE can't create a new variable name),
        # so a printer with more than 8 tools would just pick up the disk
        # value (already safely written above) after the next RESTART.
        for i, val in live.items():
            try:
                self.set_var(f'tool_offset_{i}', val)
            except Exception:
                logging.exception(f"BBox: couldn't live-update tool_offset_{i} after migration")

    def _migrate_tool_offsets_to_dedicated_file(self):
        """One-time migration: **move** every variable_tool_offset_N line out
        of bt_customize.cfg and into the machine-written bt_tool_offsets.cfg,
        so hand-edited config and calibration results stop sharing a file.

        This is a move, not a copy — unlike _migrate_tool_offsets_to_customize
        above, whose skip-don't-remove behavior must NOT be imitated here.
        Leaving a tool_offset_N line in both files would make the winner depend
        on include order, which is exactly the kind of silent disagreement that
        is impossible to spot from the console.

        The destination is written first and the source stripped second: if the
        second write fails, both files hold the same value and the later
        include (the destination) still wins, so the printer's behavior is
        unchanged and the migration simply retries next boot.

        No-ops when printer.cfg has no include for the destination file yet
        (_bt_tool_offsets_path() returns None), when bt_customize.cfg has no
        tool_offset_N lines left, or when it can't read either file.
        """
        target = self._bt_tool_offsets_path()
        if target is None:
            return

        try:
            src = self._bt_customize_path()
            with open(src, 'r') as f:
                src_lines = f.readlines()
        except Exception as e:
            logging.exception("BBox tool-offset move: couldn't read bt_customize.cfg")
            self.gcode.respond_info(
                f"[BBOX] WARNING: failed to move tool offsets into "
                f"{BT_TOOL_OFFSETS_FILENAME}: {e}")
            return

        offset_re = re.compile(r'^\s*variable_(tool_offset_\d+)\s*:\s*(.*?)\s*$')
        found = {}          # var name -> value string (last uncommented line wins)
        found_idx = []      # line indices to remove
        for i, raw in enumerate(src_lines):
            if raw.lstrip().startswith('#'):
                continue
            m = offset_re.match(raw)
            if not m:
                continue
            value = m.group(2)
            comment_idx = value.find('#')
            if comment_idx != -1:
                value = value[:comment_idx].rstrip()
            found[m.group(1)] = value
            found_idx.append(i)
        if not found:
            return

        try:
            with open(target, 'r') as f:
                target_lines = f.readlines()
        except Exception:
            target_lines = []

        def in_target(name):
            key_re = re.compile(r'^\s*variable_%s\s*:' % re.escape(name))
            return any(key_re.match(l) for l in target_lines
                       if not l.lstrip().startswith('#'))

        # A value already present in the destination is the live one (later
        # include wins), so it is kept as-is and only the stale source line is
        # dropped.
        updates = {n: v for n, v in found.items() if not in_target(n)}

        try:
            if updates:
                self._write_customize_updates(
                    updates, insert_missing=True, path=target,
                    create_missing=True)
        except Exception as e:
            logging.exception(f"BBox tool-offset move into {BT_TOOL_OFFSETS_FILENAME} failed")
            self.gcode.respond_info(
                f"[BBOX] WARNING: failed to move tool offsets into "
                f"{BT_TOOL_OFFSETS_FILENAME}: {e} (bt_customize.cfg left untouched)")
            return

        breadcrumb = (f"# variable_tool_offset_N moved to {BT_TOOL_OFFSETS_FILENAME} "
                      f"by BBox Toolchanger on {time.strftime('%Y-%m-%d')}.\n"
                      f"# Calibration results are written there now; this file stays "
                      f"hand-edited.\n")
        removed = set(found_idx)
        kept = [l for i, l in enumerate(src_lines) if i not in removed]
        # found_idx is ascending, so nothing was removed before found_idx[0] and
        # its index is unchanged in `kept` — the breadcrumb lands exactly where
        # the first moved line used to be.
        kept.insert(found_idx[0], breadcrumb)
        try:
            tmp_path = f"{src}.tmp-{os.getpid()}"
            with open(tmp_path, 'w') as f:
                f.writelines(kept)
            os.replace(tmp_path, src)
        except Exception as e:
            logging.exception("BBox tool-offset move: couldn't strip bt_customize.cfg")
            self.gcode.respond_info(
                f"[BBOX] WARNING: tool offsets were copied into "
                f"{BT_TOOL_OFFSETS_FILENAME} but bt_customize.cfg still has its own "
                f"copies ({e}). The {BT_TOOL_OFFSETS_FILENAME} values are the live "
                f"ones; remove the tool_offset_N lines from bt_customize.cfg by hand.")
            return

        self.gcode.respond_info(
            f"[BBOX] Moved {len(found)} tool offset(s) from bt_customize.cfg into "
            f"{BT_TOOL_OFFSETS_FILENAME}.")

    def _get_saved_vars(self):
        """The 'Skeleton Key' that finally worked."""
        try:
            sv_obj = self.printer.lookup_object('save_variables', None)
            if sv_obj:
                # Returns the confirmed dictionary seen by SEARCH_VARS
                return sv_obj.get_status(None).get('variables', {})
        except:
            pass
        return {}



    SAVE_INTERVAL = 10 # Only write to disk every 10 changes during tests
    # True while memory holds tool change counts that haven't been written to disk.
    _counts_unwritten = False

    def _flush_stats_to_disk(self):
        """Write current in-memory stats to disk."""
        total  = self.get_var('total_changes', 0)
        streak = self.get_var('success_streak', 0)
        record = self.get_var('record_high', 0)
        usage  = self.get_var('tool_usage', [])
        self.gcode.run_script_from_command(f"SAVE_VARIABLE VARIABLE=bt_total_changes VALUE={total}")
        self.gcode.run_script_from_command(f"SAVE_VARIABLE VARIABLE=bt_success_streak VALUE={streak}")
        self.gcode.run_script_from_command(f"SAVE_VARIABLE VARIABLE=bt_record_high VALUE={record}")
        for i, count in enumerate(usage):
            self.gcode.run_script_from_command(f"SAVE_VARIABLE VARIABLE=bt_usage_t{i} VALUE={count}")
        self._counts_unwritten = False
        # BT_PRINT_END (or a macro calling BT_FLUSH_STATS) comes through here: the deferred
        # moment where bt_last_tool catches up with whatever the print left mounted.
        self._save_last_tool('settled', self.get_var('current_tool', -1), force=True)

    def BT_FLUSH_STATS(self, gcmd):
        """Flush deferred toolchange stats to disk. BT_PRINT_END calls it; after a pause or
        cancel handle_idle_ready saves the counts without it."""
        self._flush_stats_to_disk()
        gcmd.respond_info("[BBOX] Stats flushed to disk.")

    # -- Automatic save of the counts --
    # Counts only, never bt_last_tool: that record says which tool a restart may trust, and
    # nothing here knows more about the toolhead than the code that last wrote it.

    def handle_idle_ready(self, print_time):
        """idle_timeout:ready, delegated by the proxy: the printer has gone quiet, so save any
        counts a paused, canceled or failed print left in memory. Runs inside Klipper's
        idle_timeout timer, so it only schedules the save, and nothing may raise."""
        try:
            if self._unsaved_counts():
                self.printer.get_reactor().register_callback(self._save_counts_when_idle)
        except Exception:
            logging.exception("[BBox] automatic stats save: couldn't schedule")

    def _save_counts_when_idle(self, eventtime):
        """Holds the G-code lock: SAVE_VARIABLE yields partway, and a RESUME or a tool change
        must not start in between. Everything is read again once the lock is ours. A save
        still pending across a BT_RELOAD needs no check: after a successful one memory has
        been reloaded from disk, and after a failed one this instance is still in use."""
        try:
            with self.gcode.get_mutex():
                self._write_unsaved_counts()
        except Exception:
            logging.exception("[BBox] automatic stats save failed")

    def _memory_counts_ahead(self, sv):
        """True when memory holds unwritten counts and may be trusted over disk: a lifetime
        total below the saved one means memory never loaded the real counts."""
        return (self._counts_unwritten
                and self.get_var('total_changes', 0) >= sv.get('bt_total_changes', 0))

    def _unsaved_counts(self):
        """(variable, value) pairs to write, empty while printing or when BBox has counted
        nothing it hasn't written (so counts reset by hand stay reset). Apart from the current
        streak the counts only grow, so a smaller one never replaces what is on disk."""
        if self.is_printing() or self.printer.lookup_object('save_variables', None) is None:
            return []
        sv = self._get_saved_vars()
        if not self._memory_counts_ahead(sv):
            return []
        streak = self.get_var('success_streak', 0)
        grow = [('bt_record_high', self.get_var('record_high', 0))]
        grow += [(f'bt_usage_t{i}', n)
                 for i, n in enumerate(self.get_var('tool_usage', []))]
        grow.append(('bt_total_changes', self.get_var('total_changes', 0)))
        wanted = [('bt_success_streak', streak)] if sv.get('bt_success_streak') != streak else []
        return wanted + [(name, value) for name, value in grow if value > sv.get(name, -1)]

    def _write_unsaved_counts(self):
        pairs = self._unsaved_counts()
        for name, value in pairs:
            self.gcode.run_script_from_command(f"SAVE_VARIABLE VARIABLE={name} VALUE={value}")
        if pairs:
            self._counts_unwritten = False     # a failed write raised: tried again later

    def _record_success(self, tool_index, force_save=True):
        """Increments counts in RAM; defers disk writes to print end when printing."""
        printing = self.is_printing()
        # Memory can be ahead of disk outside a print too: a macro that pauses and then
        # changes tools before anything saved the print's counts, or unsaved test changes.
        ahead = not printing and self._memory_counts_ahead(self._get_saved_vars())

        # One count per tool: a printer that had no saved counts at startup still holds the
        # empty list from bt_base.cfg
        usage = list(self.get_var('tool_usage', []))
        usage += [0] * (len(self.get_var('x_locs', [])) - len(usage))

        if printing or ahead:
            # Read from RAM (already current) — no disk I/O on the hot path
            new_total  = self.get_var('total_changes', 0) + 1
            new_streak = self.get_var('success_streak', 0) + 1
            new_record = max(new_streak, self.get_var('record_high', 0))
            new_tool_count = (usage[tool_index] if tool_index < len(usage) else 0) + 1
            new_streak_printing = (self.get_var('success_streak_printing', 0) + 1
                                   if printing else 0)
        else:
            sv = self._get_saved_vars()
            new_total      = sv.get('bt_total_changes', 0) + 1
            new_streak     = sv.get('bt_success_streak', 0) + 1
            new_record     = max(new_streak, sv.get('bt_record_high', 0))
            new_tool_count = sv.get(f'bt_usage_t{tool_index}', 0) + 1
            # Every tool's count, so memory holds nothing older than disk afterward
            usage          = [sv.get(f'bt_usage_t{i}', 0) for i in range(len(usage))]
            new_streak_printing = 0

        # Update RAM — always, so UI stays current
        self.set_var('total_changes', new_total)
        self.set_var('success_streak', new_streak)
        self.set_var('record_high', new_record)
        self.set_var('success_streak_printing', new_streak_printing)
        if tool_index < len(usage):
            usage[tool_index] = new_tool_count
            self.set_var('tool_usage', usage)

        # Disk writes: skipped during printing - saved by BT_FLUSH_STATS at print end, and by
        # handle_idle_ready once a paused or canceled print has gone quiet
        is_milestone = (new_total % self.SAVE_INTERVAL == 0)
        is_new_record = (new_streak == new_record)
        # Marked before writing and cleared only once everything is on disk, so that a save
        # which fails partway is finished at the next quiet moment.
        self._counts_unwritten = True
        if printing or not (force_save or is_milestone or is_new_record):
            return
        if ahead:
            # Other tools' counts may be waiting too: write everything that differs.
            self._write_unsaved_counts()
        else:
            self.gcode.run_script_from_command(f"SAVE_VARIABLE VARIABLE=bt_total_changes VALUE={new_total}")
            self.gcode.run_script_from_command(f"SAVE_VARIABLE VARIABLE=bt_success_streak VALUE={new_streak}")
            self.gcode.run_script_from_command(f"SAVE_VARIABLE VARIABLE=bt_record_high VALUE={new_record}")
            self.gcode.run_script_from_command(f"SAVE_VARIABLE VARIABLE=bt_usage_t{tool_index} VALUE={new_tool_count}")
            self._counts_unwritten = False

    def _reset_streak(self):
        self.set_var('success_streak', 0)
        self.gcode.run_script_from_command("SAVE_VARIABLE VARIABLE=bt_success_streak VALUE=0")

    def BT_STATS(self, gcmd):
        """Display toolchanger stats. Reads from RAM so values are current even mid-print."""
        total  = self.get_var('total_changes', 0)
        streak = self.get_var('success_streak', 0)
        record = self.get_var('record_high', 0)
        success_streak_printing = self.get_var('success_streak_printing', 0)
        usage  = self.get_var('tool_usage', [])
        x_locs = self.get_var('x_locs', [])

        lines = [
            "\n📊 --- BBOX TOOLCHANGER STATS ---",
            f"Lifetime Changes: {total}",
            f"Current Streak:   {streak} ✅",
            f"Record High:      {record} 🏆",
            f"Printing Streak:  {success_streak_printing}/{self.get_var('expected_changes', 0)} 🖨️",
            "\nUsage Distribution:"
        ]
        for i in range(len(x_locs)):
            count = usage[i] if i < len(usage) else 0
            pct = (count / total * 100) if total > 0 else 0
            lines.append(f"  T{i}: {count:4} times ({pct:2.0f}%)")
        lines.append("----------------------------------")
        gcmd.respond_info("\n".join(lines))

        # Also display current tool and extruder open state
        self.show_current_state();


    # --- CORE TOOLCHANGE LOGIC ---

    def BT_UNLOAD_TOOL(self, gcmd):
        """
        Unloads the currently attached tool to its dock, or the dock corresponding to parameter TOOL
        """
        tool_index = gcmd.get_int('TOOL', -1)
        before = self.get_var('current_tool', -1)
        if tool_index != -1 or before != -1:        # there is a tool to dock
            self._require_type(gcmd)
        self._save_last_tool_in_transit(before, -1)
        with self._keeping_tool_offsets():
            result = self._BT_UNLOAD_TOOL(gcmd, tool_index)
            if result is not None:
                # The "FAILURE" line above says why; the state is whatever the failure left
                # and bt_last_tool stays in transit. Raising fails the G-code call, so a macro
                # or Moonraker caller does not carry on as if the unload had worked.
                which = tool_index if tool_index != -1 else before
                raise gcmd.error(f"BT_UNLOAD_TOOL: T{which} unload failed (see the messages above)")
        self._save_last_tool_settled()

    def _BT_UNLOAD_TOOL(self, gcmd, tool_index = -1):
        if tool_index == -1:
            tool_index = self.get_var('current_tool', -1)
            if tool_index == -1:
                gcmd.respond_info("No current tool to unload")

        if tool_index != -1:
            x_locs = self.get_var('x_locs', [])
            if tool_index < 0 or tool_index >= len(x_locs):
                raise gcmd.error(f"Invalid tool index: {tool_index}")

            # Check current physical state against logic state. Skipped when tool
            # detection is bypassed: an explicit BT_UNLOAD_TOOL TOOL=n with
            # current_tool=-1 is how a mounted-but-unrecorded tool gets docked.
            if not self.tool_detect_bypassed() and not self.is_tool_present():
                raise gcmd.error("Unload failure: Sensor does not detect a tool to unload!")
        
#            gcmd.respond_info(f"Unloading tool to docking bay {tool_index}...")
            self.execute_move_and_wait(f"_BT_DO_UNLOAD_TOOL TOOL={tool_index}")
#            gcmd.respond_info("Performing wait/confirm test that tool has detached from toolhead")

        if not self.wait_for_tool_confirmed(False):
            self._reset_streak()
            gcmd.respond_info(f"❌ FAILURE: Physical tool T{tool_index} unload failed!")
            return -1

        self.set_var('current_tool', -1)

    def BT_LOAD_TOOL(self, gcmd):
        """
        Loads the tool specified by parameter TOOL
        """
        tool_index = gcmd.get_int('TOOL', -1)
        if tool_index == -1:
            raise gcmd.error("BT_LOAD_TOOL: TOOL must be specified")
        self._require_type(gcmd)
        self._save_last_tool_in_transit(self.get_var('current_tool', -1), tool_index)
        with self._keeping_tool_offsets():
            result = self._BT_LOAD_TOOL(gcmd, tool_index)
            if result is not None:
                raise gcmd.error(f"BT_LOAD_TOOL: T{tool_index} load failed (see the messages above)")
        self._save_last_tool_settled()

    def _homing_origin(self):
        """The live G-code offset as (x, y, z)."""
        origin = self.printer.lookup_object('gcode_move').get_status(None)['homing_origin']
        return (origin.x, origin.y, origin.z)

    def _offsets_of(self, tool):
        offsets = self.get_var('tool_offsets', [])
        return offsets[tool] if 0 <= tool < len(offsets) else (0, 0, 0)

    @contextlib.contextmanager
    def _keeping_tool_offsets(self):
        """
        For the commands that move tools without BT_CHANGE_TOOL's print bookkeeping
        (BT_LOAD_TOOL, BT_UNLOAD_TOOL, BT_TEST_CHANGE). The dock macros zero the G-code
        offset, so without this a tool is left mounted with no offsets: the next T<same>
        does nothing, and the next T<other> reads the missing offset as a Z baby step.
        Afterward, whether the command worked or not, the mounted tool gets its offsets
        plus the baby step that was live before (nothing mounted: zero). Does nothing when
        neither the mounted tool nor the offset changed, e.g. on a refusal. Never moves.
        """
        tool_before = self.get_var('current_tool', -1)
        origin_before = self._homing_origin()
        baby = round(origin_before[2] - self._offsets_of(tool_before)[2], 4)
        try:
            yield
        finally:
            try:
                tool = self.get_var('current_tool', -1)
                if tool != tool_before or self._homing_origin() != origin_before:
                    self._restore_tool_offsets(baby)
            except Exception:
                self._offsets_restore_failed()

    def _restore_tool_offsets(self, baby):
        """Put the mounted tool's G-code offsets back (nothing mounted: zero), plus the Z
        baby step `baby`. The one copy of this, shared by _keeping_tool_offsets and by
        BT_CHANGE_TOOL's failure exits. Never moves and never raises: it runs while an error
        is already on its way out, and must not replace it."""
        try:
            tool = self.get_var('current_tool', -1)
            ox, oy, oz = self._offsets_of(tool)
            if tool >= 0:
                oz += baby
                self.set_var('z_baby_step', baby)
            self.gcode.run_script_from_command(
                f'SET_GCODE_OFFSET X={ox} Y={oy} Z={oz} MOVE=0')
        except Exception:
            self._offsets_restore_failed()

    def _offsets_restore_failed(self):
        logging.exception("[BBox] could not restore the tool offsets")
        self.gcode.respond_info(
            "!! BBox: the tool offsets could not be restored. Dock the tool and "
            "restart Klipper before printing.")

    def _BT_LOAD_TOOL(self, gcmd, tool_index):
        if tool_index == -1:
            gcmd.respond_info(f"TOOL must be specified")
            return

        x_locs = self.get_var('x_locs', [])
        if tool_index < 0 or tool_index >= len(x_locs):
            raise gcmd.error(f"Invalid tool index: {tool_index}")

        # Make sure there isn't already a tool attached to the extruder. Bypassed,
        # BBox's own record is all there is to go on.
        if self.tool_present_or_assumed():
            if self.tool_detect_bypassed():
                raise gcmd.error(
                    f"Load Failure: Can not load tool while an existing tool is currently "
                    f"attached! BBox Launchpad's record says T{self.get_var('current_tool', -1)} is "
                    f"mounted (tool detection off).")
            raise gcmd.error(f"Load Failure: Can not load tool while an existing tool is currently attached!")
    
#        gcmd.respond_info(f"Loading Tool {tool_index}...")
        self.execute_move_and_wait(f"_BT_DO_LOAD_TOOL TOOL={tool_index}")

        # Confirm tool has attached
#        gcmd.respond_info("Performing wait/confirm test that tool has attached to toolhead")
        if not self.wait_for_tool_confirmed(True):
            self._reset_streak()
            gcmd.respond_info(f"❌ FAILURE: Physical tool T{tool_index} load failed!")
            return -1

        # Update our internal state for the current tool
        self.set_var('current_tool', tool_index)

    def BT_CHANGE_TOOL(self, gcmd):
        # --- Virtual → physical resolution (entry point; all helpers below use physical only) ---
        virtual_tool = gcmd.get_int('TOOL', -1)
        if virtual_tool == -1:
            physical_tool = -1
        else:
            virtual_map = self.get_var('virtual_map', list(range(len(self.get_var('x_locs', [])))))
            if virtual_tool < 0 or virtual_tool >= len(virtual_map):
                raise gcmd.error(f"BT_CHANGE_TOOL: Invalid virtual tool index: {virtual_tool}")
            physical_tool = virtual_map[virtual_tool]

        travel_spd = self.get_var('travel_spd', 9000)
        current_tool = self.get_var('current_tool', -1)

        # Skip if already on the requested tool
        if physical_tool == current_tool and physical_tool != -1:
            return

        # Before anything is saved, heated or moved. A request with no tool to dock or pick
        # up (nothing mounted, none asked for) goes on as always.
        if physical_tool != -1 or current_tool != -1:
            self._require_type(gcmd)

        # Step 1: fan save + M107 (no Z logic here — handled below)
        self.gcode.run_script_from_command('_BEFORE_TOOLCHANGE')

        # Step 2: save gcode state (position, active offsets, mode, feed rate)
        self.gcode.run_script_from_command('SAVE_GCODE_STATE NAME=_PRE_TOOLCHANGE')

        # Step 3: capture gcode X/Y/Z before any movement (in current tool's offset space)
        gcode_move = self.printer.lookup_object('gcode_move')
        gcode_pos = gcode_move.get_status(None)['gcode_position']
        saved_x = gcode_pos.x
        saved_y = gcode_pos.y
        saved_z = gcode_pos.z

        # Capture baby-step delta: the live Z gcode offset minus the current tool's
        # calibrated Z offset. This is any user adjustment (Mainsail baby-step buttons,
        # SET_GCODE_OFFSET Z_ADJUST, etc.) that sits on top of the per-tool calibration.
        # We re-apply it after loading the new tool so it survives the tool change.
        current_z_homing = gcode_move.get_status(None)['homing_origin'].z
        current_tool_z = 0.0
        if current_tool >= 0:
            _offsets = self.get_var('tool_offsets', [])
            if current_tool < len(_offsets):
                current_tool_z = _offsets[current_tool][2]
        z_baby_step = round(current_z_homing - current_tool_z, 4)
        self.set_var('z_baby_step', z_baby_step)

        # Step 4: safety Z lift — clamped to printer Z max so we don't error at high Z
        toolhead = self.printer.lookup_object('toolhead')
        cur_physical_z = toolhead.get_position()[2]
        eventtime = self.printer.get_reactor().monotonic()
        z_max = toolhead.get_status(eventtime)['axis_maximum'].z
        #self.gcode.respond_info(f"[BBOX] WARNING: axis_maximum == {z_max}")

        saved_accel = toolhead.get_status(eventtime)['max_accel']
        accel_tc = self.get_var('accel_toolchange', 10000)
        self.gcode.run_script_from_command(f'SET_VELOCITY_LIMIT ACCEL={accel_tc}')

        try:
            # If Z homes toward maximum (endstop at top), the endstop trigger position
            # is the true physical ceiling — more reliable than axis_maximum which may
            # be configured higher than where the endstop actually fires.
            if self.z_homing_positive_dir and self.z_pos_endstop is not None:
                z_max = min(z_max, self.z_pos_endstop)
                #self.gcode.respond_info(f"[BBOX] WARNING: homing_positive_dir is True, using position_endstop {self.z_pos_endstop} as Z max")

            # Toolchange is likely over the print itself, so we want to lift above the print. 3mm is very safe but
            # takes time. After the toolchange and right be fore we resume the print I can observe the time it takes to lower back down 
            # and believe this gives an opportunity for slight ooze to come out of the nozzle before it has a chance to be pushed out onto
            # the prime tower. So I've made this value configurable (z_safety_height) with a default value 0.2mm
            z_safety_height = self.get_var('z_safety_height', 0.2)
            safe_lift = min(z_safety_height, z_max - cur_physical_z - 0.5)
            if safe_lift > 0.01:
                self.execute_move_and_wait(f'G91\nG1 Z{safe_lift:.3f} F{travel_spd}\nG90')

            # Step 5: zero offsets so all dock movements use raw absolute coordinates
            self.gcode.run_script_from_command('SET_GCODE_OFFSET X=0 Y=0 Z=0 MOVE=0')

            # Step 6: Removed as it is now actually implemented by _BT_DO_UNLOAD_TOOL which is executed a part of the _BT_CHANGE_TOOL

            # Step 7: physical unload + load (dock movements, gear open/close, sensor checks)
            # bt_last_tool is marked in transit first (a no-op while printing), so a
            # power loss mid-change is reported as such rather than as a settled tool.
            self._save_last_tool_in_transit(current_tool, physical_tool)
            printing = self.is_printing()
            cause = None
            try:
                failed = self._BT_CHANGE_TOOL(gcmd, physical_tool, allow_retry = printing) != None
            except self.printer.command_error as e:
                # An error raised inside the dock sequence (sensor mismatch, a move error, ...)
                # is a failed change like any other: a print pauses on it. Outside a print it
                # goes on as it was. Only gcode errors: anything else is a bug and must not
                # hide behind a pause.
                if not printing:
                    self._restore_tool_offsets(z_baby_step)
                    raise
                failed, cause = True, e
            if failed:
                # An unload or load failed during the toolchange. If we are mid-print, pause so the
                # user can fix the issue and resume. If we aren't printing, just raise an error.
                msg = f"❌ FAILURE: Change to virtual T{virtual_tool} (physical T{physical_tool}) failed!"
                if cause is not None:
                    msg += f" ({cause})"
                # What is raised must be plain ASCII: Moonraker shows a Klipper error that has any
                # other character (the cross above, a dash in `cause`) as just "Unknown", so the
                # sidecar would not see the text. The console line above keeps its cross.
                plain = msg.replace("❌ ", "").encode("ascii", "replace").decode("ascii")
                # The dock macros zeroed the G-code offset (Step 5) and this exit skips Step 8,
                # so a mounted tool would be left with none. Put them back first: PAUSE saves the
                # state RESUME restores, so it has to be saved with the right offsets.
                self._restore_tool_offsets(z_baby_step)
                if printing:
                    if self.printer.lookup_object('pause_resume', None) is not None:
                        gcmd.respond_info(msg + " Print will be paused.")
                        self.gcode.run_script_from_command('PAUSE')
                        return -1
                    # No [pause_resume]: raising ends the print - virtual_sdcard marks it
                    # errored and runs on_error_gcode. Heaters off first so an unattended
                    # failure doesn't leave hotends hot.
                    self.gcode.run_script_from_command('TURN_OFF_HEATERS')
                    raise gcmd.error(plain + " Print aborted ([pause_resume] not configured).")
                raise gcmd.error(plain)

            # Step 7b: optional nozzle wipe (bt_nozzle_wipe.cfg). Offsets are still zero
            # here, so the brush rectangle is in machine coordinates, and the part fan is
            # still off (restored by _AFTER_TOOLCHANGE in Step 9).
            # The new tool is mounted by now and Step 5's zero offsets are still live. If the
            # wipe raises, Step 8 never runs, so put the mounted tool's offsets (plus the baby
            # step) back before the error goes on: the printer must not be left standing with
            # no offsets. The error itself still propagates (a print ends rather than pauses:
            # a broken wipe macro is a config bug, not a failed change).
            if physical_tool >= 0:
                try:
                    self._maybe_nozzle_wipe(physical_tool)
                except Exception:
                    self._restore_tool_offsets(z_baby_step)
                    raise

            # Step 8: post-change state restore + new tool offsets + position restore
            if physical_tool >= 0:
                # Restore gcode mode/speed; also restores old offsets (overridden immediately below)
                self.gcode.run_script_from_command(
                    'RESTORE_GCODE_STATE NAME=_PRE_TOOLCHANGE MOVE=0'
                )
                tool_offsets = self.get_var('tool_offsets', [])
                ox, oy, oz = tool_offsets[physical_tool] if physical_tool < len(tool_offsets) else (0, 0, 0)
                self.gcode.run_script_from_command(
                    f'SET_GCODE_OFFSET X={ox} Y={oy} Z={oz + z_baby_step} MOVE=0'
                )

                # Restore X/Y/Z as needed
                restore_x = self.get_var('restore_after_toolchange_x', 0)
                restore_y = self.get_var('restore_after_toolchange_y', 0)
                restore_z = self.get_var('restore_after_toolchange_z', 0)

                if restore_x or restore_y or restore_z:
                    move_cmds = ['G90']
                    if restore_x and restore_y:
                        move_cmds.append(f'G1 X{saved_x:.3f} Y{saved_y:.3f} F{travel_spd}')
                    elif restore_x:
                        move_cmds.append(f'G1 X{saved_x:.3f} F{travel_spd}')
                    elif restore_y:
                        move_cmds.append(f'G1 Y{saved_y:.3f} F{travel_spd}')
                    if restore_z:
                        # Add a small extra Z lift if printing as this position is likely on the
                        # prime tower and when resuming the print we don't want to drag
                        # against the top of a wobbly prime tower.
                        extra_lift = 0.2 if self.is_printing() else 0.0
                        move_cmds.append(f'G1 Z{saved_z + extra_lift:.3f} F{travel_spd}')
                    self.execute_move_and_wait('\n'.join(move_cmds))


                # Return to original gcode Z if restore_z didn't already handle it
                # AND we are NOT printing. If we are printing then Z will automatically
                # be handled by the print job. Otherwise we should restore Z as the
                # toolchange was a diagnostic or user-initiated action and we want to return 
                # to the original Z height after the toolchange completes.
                if not restore_z and not self.is_printing():
#                    self.execute_move_and_wait(f'G90\nG1 Z{saved_z:.3f} F{travel_spd}')
                    # Using run_script_from_command instead of execute_move_and_wait as we don't need to wait for the move to finish
                    self.gcode.run_script_from_command(f'G90\nG1 Z{saved_z:.3f} F{travel_spd}')

            else:
                # Unload-only: restore state and zero offsets
                self.gcode.run_script_from_command(
                    'RESTORE_GCODE_STATE NAME=_PRE_TOOLCHANGE MOVE=0'
                )
                self.gcode.run_script_from_command('SET_GCODE_OFFSET X=0 Y=0 Z=0 MOVE=0')

        finally:
            self.gcode.run_script_from_command(f'SET_VELOCITY_LIMIT ACCEL={saved_accel}')

        # Step 9: fan restore
        self.gcode.run_script_from_command('_AFTER_TOOLCHANGE')

        # Step 10: record success
        if physical_tool >= 0:
            self._record_success(physical_tool, force_save=True)
        self._save_last_tool_settled()

        # Enable the following if you want Klipper to actually honor the active extruder for each tool, 
        # which would allow Mainsail's extruder selection dropdown and console T commands to reflect the current tool. 
        # This is a bit more invasive as it requires syncing the physical tool index with Klipper's internal active extruder state, 
        # but it is doable. For now we are leaving it disabled as it doesn't add much value and could potentially cause confusion 
        # if there are any edge cases where the sync doesn't work correctly.
        if False:
            # Update Klipper's internal state for the current tool so that it's accurate for the console and any future commands
            extruder = "extruder" if physical_tool <= 0 else f"extruder{physical_tool}"

            # 1. Clear the physical motor away from any virtual motion queues
            self.gcode.run_script_from_command('SYNC_EXTRUDER_MOTION EXTRUDER=extruder MOTION_QUEUE=""')
            # 2. Update the active extruder to be the primary extruder so that Klipper and Mainsail's internal state is correct
            self.gcode.run_script_from_command(f'ACTIVATE_EXTRUDER EXTRUDER={extruder}')
            # 3. Explicitly lock the stepper back to the native extruder queue
            self.gcode.run_script_from_command(f'SYNC_EXTRUDER_MOTION STEPPER=extruder EXTRUDER=extruder MOTION_QUEUE={extruder}')

    def _y_homes_toward_docks(self):
        """True when Y homes toward the dock side, going by EITHER the answered dock
        side or the sign of dock_safe_y (it points from the bays out to the entrance, so
        the docks lie the other way). A Y endstop on that side is unsupported for now,
        because every homing the toolchanger relies on starts from a spot clear of the
        bays. False when the homing side is unknown. This is the pure geometry: it
        deliberately ignores whether dock_y is still the placeholder, since the first
        dock calibration runs before dock_y exists."""
        positive = getattr(self, 'y_homes_positive', None)
        if positive is None:
            return False
        if self._homes_to_dock_side():
            return True
        try:
            safe_y = float(self.get_var('dock_safe_y', 0) or 0)
        except (TypeError, ValueError):
            return False
        return (positive and safe_y < 0) or ((not positive) and safe_y > 0)

    def _y_homing_explanation(self):
        return "Y homes to the same side as the docks. Y must home away from the docks."

    def _retry_allowed(self, gcmd, step):
        """The retry re-homes X and Y. With Y homing toward the docks that could drive
        the toolhead into a bay, so the failure goes straight to the normal failure
        handling (the caller pauses) with a reason, instead of a retry."""
        if not self._y_homes_toward_docks():
            return True
        gcmd.respond_info(
            "❌ FAILURE: {} failed. Not retrying: re-homing could drive the toolhead "
            "into a dock. {}".format(step, self._y_homing_explanation()))
        return False

    def _retreat_to_dock_entrance(self, gcmd):
        """Before a retry re-homes, back the toolhead out to the dock entrance line if it is
        on the dock side of it, so the home never starts from inside a bay. Y only: X moves
        near the docks are the dangerous ones. A no-op on every normal failure (the failure
        is detected after the whole dock sequence, so the toolhead is already at the exit),
        and whenever the geometry isn't known or the printer isn't homed."""
        x_locs = self.get_var('x_locs', [])
        dock_y = self.get_var('dock_y', None)
        safe_y = float(self.get_var('dock_safe_y', 0) or 0)
        if not x_locs or dock_y is None or dock_y >= 10000 or safe_y == 0:
            return
        if not self._axes_homed('xy'):
            return
        toolhead = self.printer.lookup_object('toolhead')
        entrance = dock_y + safe_y
        sign = 1.0 if safe_y > 0 else -1.0
        cur_y = toolhead.get_position()[1]
        if (cur_y - entrance) * sign >= 0:
            return
        # Kinematic frame, so G90/G91 and gcode offsets don't matter. feed_slow is mm/min
        # (it is used as a G0 F); manual_move takes mm/s.
        feed_slow = float(self.get_var('feed_slow', 5000))
        toolhead.manual_move([None, entrance, None, None], feed_slow / 60.0)
        toolhead.wait_moves()
        gcmd.respond_info(f"Toolchanger: retreated to the dock entrance (Y {entrance:.2f}) before re-homing.")

    # Unloads current tool if one is active, then loads the tool
    # specified by 'new_tool' (if it isn't -1). Returns -1 on unload, -2 on load failure, None otherwise
    # If 'allow_retry' is True, will perform one retry of the failed step (retreat to the dock entrance, re-home X and Y, then retry the step that failed)
    def _BT_CHANGE_TOOL(self, gcmd, new_tool, allow_retry = False):
        current_tool = self.get_var('current_tool', -1)
        x_locs = self.get_var('x_locs', [])

        # if specified tool is -1 then this may be a request to unload the current tool
        # without switching to an new tool. This is why the following range check uses "< -1"
        if new_tool < -1 or new_tool >= len(x_locs):
            raise gcmd.error(f"Invalid tool index: {new_tool}")

        if current_tool != -1:
            if self._BT_UNLOAD_TOOL(gcmd, current_tool) == -1:
                if allow_retry and self._retry_allowed(
                        gcmd, f"Unload of physical T{current_tool}"):
                    gcmd.respond_info(f"❌ FAILURE: Unload of physical T{current_tool} failed! Will perform 1 retry.")
                    # Back out of the dock lane first, then home X and Y. Klipper ignores the
                    # order of G28's arguments: the printer's [homing_override] decides it, and
                    # it must be safe starting from the dock entrance lane.
                    self._retreat_to_dock_entrance(gcmd)
                    self.gcode.run_script_from_command('G28 X Y')
                    # Then retry the unload step
                    if self._BT_UNLOAD_TOOL(gcmd, current_tool) == -1:
                        gcmd.respond_info(f"❌ FAILURE: Retry unload of physical T{current_tool} failed!")
                        return -1
                    else:
                        gcmd.respond_info(f"✓ Toolchanger: Retry unload of physical T{current_tool} succeeded!")
                else:
                    return -1

        if new_tool != -1:
            if self._BT_LOAD_TOOL(gcmd, new_tool) == -1:
                if allow_retry and self._retry_allowed(
                        gcmd, f"Load of physical T{new_tool}"):
                    gcmd.respond_info(f"❌ FAILURE: Load of physical T{new_tool} failed! Will perform 1 retry.")
                    # Back out of the dock lane first, then home X and Y. Klipper ignores the
                    # order of G28's arguments: the printer's [homing_override] decides it, and
                    # it must be safe starting from the dock entrance lane.
                    self._retreat_to_dock_entrance(gcmd)
                    self.gcode.run_script_from_command('G28 X Y')
                    # Then retry the load step
                    if self._BT_LOAD_TOOL(gcmd, new_tool) == -1:
                        gcmd.respond_info(f"❌ FAILURE: Retry load of physical T{new_tool} failed!")
                        return -1
                    else:
                        gcmd.respond_info(f"✓ Toolchanger: Retry load of physical T{new_tool} succeeded!")
                else:
                    return -2

    def BT_FORCE_TOOL_STATE(self, gcmd):
            """
            Manually overrides the internal state.
            Usage: BT_FORCE_TOOL_STATE TOOL=1  or  BT_FORCE_TOOL_STATE TOOL=-1 (for empty)
            T= is accepted as a legacy alias for TOOL=.
            """
            new_t = gcmd.get_int('TOOL', None)
            legacy_t = gcmd.get_int('T', None)
            if new_t is None:
                new_t = legacy_t
            elif legacy_t is not None and legacy_t != new_t:
                raise gcmd.error("BT_FORCE_TOOL_STATE: TOOL={} and T={} disagree; use TOOL only"
                                 .format(new_t, legacy_t))

            if new_t is None:
                raise gcmd.error("BT_FORCE_TOOL_STATE: You must provide a TOOL parameter (e.g., TOOL=-1 for empty)")

            # Optional: Safety check. If user says T=1, but sensor is empty, warn them.
            # Silent when tool detection is bypassed: the sensor isn't being trusted.
            bypassed = self.tool_detect_bypassed()
            if not bypassed and new_t != -1 and not self.is_tool_present():
                gcmd.respond_info("!!! WARNING: Syncing to T{}, but sensor is NOT triggered!".format(new_t))

            if not bypassed and new_t == -1 and self.is_tool_present():
                gcmd.respond_info("!!! WARNING: Syncing to EMPTY, but sensor IS triggered!")

            self.set_var('current_tool', new_t)
            # Written even mid-print: a manual override is exactly the moment the
            # record must stop claiming whatever it said before.
            self._save_last_tool('settled', new_t, force=True)
            self._apply_forced_tool_offsets(new_t)
            gcmd.respond_info("✓ Toolchanger state manually synced to T{}".format(new_t))

    def _apply_forced_tool_offsets(self, tool):
        """BT_FORCE_TOOL_STATE says which tool is mounted; the live G-code offset has to
        agree, or the tool is left with none (after a failure or a restart the dock macros
        have zeroed them) or with the previous tool's. Sets the tool's exact offsets, or
        zero for none, without moving. Any Z baby step is dropped: a forced state starts
        clean, and the usual 'live Z minus the old tool's Z' would read a restart's zero
        offset as a negative baby step. Never raises: the state itself is already set."""
        try:
            ox, oy, oz = self._offsets_of(tool) if tool >= 0 else (0, 0, 0)
            self.set_var('z_baby_step', 0.0)
            self.gcode.run_script_from_command(
                f'SET_GCODE_OFFSET X={ox} Y={oy} Z={oz} MOVE=0')
        except Exception:
            logging.exception("[BBox] could not set the offsets for the forced tool")
            self.gcode.respond_info(
                "!! BBox: the tool offsets could not be set. Dock the tool and "
                "restart Klipper before printing.")

    def BT_TEST_TOOL(self, gcmd):
        """
        Tests load/unloading of the specified tool (TOOL) for the specified number of times (COUNT)
        """
        count = gcmd.get_int('COUNT', 1)
        tool_index = gcmd.get_int('TOOL', -1)
        x_locs = self.get_var('x_locs', [])
        if tool_index < 0 or tool_index >= len(x_locs):
            raise gcmd.error(f"Invalid tool index: {tool_index}")
        self._require_type(gcmd)
        self._require_dock_setup(gcmd, "BT_TEST_TOOL")
        self._require_xy_homed(gcmd, "BT_TEST_TOOL")

        # The dock macros zero the G-code offset, so a failure part way (or an error raised
        # inside) would leave a mounted tool with no offsets: see _keeping_tool_offsets().
        with self._keeping_tool_offsets():
            for i in range(count):
                gcmd.respond_info(f"Loading tool T{tool_index} {i+1}/{count}...")
                if self._change_and_record(gcmd, tool_index) is not None:
                    gcmd.respond_info(f"❌ FAILURE: Physical tool T{tool_index} load failed!")
                    raise gcmd.error(f"BT_TEST_TOOL: T{tool_index} load failed on round {i+1}/{count} "
                                     f"(see the messages above)")
                gcmd.respond_info(f"unloading tool T{tool_index} {i+1}/{count}...")
                # A change to -1 is an unload. (A second change to the same tool unloaded it and
                # then loaded it again.) Nothing is mounted afterward, so no final unload is
                # needed; after a failure none is attempted either: that would send a tool toward
                # a dock that has just failed.
                if self._change_and_record(gcmd, -1) is not None:
                    gcmd.respond_info(f"❌ FAILURE: Physical tool T{tool_index} unload failed!")
                    raise gcmd.error(f"BT_TEST_TOOL: T{tool_index} unload failed on round {i+1}/{count} "
                                     f"(see the messages above)")

    def BT_TEST_CYCLE(self, gcmd):
        """
        Cycles through tools COUNT number of times. If SQUARE is provided performs a trace square at the specified speed (mm/min) after each tool change.
        The square spans the bed, worked out from the axis limits and the dock position. The speed is clamped to 6000..travel_spd.
        MARGIN (mm, default 10) keeps the square that far inside the axis limits, including the far Y end.
        TOOLS optionally restricts which tools are tested and in what order (comma-separated indices).
        Usage: BT_TEST_CYCLE COUNT=5 SQUARE=6000 MARGIN=15 TOOLS=0,1,3
        """
        trace_square, margin = self._square_options(gcmd)

        count = gcmd.get_int('COUNT', 1)
        x_locs = self.get_var('x_locs', [])
        num_tools = len(x_locs)

        tools_to_test = self._parse_tool_index_list(gcmd, 'TOOLS', num_tools)
        if not tools_to_test:
            tools_to_test = list(range(num_tools))
        self._require_type(gcmd)
        self._require_dock_setup(gcmd, "BT_TEST_CYCLE")
        self._require_xy_homed(gcmd, "BT_TEST_CYCLE")

        tools_label = ','.join(str(t) for t in tools_to_test)
        gcmd.respond_info(f"🚀 Starting Stress Test: {count} cycles through tools [{tools_label}].")
        totalChanges = count * len(tools_to_test)
        gcmd.respond_info(f"Total tool changes to be performed: {totalChanges}")

        # The dock macros zero the G-code offset. A failed change returns early (or an error
        # is raised) with a tool possibly still mounted: _keeping_tool_offsets() puts its
        # offsets back. After a complete run nothing is mounted and zero is right.
        with self._keeping_tool_offsets():
            tally = 0
            for i in range(count):
                gcmd.respond_info(f"--- Starting Cycle {i+1}/{count} ---")

                for t_index in tools_to_test:
                    tally += 1
                    gcmd.respond_info(f"Changing to tool T{t_index} {tally}/{totalChanges}...")

                    # Use _BT_CHANGE_TOOL to perform the actual tool change. It returns -1 if the unload step failed, -2 if the load step failed, 
                    # and None if successful. We treat any non-None return as a failure and halt the test immediately to avoid further stress on the hardware.
                    # If _BT_CHANGE_TOOL raises gcmd.error, this loop stops IMMEDIATELY and the printer halts.
                    if self._change_and_record(gcmd, t_index) != None:
                        gcmd.respond_info(f"❌ FAILURE: Physical tool T{t_index} change failed! Testing halted at cycle {i+1}, tool T{t_index}.")
                        raise gcmd.error(f"BT_TEST_CYCLE: change to T{t_index} failed at cycle {i+1} of {count} "
                                         f"(see the messages above)")

                    # Use the internal record but don't force disk writes every time
                    self._record_success(t_index, force_save=False)

                    self._trace_square_if(trace_square, margin)

            self._save_last_tool_in_transit(self.get_var('current_tool', -1), -1)
            if self._BT_UNLOAD_TOOL(gcmd, -1) is not None:
                # The "FAILURE" line above says why; bt_last_tool stays in transit.
                raise gcmd.error(f"BT_TEST_CYCLE: the final unload failed after {count} cycles "
                                 f"(see the messages above)")
            self._save_last_tool_settled()
            gcmd.respond_info("✅ Stress test complete! All cycles successful.")        

    def _require_xy_homed(self, gcmd, cmd):
        """For the test commands, before anything is written: unhomed, the first move would
        fail with bt_last_tool already marked in transit for a tool that never moved."""
        if not self._axes_homed('xy'):
            raise gcmd.error(f"{cmd}: home X and Y first")

    def _change_and_record(self, gcmd, tool):
        """_BT_CHANGE_TOOL for the test commands, keeping bt_last_tool as BT_CHANGE_TOOL does:
        in transit before anything moves, settled only once the change succeeded."""
        self._save_last_tool_in_transit(self.get_var('current_tool', -1), tool)
        result = self._BT_CHANGE_TOOL(gcmd, tool)
        if result is None:
            self._save_last_tool_settled()
        return result

    def _square_options(self, gcmd):
        """(speed, margin) from SQUARE= and MARGIN=, shared by BT_TEST_CYCLE and
        BT_TEST_CHANGE so the two cannot drift. speed is -1 without SQUARE; otherwise
        it is clamped to 6000..travel_spd (mm/min). margin None leaves it to
        _BT_TRACE_SQUARE's own default (10mm)."""
        trace_square = gcmd.get_int('SQUARE', -1)
        if trace_square > 0:
            # min() outermost so a travel_spd below 6000 is still respected.
            trace_square = int(min(float(self.get_var('travel_spd', 20000)), max(6000, trace_square)))
        margin = gcmd.get_float('MARGIN', None, minval=0.)
        return trace_square, margin

    def _trace_square_if(self, trace_square, margin):
        if trace_square > 0:
            self.gcode.run_script_from_command(
                f'_BT_TRACE_SQUARE F={trace_square}'
                + (f' MARGIN={margin}' if margin is not None else '')
            )

    def BT_TEST_CHANGE(self, gcmd):
        """
        One physical tool change for the cycle-test dialog, which sends one of these per step so
        that it can stop between changes. Unlike BT_TEST_CYCLE every failure RAISES, so the caller
        (Moonraker's script call) gets Klipper's message instead of a success with an error in the log.
        TOOL is a physical tool (as BT_TEST_CYCLE); TOOL=-1 docks the mounted tool.
        SQUARE (mm/min, clamped like BT_TEST_CYCLE) and MARGIN (mm) trace the bed outline after a load.
        Usage: BT_TEST_CHANGE TOOL=2 [SQUARE=12000] [MARGIN=10]
        """
        tool = gcmd.get_int('TOOL', None)
        if tool is None:
            raise gcmd.error("BT_TEST_CHANGE: TOOL is required (TOOL=-1 docks the mounted tool)")
        trace_square, margin = self._square_options(gcmd)

        # Refusals first: nothing may move before every one of them has passed.
        if self.is_printing():
            raise gcmd.error("BT_TEST_CHANGE: refused while printing")
        if self._print_active():
            # print_stats says 'paused': the print still owns the toolhead and its tool.
            raise gcmd.error("BT_TEST_CHANGE: refused while a print is paused (finish or cancel it first)")
        x_locs = self.get_var('x_locs', [])
        if tool < -1 or tool >= len(x_locs):
            raise gcmd.error(f"BT_TEST_CHANGE: invalid tool index {tool} "
                             f"(this printer has physical tools 0..{len(x_locs) - 1})")
        current = self.get_var('current_tool', -1)
        if tool == current:
            gcmd.respond_info("BT_TEST_CHANGE: no tool is mounted, nothing to dock" if tool == -1
                              else f"BT_TEST_CHANGE: T{tool} is already mounted, nothing to do")
            return
        self._require_type(gcmd)
        self._require_dock_setup(gcmd, "BT_TEST_CHANGE")
        # The docks the move goes through: the tool coming off (if any) and the one going on.
        for t in (current, tool):
            if t >= 0 and self._dock_unset(t):
                raise gcmd.error(f"BT_TEST_CHANGE: the dock of T{t} is not calibrated yet "
                                 f"(x_locs/dock_y still hold the {BT_XLOCS_PLACEHOLDER} placeholder)")
        if not self._axes_homed('xy'):
            raise gcmd.error("BT_TEST_CHANGE: home X and Y first")

        # The offsets go back on after the outline, which is traced in machine coordinates
        # like BT_TEST_CYCLE's.
        with self._keeping_tool_offsets():
            self._save_last_tool_in_transit(current, tool)
            result = self._BT_CHANGE_TOOL(gcmd, tool)
            if result is not None:
                # -1 = the unload failed, -2 = the load failed. bt_last_tool stays in transit and
                # the tool state is whatever the failure left; the user decides what comes next.
                step = 'unload' if result == -1 else 'load'
                raise gcmd.error(f"BT_TEST_CHANGE: {'docking' if tool < 0 else f'change to T{tool}'} "
                                 f"failed at the {step} step (see the messages above)")
            self._save_last_tool_settled()
            if tool >= 0:
                self._record_success(tool, force_save=False)
                self._trace_square_if(trace_square, margin)

    def _dock_unset(self, tool):
        """True when physical tool's dock is still the placeholder (x_locs entry or dock_y)."""
        x_locs = self.get_var('x_locs', [])
        dock_y = self.get_var('dock_y', None)
        if tool >= len(x_locs) or x_locs[tool] >= BT_XLOCS_PLACEHOLDER:
            return True
        return dock_y is None or dock_y >= BT_XLOCS_PLACEHOLDER

    def BT_SET_GATE_MAP(self, gcmd):
        import re, json
        # Klipper uses shlex (posix=True) which strips all quotes before the handler
        # sees the params. We bypass this by reading the raw command string and
        # extracting MAP ourselves so that the JSON arrives intact.
        raw = gcmd.get_raw_command_parameters()
        m = re.search(r'MAP\s*=\s*(\{.*\})', raw, re.IGNORECASE | re.DOTALL)
        map_str = m.group(1).strip() if m else '{}'
        quiet   = gcmd.get_int('QUIET', 0)
        try:
            gate_map = {int(k): v for k, v in json.loads(map_str).items()}
        except Exception as e:
            gcmd.respond_info(f"[BBox] BT_SET_GATE_MAP parse error: {e}")
            return

        num_tools = len(self.get_var('x_locs', []))
        colors    = list(self.get_var('filament_colors', [''] * num_tools))
        materials = list(self.get_var('gate_material',   [''] * num_tools))
        names     = list(self.get_var('gate_name',       [''] * num_tools))
        temps     = list(self.get_var('gate_temp',       [0]  * num_tools))

        for gate_idx, data in gate_map.items():
            i = int(gate_idx)
            if i < 0 or i >= num_tools:
                continue
            raw_color = str(data.get('color', ''))
            colors[i]    = ('#' + raw_color[:6].lower()) if len(raw_color) >= 6 else ''
            materials[i] = str(data.get('material', ''))
            names[i]     = str(data.get('name', ''))
            temps[i]     = int(data.get('temp', 0) or 0)

        self.set_var('filament_colors', colors)
        self.set_var('gate_material',   materials)
        self.set_var('gate_name',       names)
        self.set_var('gate_temp',       temps)

        for i in range(num_tools):
            color_str = colors[i]
            color_int = int(color_str.lstrip('#'), 16) if color_str else -1
            self.gcode.run_script_from_command(f'SAVE_VARIABLE VARIABLE=bt_color_{i} VALUE={color_int}')
            self.gcode.run_script_from_command(f'SAVE_VARIABLE VARIABLE=bt_material_{i} VALUE=\'"{materials[i]}"\'')
            self.gcode.run_script_from_command(f'SAVE_VARIABLE VARIABLE=bt_name_{i} VALUE=\'"{names[i]}"\'')
            self.gcode.run_script_from_command(f'SAVE_VARIABLE VARIABLE=bt_temp_{i} VALUE={temps[i]}')

        if not quiet:
            gcmd.respond_info(f"[BBox] Gate map updated for {num_tools} gates")

    def BT_SET_TOOL_MAP(self, gcmd):
        map_str   = gcmd.get('MAP', '')
        quiet     = gcmd.get_int('QUIET', 0)
        num_tools = len(self.get_var('x_locs', []))
        try:
            indices = [int(x.strip()) for x in map_str.split(',')]
        except Exception as e:
            gcmd.respond_info(f"[BBox] BT_SET_TOOL_MAP parse error: {e}")
            return

        virtual_map = indices[:num_tools]
        while len(virtual_map) < num_tools:
            virtual_map.append(len(virtual_map))

        self.set_var('virtual_map', virtual_map)
        for i, phys in enumerate(virtual_map):
            self.gcode.run_script_from_command(f'SAVE_VARIABLE VARIABLE=bt_map_{i} VALUE={phys}')

        if not quiet:
            gcmd.respond_info(f"[BBox] Tool map updated: {virtual_map}")

    def _set_position_homed(self, toolhead, newpos):
        """Set the toolhead position and mark X/Y/Z as homed.

        Handles Klipper's API change: newer versions expect homing_axes as a string
        ("xyz"), older versions as a tuple of indices ((0, 1, 2)). Passing the wrong
        type silently fails to set the kinematic limits (no error, axes stay unhomed),
        so we try the modern string form first and fall back to the tuple.
        """
        toolhead.get_last_move_time()
        try:
            toolhead.set_position(newpos, homing_axes="xyz")
        except (TypeError, ValueError):
            toolhead.set_position(newpos, homing_axes=(0, 1, 2))

    def _resolve_included_path(self, filename):
        """Resolve `filename`'s real on-disk path by finding the [include ...]
        line in printer.cfg whose basename matches it — so this follows
        whatever printer.cfg actually has live (top-level, bt_config/, or
        anywhere else), never a guessed fixed location.

        A glob include (e.g. `[include bt_config/bt_tool_offsets*.cfg]`, the
        form that lets Klipper tolerate a file that doesn't exist yet) matches
        too: the pattern's basename is fnmatch'd against `filename` and the
        returned path is that include's directory plus the literal `filename`.
        Exact matches are preferred over glob matches.

        Raises a plain Exception (caught by the proxy layer) if no matching
        include exists."""
        printer_cfg = self.printer.get_start_args()['config_file']
        config_dir = os.path.dirname(printer_cfg)
        # Klipper's own include rule (see _BT_LIVE_INCLUDE_RE); live includes only.
        glob_match = None
        with open(printer_cfg, 'r') as f:
            for line in f:
                inc = _bt_include_parse(line)
                if not inc or inc[0]:
                    continue
                inc_path = inc[1]
                inc_base = os.path.basename(inc_path)
                if inc_base == filename:
                    return os.path.normpath(os.path.join(config_dir, inc_path))
                if (glob_match is None and glob.has_magic(inc_base)
                        and fnmatch.fnmatch(filename, inc_base)):
                    glob_match = os.path.normpath(os.path.join(
                        config_dir, os.path.dirname(inc_path), filename))
        if glob_match is not None:
            return glob_match
        raise Exception(
            f"No '[include ...{filename}]' line found in {printer_cfg} — "
            f"add one before this command can locate/save {filename}.")

    def _bt_customize_path(self):
        return self._resolve_included_path('bt_customize.cfg')

    def _bt_tool_offsets_path(self):
        """On-disk path of the machine-written offsets file, or None if
        printer.cfg has no include for it yet.

        None is not an error: a printer whose printer.cfg predates the glob
        include simply keeps writing offsets into bt_customize.cfg exactly as
        before (see _offsets_write_target), so nothing regresses until the
        include is added by hand or by release/install.sh."""
        try:
            return self._resolve_included_path(BT_TOOL_OFFSETS_FILENAME)
        except Exception:
            return None

    def _offsets_write_target(self):
        """(path, create_missing) for offset/baseline writes: the dedicated
        bt_tool_offsets.cfg when printer.cfg includes it, otherwise the legacy
        bt_customize.cfg target."""
        path = self._bt_tool_offsets_path()
        if path is not None:
            return path, True
        return self._bt_customize_path(), False

    def _replace_customize_var(self, lines, var_name, new_value_str):
        """Replace the value on the last uncommented `variable_<var_name>:`
        line in `lines` (a list of raw lines, modified in place), preserving
        indentation and any trailing `# comment`. Returns True if a line was
        found and replaced, False otherwise."""
        key_re = re.compile(r'^(\s*variable_%s\s*:\s*)' % re.escape(var_name))
        last_idx = None
        for i, raw in enumerate(lines):
            if raw.lstrip().startswith('#'):
                continue
            if key_re.match(raw):
                last_idx = i
        if last_idx is None:
            return False

        raw = lines[last_idx]
        newline = '\n' if raw.endswith('\n') else ''
        line = raw[:len(raw) - len(newline)] if newline else raw
        m = key_re.match(line)
        prefix = m.group(1)
        rest = line[len(prefix):]
        comment_idx = rest.find('#')
        trailing = rest[comment_idx:] if comment_idx != -1 else ''

        new_line = f"{prefix}{new_value_str}"
        if trailing:
            new_line += f"  {trailing}"
        lines[last_idx] = new_line + newline
        return True

    def _insert_customize_var(self, lines, var_name, value_str):
        """Insert a new `variable_<var_name>: <value_str>` line into the
        [gcode_macro _BT_VARIABLES] section of `lines` (a list of raw lines,
        modified in place), directly after the last existing uncommented
        `variable_*:` line in that section — or, if the section has no
        variable line yet (a freshly created bt_tool_offsets.cfg is exactly
        that), directly after the section header. Returns True on success,
        False if the section itself wasn't found — callers should treat False
        as a no-op, not a partial write."""
        section_re = re.compile(r'^\s*\[gcode_macro _BT_VARIABLES\]\s*$')
        var_re = re.compile(r'^\s*variable_\w+\s*:')
        gcode_re = re.compile(r'^\s*gcode\s*:')
        in_section = False
        section_idx = None
        last_var_idx = None
        for i, raw in enumerate(lines):
            if section_re.match(raw):
                in_section = True
                section_idx = i
                continue
            if not in_section:
                continue
            stripped = raw.lstrip()
            if stripped.startswith('[') or gcode_re.match(raw):
                break
            if var_re.match(raw) and not stripped.startswith('#'):
                last_var_idx = i
        if last_var_idx is None:
            if section_idx is None:
                return False
            last_var_idx = section_idx
        lines.insert(last_var_idx + 1, f"variable_{var_name}: {value_str}\n")
        return True

    def _write_customize_updates(self, updates, insert_missing=False,
                                 path=None, create_missing=False):
        """Rewrite a BBox config file with new values for the given
        {var_name: value_str} entries, replacing the last uncommented
        `variable_<name>:` line for each. If `insert_missing` is True, a
        variable with no existing line gets a new one inserted into the
        [gcode_macro _BT_VARIABLES] section instead of erroring — used for
        per-tool families (e.g. tool_offset_N) where the set of lines that
        should exist grows with tool count, unlike fixed variables like
        x_locs/dock_y which are always expected to already be declared.

        `path` defaults to bt_customize.cfg. If `create_missing` is True a
        missing file is created from BT_TOOL_OFFSETS_HEADER (which carries the
        [gcode_macro _BT_VARIABLES] header the insert path anchors on) rather
        than raising — that is how bt_tool_offsets.cfg comes into existence on
        first save.

        Writes atomically (tmp file + os.replace); no backup copy is kept.
        Raises a plain Exception (caught by the proxy layer and reported to the console)
        on any failure."""
        if path is None:
            path = self._bt_customize_path()

        created = False
        if not os.path.isfile(path):
            if not create_missing:
                raise Exception(f"{os.path.basename(path)} not found at {path}")
            parent = os.path.dirname(path)
            if parent and not os.path.isdir(parent):
                os.makedirs(parent)
            lines = BT_TOOL_OFFSETS_HEADER.splitlines(True)
            created = True
        else:
            with open(path, 'r') as f:
                lines = f.readlines()

        for var_name, value_str in updates.items():
            if self._replace_customize_var(lines, var_name, value_str):
                continue
            if insert_missing and self._insert_customize_var(lines, var_name, value_str):
                continue
            raise Exception(
                f"No uncommented 'variable_{var_name}:' line found in {path}; "
                f"add one manually before calibrating.")

        tmp_path = f"{path}.tmp-{os.getpid()}"
        with open(tmp_path, 'w') as f:
            f.writelines(lines)
        os.replace(tmp_path, path)

    # --- Configurator writer (BT_CONFIG_WRITE) -------------------------------------
    # Calibration writes
    # (_write_customize_updates above) are a separate path and stay as they are.

    def _setup_status_empty(self):
        return {'problems': [], 'facts': {}, 'last_write': None, 'preview': None,
                'rollback': False, 'sensor_bypass': False, 'tools': [], 'heater_test': {},
                'migration': {}, 'z_refine': {}, 'z_paper': {},
                'dock_y_limit': {}}

    def _cfg_dir(self):
        return os.path.dirname(self.printer.get_start_args()['config_file'])

    def _rollback_path(self):
        return os.path.join(self._cfg_dir(), 'bt_config', BT_ROLLBACK_MANIFEST_NAME)

    def _setup_set(self, merge_facts=None, **changes):
        """Change keys of the cached `setup` status, copy-on-write. Never mutate
        self._setup_status or anything inside it in place: Klipper keeps the dict that
        get_status() last returned and sends a subscriber only the fields that differ
        from it, so an in-place change makes the old and new values identical and the
        UI is never told (webhooks.py, QueryStatusHelper._do_query). `merge_facts` is a
        dict of keys to merge into setup['facts'], copied the same way; passing
        facts= replaces it outright."""
        status = dict(getattr(self, '_setup_status', None) or {})
        status.update(changes)
        if merge_facts:
            merged = dict(status.get('facts') or {})
            merged.update(merge_facts)
            status['facts'] = merged
        self._setup_status = status

    def _refresh_setup_status(self):
        """Rebuild the cached `setup` status dict (see get_status). Keeps whatever the
        later parts have filled in; only last_write and rollback are owned here."""
        old = getattr(self, '_setup_status', None) or {}
        status = self._setup_status_empty()
        for key in ('problems', 'facts', 'sensor_bypass', 'tools', 'heater_test', 'migration',
                    'z_refine', 'z_paper', 'dock_y_limit'):
            if key in old:
                status[key] = old[key]
        status['last_write'] = getattr(self, '_last_write', None)
        status['preview'] = getattr(self, '_preview', None)
        try:
            status['rollback'] = os.path.exists(self._rollback_path())
        except Exception:
            status['rollback'] = False
        self._setup_status = status

    def _module_state(self, macro_name):
        """'absent' (not included), 'enabled' or 'disabled' for an optional module's
        variables macro."""
        macro = self.printer.lookup_object('gcode_macro ' + macro_name, None)
        if macro is None:
            return 'absent'
        try:
            return 'disabled' if float(macro.variables.get('enabled', 1)) == 0 else 'enabled'
        except (TypeError, ValueError):
            return 'enabled'

    def _setup_facts(self):
        """What the Setup pages show beside the checklist: things BBox read from the
        loaded config and the file tree. Plain JSON types only."""
        raw = self._raw_config()
        lower = {str(k).lower() for k in raw}
        facts = {}
        try:
            facts['kinematics'] = self._settings_config().get('printer', {}).get('kinematics')
        except Exception:
            facts['kinematics'] = None
        facts['travel'] = {'x': [self.x_min, self.x_max], 'y': [self.y_min, self.y_max]}
        positive = getattr(self, 'y_homes_positive', None)
        facts['y_homing'] = None if positive is None else ('max' if positive else 'min')
        facts['dock_side'] = self._dock_side() or None      # as answered, never guessed
        facts['y_homes_toward_docks'] = bool(self._y_homes_toward_docks())
        # What the dock dialogs show instead of starting.
        try:
            facts['dock_blockers'] = [{'id': i, 'message': m}
                                      for i, m in self._dock_setup_blockers()]
        except Exception:
            logging.exception("[BBox] could not work out the dock setup state")
            facts['dock_blockers'] = []     # the commands still refuse by themselves
        facts['mcus'] = sorted(str(k) for k in raw
                               if str(k) == 'mcu' or str(k).startswith('mcu '))
        facts['probe'] = 'probe' in lower
        facts['extruders'] = len(self.find_extruder_heaters())
        facts['tools'] = len(self.get_var('x_locs', []))
        facts['fans'] = sorted(str(k) for k in raw if str(k).startswith('heater_fan '))
        facts['cooling_set_up'] = self._cooling_set_up(raw)
        try:
            hits = self._find_sections('safe_z_home')
        except Exception:
            hits = []
        facts['safe_z_home'] = {'present': 'safe_z_home' in lower,
                                'file': self._cfg_rel(hits[0][0]) if hits else None}
        facts['homing_override'] = 'homing_override' in lower
        try:
            facts['homing'] = self._homing_facts()
        except Exception:
            facts['homing'] = None
        # Each print macro is judged on its own and found under either spelling; the
        # name is the one Klipper registers (upper case), None when absent.
        facts['print_start_name'] = self._print_macro_name(raw, _BT_PRINT_START_NAMES)
        facts['print_end_name'] = self._print_macro_name(raw, _BT_PRINT_END_NAMES)
        facts['print_start'] = facts['print_start_name'] is not None
        facts['print_end'] = facts['print_end_name'] is not None
        # The macro the user edits (behind BBox's alias, their own), and the names a
        # Klipper-style start macro reads, for the alias dialog's pickers.
        facts['print_start_own'] = self._print_macro_own_name(raw, facts['print_start_name'])
        facts['print_end_own'] = self._print_macro_own_name(raw, facts['print_end_name'])
        # "Remove BBox's lines" is offered from the files, so it shows before the restart too.
        facts['print_end_marks'] = (facts['print_end'] and self._print_macro_has_marks('end'))
        facts['print_start_marks'] = (facts['print_start']
                                      and self._print_macro_has_marks('start'))
        facts['start_print_params'] = self._macro_params_read(raw, _BT_PRINT_START_NAMES[1]) \
            if _BT_PRINT_START_NAMES[1] in self._gcode_macros(raw) else []
        facts['pause_resume'] = self.printer.lookup_object('pause_resume', None) is not None
        # The [Add] buttons on the Checklist need to know which of these are missing.
        facts['missing_sections'] = [
            name for name in ('save_variables', 'virtual_sdcard', 'respond', 'fan',
                              'pause_resume')
            if self.printer.lookup_object(name, None) is None]
        # What the largest prime purge needs, so the Extrusion limits [Fix] can size
        # max_extrude_cross_section. 0 when nothing is over its limit.
        try:
            scan = self._prime_limit_scan()
        except Exception:
            scan = None
        facts['prime_limit_required'] = round(scan[3], 3) if scan else 0
        facts['toolchanger_type'] = self._toolchanger_type()
        facts['tool_detect'] = self.tool_detect_mode()
        facts['tool_detect_switch'] = getattr(self, 'tool_button', None) is not None
        facts['tool_detect_ignored'] = self.tool_detect_ignored()
        facts['prime_tools'] = self._module_state('_BT_PRIME_VARIABLES')
        # What the Toolchanger page compares its presets with. x_locs and dock_y
        # are read-only here: calibration is the only thing that writes them.
        facts['x_locs'] = [float(x) for x in (self.get_var('x_locs', []) or [])]
        try:
            facts['dock_y'] = float(self.get_var('dock_y', BT_XLOCS_PLACEHOLDER))
        except (TypeError, ValueError):
            facts['dock_y'] = None
        facts['defaults'] = self._base_defaults()
        try:
            facts['modules'] = self._module_facts(raw)
        except Exception:
            facts['modules'] = {}
        facts['nozzle_wipe'] = self._module_state('_BT_WIPE_VARIABLES')
        facts['nozzle_probe'] = 'bbox_nozzle_probe' in lower
        try:
            facts['z_mode'] = self.z_mode()
        except Exception:
            facts['z_mode'] = None
        # The Z Switch page. Each is independent: one failing leaves the rest.
        for key, fn in (('z_switch_setting', self._z_switch_setting),
                        ('z_mode_if_on', lambda: self._z_mode_if_on(raw)),
                        ('z_homes_to', self._z_homes_to),
                        ('probe_file', self._probe_file),
                        ('probe_settings', self._probe_settings),
                        ('probe_owned', self._probe_owned),
                        ('z_wizard', lambda: self._z_wizard_facts(raw))):
            try:
                facts[key] = fn()
            except Exception:
                facts[key] = None
        # Fresh every time (never edited in place: Klipper sends only
        # what differs from the previous result).
        try:
            facts['saved_in_includes'] = self._saved_in_includes()
        except Exception:
            logging.exception("[BBox] saved-values scan failed")
            facts['saved_in_includes'] = {}
        try:
            facts['saved_own_text'] = self._saved_shadowed_by_own_text()
        except Exception:
            logging.exception("[BBox] saved-values own-text scan failed")
            facts['saved_own_text'] = {}
        return facts

    @staticmethod
    def _klipper_version_ok(version):
        """True when a Klipper version string such as 'v0.13.0-80-g1a2b3c' is v0.13 or
        newer, False when older, None when it can't be read (a build with no tags)."""
        m = re.match(r'v?(\d+)\.(\d+)', str(version or '').strip())
        if not m:
            return None
        return (int(m.group(1)), int(m.group(2))) >= (0, 13)

    def _bed_mesh_owned(self):
        """True when the [bed_mesh] is one BBox may rewrite (in bt_customize.cfg, outside
        the overrides block, and nowhere else), False when it is the user's own, None
        when there is none. The same rule as _probe_owned."""
        hits = self._find_sections('bed_mesh')
        if not hits:
            return None
        customize = os.path.realpath(self._bt_customize_path())
        for path, start, _ in hits:
            if os.path.realpath(path) != customize:
                return False
            block = _bt_overrides_block(_bt_split_lines(self._cfg_read_text(path)))
            if block is not None and block[0] <= start < block[1]:
                return False
        return True

    def _z_wizard_facts(self, raw):
        """What the Z switch calibration wizard needs: whether it may
        start, the travel and dock numbers the spot is checked against, the loaded Z and
        bed mesh settings, and whether PRINT_START already calls BT_REFINE_Z. Plain JSON
        types; each value is None when it can't be told."""
        def num(value):
            try:
                value = float(value)
            except (TypeError, ValueError):
                return None
            return value if math.isfinite(value) else None

        settings = self._settings_config()
        z = settings.get('stepper_z', {}) or {}
        version = None
        try:
            version = self.printer.get_start_args().get('software_version')
        except Exception:
            pass
        x_locs = [num(x) for x in (self.get_var('x_locs', []) or [])]
        dock_y = num(self.get_var('dock_y', BT_XLOCS_PLACEHOLDER))
        spot = {}
        for axis in ('x', 'y'):
            value = num(self.get_var('z_switch_' + axis, _BT_Z_SWITCH_PLACEHOLDER))
            lo, hi = getattr(self, axis + '_min', None), getattr(self, axis + '_max', None)
            ok = value is not None and lo is not None and hi is not None and lo <= value <= hi
            spot[axis] = value if ok else None
        mesh = settings.get('bed_mesh')
        mesh_out = None
        if isinstance(mesh, dict):
            mesh_out = {}
            for key in ('mesh_min', 'mesh_max', 'probe_count', 'algorithm', 'speed',
                        'horizontal_move_z', 'fade_start', 'fade_end',
                        'zero_reference_position'):
                if key in mesh:
                    value = mesh[key]
                    mesh_out[key] = (list(value) if isinstance(value, (list, tuple))
                                     else value if isinstance(value, (bool, int, float, str))
                                     or value is None else str(value))
        return {
            'klipper_version': str(version) if version else None,
            'klipper_ok': self._klipper_version_ok(version),
            'travel': {'x': [getattr(self, 'x_min', None), getattr(self, 'x_max', None)],
                       'y': [getattr(self, 'y_min', None), getattr(self, 'y_max', None)]},
            'dock_safe_y': num(self.get_var('dock_safe_y', 0)),
            # T0's dock is calibrated: neither x_locs[0] nor dock_y is still the placeholder.
            'dock_t0_set': bool(x_locs and x_locs[0] is not None
                                and x_locs[0] < BT_XLOCS_PLACEHOLDER
                                and dock_y is not None and dock_y < BT_XLOCS_PLACEHOLDER),
            'spot': spot,
            'stepper_z': {'position_min': num(z.get('position_min')),
                          'position_max': num(z.get('position_max')),
                          'position_endstop': num(z.get('position_endstop'))},
            'refine_max_correction': num(self.get_var('z_refine_max_correction', 0.5)),
            'refine_in_print_start': self._start_macro_refines(raw),
            'start_macro': self._print_macro_own_name(
                raw, self._print_macro_name(raw, _BT_PRINT_START_NAMES)),
            'bed_mesh': mesh_out,
            'bed_mesh_owned': self._bed_mesh_owned(),
        }

    def _start_macro_refines(self, raw):
        """True when the printer's start macro (either spelling) reaches BT_REFINE_Z,
        directly or through the macros it calls. False when there is no start macro."""
        start = self._print_macro_name(raw, _BT_PRINT_START_NAMES)
        return bool(start and self._macro_calls_command(raw, start, 'BT_REFINE_Z'))

    def _z_homes_to(self):
        """Where Z homes: 'probe' (the [probe] switch is the endstop), 'max' or 'min'
        (a normal endstop at that end of travel), or None when it can't be told."""
        raw = self._raw_config()
        if _bt_is_probe_pin(raw.get('stepper_z', {}).get('endstop_pin', '')):
            return 'probe'
        z = self._settings_config().get('stepper_z', {}) or {}
        positive = z.get('homing_positive_dir')
        if positive is not None:
            return 'max' if positive else 'min'
        try:
            endstop = float(z['position_endstop'])
            low, high = float(z['position_min']), float(z['position_max'])
        except (KeyError, TypeError, ValueError):
            return None
        return 'max' if endstop > (low + high) / 2.0 else 'min'

    def _read_lines(self, path):
        return _bt_split_lines(self._cfg_read_text(path))

    def _pid_placeholder_tools(self, paths, read):
        """Tool numbers N >= 1 whose [extruderN] in printer.cfg's own text is only a place
        for SAVE_CONFIG to write PID values (every section of it there is a _bt_is_pid_stub)
        while another of `paths` defines [extruderN]. Such a section is not a second
        definition of the tool. `read(path)` gives a file's lines."""
        root = os.path.realpath(self.printer.get_start_args()['config_file'])
        try:
            own = _bt_own_text(read(self.printer.get_start_args()['config_file']))
        except BTConfigError:
            return set()
        stubs = set()
        for name in _bt_section_names(own):
            n = _bt_tool_of_section(name)
            if n and all(_bt_is_pid_stub(own, start, end)
                         for start, end in _bt_section_ranges(own, name)):
                stubs.add(n)
        elsewhere = set()
        for path in paths if stubs else ():
            if os.path.realpath(path) == root:
                continue
            try:
                elsewhere.update(_bt_tool_of_section(name) for name in _bt_section_names(read(path)))
            except BTConfigError:
                continue
        return stubs & elsewhere

    def _pid_overlap(self, section, paths, read):
        """[(option, [path, ...])] for each PID option of `section` that is live both in
        printer.cfg's own text and in another of `paths`: one of the two silently loses."""
        root = self.printer.get_start_args()['config_file']
        try:
            own = _bt_own_text(read(root))
        except BTConfigError:
            return []
        out = []
        for option in ('control',) + _BT_IMPORT_PID_OPTIONS:
            if not _bt_klipper_option_defs(own, section, option, strict=False):
                continue
            hits = []
            for path in paths:
                if os.path.realpath(path) == os.path.realpath(root):
                    continue
                try:
                    if _bt_klipper_option_defs(read(path), section, option, strict=False):
                        hits.append(path)
                except BTConfigError:
                    continue
            if hits:
                out.append((option, hits))
        return out

    def _probe_definitions(self):
        """[(path, start, end)] for every `[probe]` that defines the probe, in read order.
        A section with only `z_offset` (the stub `move_saved_option` writes into
        printer.cfg, including the one the add wizard writes) doesn't count."""
        out = []
        cache = {}
        for path, start, end in self._find_sections('probe'):
            if path not in cache:
                cache[path] = _bt_split_lines(self._cfg_read_text(path))
            if not _bt_is_z_offset_stub(cache[path], start, end):
                out.append((path, start, end))
        return out

    def _probe_file(self):
        """The file (relative to the config folder) that defines [probe], or None."""
        hits = self._probe_definitions()
        return self._cfg_rel(hits[0][0]) if hits else None

    def _probe_settings(self):
        """The loaded [probe] options the Z Switch page shows, as JSON types; None when
        there is no [probe]."""
        sec = self._settings_config().get('probe')
        if sec is None:
            return None
        out = {}
        for key in _BT_PROBE_FACT_OPTIONS:
            if key not in sec:
                continue
            val = sec[key]
            if isinstance(val, (bool, int, float, str)) or val is None:
                out[key] = val
            else:
                out[key] = str(val)
        return out

    def _probe_owned(self):
        """True when every [probe] is in bt_customize.cfg outside the overrides block,
        that is, BBox wrote it (the add wizard) or the user put it there; False when any
        definition is elsewhere; None when there is no [probe]. A z_offset-only stub in
        printer.cfg is not a definition (see _probe_definitions)."""
        hits = self._probe_definitions()
        if not hits:
            return None
        customize = os.path.realpath(self._bt_customize_path())
        for path, start, _ in hits:
            if os.path.realpath(path) != customize:
                return False
            block = _bt_overrides_block(_bt_split_lines(self._cfg_read_text(path)))
            if block is not None and block[0] <= start < block[1]:
                return False
        return True

    def _base_defaults(self):
        """The shipped defaults of the settings the configurator can write, read from the
        bt_base.cfg this printer includes, so "is this still the default?" is answered from
        the file rather than from a copy that could drift. {} if it can't be read."""
        names = {n for (m, n) in _BT_CONFIG_VARS if m == _BT_V}
        try:
            for path in self._walk_includes():
                if os.path.basename(path) == 'bt_base.cfg':
                    return _bt_parse_base_defaults(
                        _bt_split_lines(self._cfg_read_text(path)), names)
        except Exception:
            logging.exception("[BBox] could not read bt_base.cfg defaults")
        return {}

    def _module_facts(self, raw):
        """For each optional module: is its include in the tree, is it loaded (Klipper has
        its section), and can it be enabled (the file exists)."""
        try:
            tree = self._walk_includes()
        except Exception:
            tree = []
        out = {}
        lower = {str(k).lower(): v for k, v in raw.items()}
        for mid, spec in _BT_MODULES.items():
            basename = os.path.basename(spec['file'])
            hits = [self._cfg_rel(p) for p in tree if os.path.basename(p) == basename]
            section, option = spec['loaded']
            sec = lower.get(section.lower())
            loaded = sec is not None and (option is None or option in sec)
            out[mid] = {'included': bool(hits), 'file': hits[0] if hits else None,
                        'loaded': bool(loaded),
                        'available': os.path.isfile(os.path.join(self._cfg_dir(),
                                                                 spec['file']))}
        return out

    def _recompute_setup_checks(self, problems=None):
        """Re-run the checks and cache the result in `setup` (problems and facts).
        Kept apart from _refresh_setup_status, which many callers use just to pick up
        a file or flag change and which must stay cheap. Each half is independent: a
        failure in one leaves the previous value of that half in place."""
        try:
            if problems is None:
                problems = self.check_config()
            self._setup_set(problems=[
                (p if isinstance(p, BTProblem) else BTProblem(p)).as_dict()
                for p in problems])
        except Exception:
            logging.exception("[BBox] setup checklist refresh failed")
        try:
            self._setup_set(facts=self._setup_facts())
        except Exception:
            logging.exception("[BBox] setup facts refresh failed")
        self._refresh_tools_status()
        self._refresh_setup_status()

    def _clear_rollback_manifest(self, eventtime=None):
        """About a minute after klippy:ready: the config that just loaded has been up
        for a healthy minute, so the previous copies are no longer needed. Kept if
        Klipper has shut down, or if a configurator write has happened since ready (that
        write is still waiting for a restart to prove it)."""
        if getattr(self, '_retired', False):
            return
        if getattr(self, '_config_written_since_ready', False):
            return
        if self.printer.is_shutdown():
            return
        try:
            os.remove(self._rollback_path())
        except FileNotFoundError:
            pass
        except OSError:
            logging.exception("[BBox] could not remove the rollback manifest")
            return
        try:
            self._refresh_setup_status()
        except Exception:
            logging.exception("[BBox] setup status refresh failed")

    def _print_active(self):
        ps = self.printer.lookup_object('print_stats', None)
        return ps is not None and getattr(ps, 'state', None) in ('printing', 'paused')

    def _check_writable(self, path):
        """Refuse a file the configurator must not replace: a symlink (os.replace would
        swap the link for a file), anything whose real path leaves the folder holding
        printer.cfg, and bbox_toolchanger/ (updates overwrite it)."""
        cfg_dir = os.path.realpath(self._cfg_dir())
        shown = os.path.relpath(os.path.abspath(path), cfg_dir) \
            if os.path.abspath(path).startswith(cfg_dir) else path
        if os.path.islink(path):
            raise BTConfigError(
                "%s is a symbolic link, which the configurator won't replace. Edit it "
                "by hand instead." % (shown,))
        real = os.path.realpath(path)

        def inside(child, parent):
            try:
                return os.path.commonpath([child, parent]) == parent
            except ValueError:
                return False

        if not inside(real, cfg_dir):
            raise BTConfigError(
                "%s resolves outside the config folder (%s), which the configurator "
                "won't write." % (shown, cfg_dir))
        if inside(real, os.path.join(cfg_dir, 'bbox_toolchanger')):
            raise BTConfigError(
                "%s is part of bbox_toolchanger/, which deploys and updates overwrite."
                % (shown,))
        if os.path.exists(real) and not os.path.isfile(real):
            raise BTConfigError("%s is not a regular file." % (shown,))

    def _cfg_rel(self, path):
        cfg_dir = os.path.realpath(self._cfg_dir())
        return os.path.relpath(os.path.realpath(path), cfg_dir).replace(os.sep, '/')

    def _cfg_rel_link(self, path):
        """The path relative to the config folder as it is written in the config, without
        following a symlink (so a linked file shows under the name the user knows)."""
        return os.path.relpath(os.path.abspath(path),
                               os.path.abspath(self._cfg_dir())).replace(os.sep, '/')

    def _cfg_read_text(self, path):
        try:
            with open(path, 'r', encoding='utf-8', newline='') as f:
                return f.read()
        except FileNotFoundError:
            raise BTConfigError("%s not found at %s" % (os.path.basename(path), path))
        except UnicodeDecodeError:
            raise BTConfigError("%s is not valid UTF-8 text; leaving it alone."
                                % (os.path.basename(path),))

    @staticmethod
    def _cfg_write_text(path, text):
        """Atomic replace (tmp + os.replace). No backup copy: the rollback manifest
        is the configurator's own, deliberate exception to that rule."""
        tmp = '%s.tmp-%d' % (path, os.getpid())
        try:
            with open(tmp, 'w', encoding='utf-8', newline='') as f:
                f.write(text)
            try:
                os.chmod(tmp, stat.S_IMODE(os.stat(path).st_mode))
            except OSError:
                pass
            os.replace(tmp, path)
        except BaseException:
            try:
                os.remove(tmp)
            except OSError:
                pass
            raise

    def _walk_includes(self):
        """Files Klipper reads for this printer, from printer.cfg: [include] lines are
        followed relative to the file that holds them, globs are expanded (sorted, as
        Klipper does), cycles are guarded, and a file is read only up to the
        `#*# <--- SAVE_CONFIG` marker (printer.cfg only: Klipper cuts the main file there and
        reads an included file in full, the marker being a comment line to it). Depth first,
        printer.cfg first. This answers "which files"; for "which definition wins" use
        _walk_includes_ordered()."""
        root = self.printer.get_start_args()['config_file']
        real_root = os.path.realpath(root)
        seen = set()
        order = []

        def visit(path):
            real = os.path.realpath(path)
            if real in seen:
                return
            seen.add(real)
            order.append(os.path.normpath(path))
            try:
                with open(path, 'r', encoding='utf-8', newline='') as f:
                    lines = _bt_split_lines(f.read())
            except (OSError, UnicodeDecodeError):
                return
            base = os.path.dirname(path)
            is_root = real == real_root
            for line in lines:
                if is_root and line.startswith(_BT_SAVE_CONFIG_MARKER):
                    break
                inc = _bt_include_parse(line)
                if not inc or inc[0]:
                    continue
                for p in self._include_matches(base, inc[1]):
                    visit(p)

        visit(root)
        return order

    @staticmethod
    def _include_matches(base, spec):
        """The files one `[include spec]` line in a file in `base` pulls in: a glob is
        expanded and sorted, as Klipper does; only existing files count."""
        target = os.path.join(base, spec)
        matches = sorted(glob.glob(target)) if glob.has_magic(spec) else [target]
        return [p for p in matches if os.path.isfile(p)]

    def _walk_includes_ordered(self, read=None):
        """[(path, start, lines)] in the order Klipper applies the config. Klipper inlines
        an include where its line is: the parent's text above the [include] line, then the
        included file, then the parent's text below it; a later definition of an option
        wins. _walk_includes() has the right files in the wrong order for that, so a reader
        that picks a winner (the last definition of an option) must use this one.

        Each file is cut at its live include lines into pieces; `lines` is one piece,
        `start` the index of its first line in the file (so a piece can be told apart from
        the same file included twice at different places). A file included twice is read
        twice, as Klipper does; only a file that includes itself (a cycle, which Klipper
        refuses to start on) is skipped. printer.cfg's `#*# <--- SAVE_CONFIG` block is left
        out, as in _walk_includes(); an included file is read in full. Paths are normalized
        like _walk_includes()'s; a file that cannot be read adds no piece. `read(path)`
        gives a file's lines in place of the disk (the writer's in-memory edits)."""
        root = self.printer.get_start_args()['config_file']
        real_root = os.path.realpath(root)
        pieces = []
        stack = set()

        def visit(path):
            key = os.path.abspath(path)
            if key in stack:
                return
            try:
                lines = (_bt_split_lines(self._cfg_read_text(path)) if read is None
                         else read(path))
            except (BTConfigError, OSError):
                return
            stack.add(key)
            shown = os.path.normpath(path)
            base = os.path.dirname(path)
            is_root = os.path.realpath(path) == real_root
            start, piece = 0, []
            for i, line in enumerate(lines):
                if is_root and line.startswith(_BT_SAVE_CONFIG_MARKER):
                    break
                inc = _bt_include_parse(line)
                if not inc or inc[0]:
                    piece.append(line)
                    continue
                if piece:
                    pieces.append((shown, start, piece))
                start, piece = i + 1, []
                for p in self._include_matches(base, inc[1]):
                    visit(p)
            if piece:
                pieces.append((shown, start, piece))
            stack.discard(key)

        visit(root)
        return pieces

    def _setup_pieces(self, tools_path):
        """_walk_includes_ordered() for the Setup readers, plus bt_tools.cfg as a last piece
        when it is on disk but nothing includes it yet (so a save shows before the
        include is in place)."""
        pieces = self._walk_includes_ordered()
        if tools_path and os.path.isfile(tools_path):
            tkey = os.path.realpath(tools_path)
            if all(os.path.realpath(p) != tkey for p, _, _ in pieces):
                try:
                    pieces.append((tools_path, 0, _bt_split_lines(
                        self._cfg_read_text(tools_path))))
                except BTConfigError:
                    pass
        return pieces

    def _find_sections(self, name):
        """[(path, start, end)] for every `[name]` in the include tree, in read order.
        A section runs from its header to the line before the next header, minus
        trailing blank and comment lines."""
        found = []
        for path in self._walk_includes():
            try:
                text = self._cfg_read_text(path)
            except BTConfigError:
                continue
            for start, end in _bt_section_ranges(_bt_split_lines(text), name):
                found.append((path, start, end))
        return found

    def _bt_tools_path(self):
        """Where the Setup page keeps per-tool wiring: bt_tools.cfg, next to the
        bt_customize.cfg this printer includes. It may not exist yet."""
        try:
            return os.path.join(os.path.dirname(self._bt_customize_path()), BT_TOOLS_FILE)
        except Exception as e:
            raise BTConfigError(str(e))

    def _bt_customize_path_checked(self):
        try:
            return self._bt_customize_path()
        except Exception as e:
            raise BTConfigError(str(e))

    def _offsets_target_checked(self):
        """(path, create) the importer writes calibration values to: bt_tool_offsets.cfg
        when printer.cfg includes it (created on demand), else bt_customize.cfg, exactly
        where calibration itself writes."""
        try:
            return self._offsets_write_target()
        except Exception as e:
            raise BTConfigError(str(e))

    def _cfg_coerce_dock(self, name, value):
        """x_locs / dock_y for the `dock` op: numbers inside the travel, never the 10000
        placeholder (the docks were not calibrated)."""
        if name == 'x_locs':
            if (not isinstance(value, list) or not 1 <= len(value) <= BT_MAX_TOOLS
                    or not all(_bt_is_number(v) for v in value)):
                raise BTConfigError("x_locs must be a list of 1 to %d numbers." % BT_MAX_TOOLS)
            if any(v >= BT_XLOCS_PLACEHOLDER for v in value):
                raise BTConfigError("x_locs still holds the placeholder: the docks were "
                                    "never calibrated.")
            axis = 'x'
        elif name == 'dock_y':
            if not _bt_is_number(value):
                raise BTConfigError("dock_y must be a number.")
            if value >= BT_XLOCS_PLACEHOLDER:
                raise BTConfigError("dock_y still holds the placeholder: the docks were "
                                    "never calibrated.")
            axis = 'y'
        else:
            raise BTConfigError("%s is not a dock value the importer may write." % (name,))
        lo, hi = getattr(self, axis + '_min', None), getattr(self, axis + '_max', None)
        if lo is not None and hi is not None:
            for v in (value if isinstance(value, list) else [value]):
                if not lo <= v <= hi:
                    raise BTConfigError(
                        "%s: %s is outside the %s travel (%s to %s)."
                        % (name, _bt_fmt_num(v), axis.upper(), _bt_fmt_num(lo),
                           _bt_fmt_num(hi)))
        return list(value) if isinstance(value, list) else value

    def _cfg_check_dock_count(self, op, peek):
        """x_locs must hold one position per tool in the files, as they will be once the
        earlier ops of this request are applied. Silent when no tool is found at all (a
        bare test tree), so only a real mismatch refuses."""
        tools_path = self._bt_tools_path()
        inv = self._cfg_tool_inventory(self._walk_includes(), tools_path, peek)
        if inv and len(inv) != len(op['value']):
            raise BTConfigError(
                "x_locs holds %d dock position(s) but the config has %d tool(s)."
                % (len(op['value']), len(inv)))

    def _cfg_target_path(self, spec, macro, enabling=()):
        """The file a `var` op for `macro` is written to. `enabling` is the module ids an
        earlier `module` op of the same request turns on: their file is not in the include
        tree yet, but a variable of theirs can be written to it in the same transaction."""
        if spec['target'] == 'tools':
            return self._bt_tools_path()
        if spec['target'] == 'prime':
            hits = self._find_sections('gcode_macro %s' % macro)
            if not hits:
                for mid in enabling:
                    if _BT_MODULES[mid].get('vars') == macro:
                        path = os.path.join(self._cfg_dir(), _BT_MODULES[mid]['file'])
                        if os.path.isfile(path):
                            return path
            if not hits:
                raise BTConfigError(
                    "[gcode_macro %s] is not part of this config. Enable the module "
                    "first." % (macro,))
            for path, _, _ in hits:
                if os.path.basename(path) == 'bt_prime_tools.cfg':
                    return path
            return hits[0][0]
        try:
            return self._bt_customize_path()
        except Exception as e:
            raise BTConfigError(str(e))

    def _cfg_decode(self, raw):
        if not raw:
            raise BTConfigError("DATA is required (base64 of a JSON request).")
        try:
            return json.loads(base64.b64decode(raw, validate=True).decode('utf-8'))
        except Exception:
            raise BTConfigError("DATA is not valid base64-encoded JSON.")

    def _cfg_parse_ops(self, payload):
        """Validate every op and resolve its target file. Nothing is touched yet."""
        if not isinstance(payload, dict):
            raise BTConfigError("the request must be a JSON object.")
        ops_in = payload.get('ops')
        if not isinstance(ops_in, list) or not ops_in:
            raise BTConfigError("the request has no ops.")
        parsed = []
        seen = set()
        enabling = []       # module ids an earlier `module` op of this request turns on
        for n, raw in enumerate(ops_in, 1):
            if not isinstance(raw, dict) or not isinstance(raw.get('op'), str):
                raise BTConfigError("op %d is not a valid op." % n)
            kind = raw['op']
            if kind == 'var':
                macro, name = raw.get('macro'), raw.get('name')
                if not isinstance(macro, str) or not isinstance(name, str):
                    raise BTConfigError("op %d: var needs a macro and a name." % n)
                value = _bt_coerce_var(macro, name, raw.get('value'))
                if (macro, name) in seen:
                    raise BTConfigError("%s is set twice in one request." % (name,))
                seen.add((macro, name))
                spec = _BT_CONFIG_VARS[(macro, name)]
                parsed.append({'op': 'var', 'macro': macro, 'name': name, 'value': value,
                               'spec': spec, 'restart': bool(spec.get('restart')),
                               'path': self._cfg_target_path(spec, macro, enabling)})
            elif kind == 'seed_x_locs':
                count = raw.get('count')
                if (isinstance(count, bool) or not isinstance(count, int)
                        or not 1 <= count <= BT_MAX_TOOLS):
                    raise BTConfigError("seed_x_locs: count must be a whole number from "
                                        "1 to %d (got %r)." % (BT_MAX_TOOLS, count))
                if ('_BT_VARIABLES', 'x_locs') in seen:
                    raise BTConfigError("seed_x_locs is used twice in one request.")
                seen.add(('_BT_VARIABLES', 'x_locs'))
                current = self.get_var('x_locs', []) or []
                if any(float(x) != BT_XLOCS_PLACEHOLDER for x in current):
                    raise BTConfigError(
                        "seed_x_locs: x_locs already holds dock positions. It is only "
                        "seeded while empty or all %d placeholders; calibrate the docks "
                        "to change it." % BT_XLOCS_PLACEHOLDER)
                parsed.append({'op': 'seed_x_locs', 'macro': '_BT_VARIABLES',
                               'name': 'x_locs', 'count': count,
                               'value': [BT_XLOCS_PLACEHOLDER] * count, 'restart': True,
                               'path': self._cfg_target_path({'target': 'customize'},
                                                             '_BT_VARIABLES')})
            elif kind in ('dock', 'tool_offsets'):
                # Restore-only ops (BT_IMPORT_SETTINGS): the values calibration writes. One
                # entry per variable, so the apply loop treats each like a `var`.
                values = raw.get('values')
                if not isinstance(values, dict) or not values:
                    raise BTConfigError("op %d: %s needs values (an object of name: value)."
                                        % (n, kind))
                if kind == 'dock':
                    path, create = self._bt_customize_path_checked(), False
                    clean = {k: self._cfg_coerce_dock(k, v) for k, v in values.items()}
                else:
                    path, create = self._offsets_target_checked()
                    clean = {k: _bt_coerce_offset_value(k, v) for k, v in values.items()}
                for k in clean:
                    if ('_BT_VARIABLES', k) in seen:
                        raise BTConfigError("%s is set twice in one request." % (k,))
                    seen.add(('_BT_VARIABLES', k))
                # `make`, not `create`: _cfg_finish_tools reads `create` as "this is the
                # tools file" and would give an offsets file the tools header.
                for name, value in clean.items():
                    parsed.append({'op': kind, 'macro': '_BT_VARIABLES', 'name': name,
                                   'value': value, 'restart': True, 'path': path,
                                   'make': create})
            elif kind in ('section', 'section_delete'):
                if not isinstance(raw.get('name'), str):
                    raise BTConfigError("op %d: %s needs a section name." % (n, kind))
                name, spec = _bt_match_section(raw['name'])
                if ('section', name) in seen:
                    raise BTConfigError("[%s] is changed twice in one request." % (name,))
                seen.add(('section', name))
                options = (_bt_coerce_section_options(name, spec, raw.get('options'))
                           if kind == 'section' else {})
                parsed.append({'op': kind, 'name': name, 'options': options, 'spec': spec,
                               'restart': True, 'create': spec['target'] == 'tools',
                               'path': self._cfg_target_path(spec, None)})
            elif kind == 'remove_probe':
                # Take out the toolhead Z switch BBox added. No arguments: which
                # sections go is decided when it runs, and only for a probe BBox owns.
                if ('remove_probe',) in seen:
                    raise BTConfigError("remove_probe is used twice in one request.")
                seen.add(('remove_probe',))
                parsed.append({'op': 'remove_probe', 'restart': True,
                               'path': self._cfg_target_path({'target': 'customize'}, None),
                               'root': self.printer.get_start_args()['config_file']})
            elif kind == 'comment_section':
                name = _bt_norm_name(raw.get('name')) if isinstance(raw.get('name'), str) else ''
                if not any(rx.fullmatch(name) for rx in _BT_COMMENT_SECTION_RES):
                    raise BTConfigError(
                        "[%s] is not a section the configurator may comment out." % (name,))
                if ('comment_section', name) in seen:
                    raise BTConfigError("[%s] is commented out twice in one request." % (name,))
                seen.add(('comment_section', name))
                parsed.append({'op': kind, 'name': name, 'restart': True, 'path': None})
            elif kind in ('override_option', 'comment_option', 'move_saved_option'):
                section, option = raw.get('section'), raw.get('option')
                if not isinstance(section, str) or not isinstance(option, str):
                    raise BTConfigError("op %d: %s needs a section and an option." % (n, kind))
                section = _bt_norm_name(section)
                pair = (section, option)
                replace = False
                if kind == 'override_option':
                    vkind = _BT_OVERRIDE_OPTIONS.get(pair)
                    if vkind is None:
                        raise BTConfigError(
                            "[%s] %s is not an option the configurator may override."
                            % (section, option))
                    text = _bt_coerce_option_value(vkind, section, option, raw.get('value'))
                    if section == 'stepper_y' and option in _BT_Y_LIMIT_OPTIONS:
                        self._check_y_limit_widens(option, float(text))
                    path = self._cfg_target_path({'target': 'customize'}, None)
                elif kind == 'comment_option':
                    if pair not in _BT_COMMENT_OPTIONS:
                        raise BTConfigError(
                            "[%s] %s is not an option the configurator may comment out."
                            % (section, option))
                    text, path = None, None
                else:
                    spec = _bt_saved_option_spec(section, option)
                    if spec is None:
                        raise BTConfigError(
                            "[%s] %s is not an option the configurator may move into the "
                            "saved values." % (section, option))
                    vkind = spec[0]
                    text = (_bt_coerce_option_value(vkind, section, option, raw['value'])
                            if raw.get('value') is not None else None)
                    path = self.printer.get_start_args()['config_file']
                    replace = raw.get('replace', False)
                    if not isinstance(replace, bool):
                        raise BTConfigError("op %d: replace must be true or false." % (n,))
                if (kind, pair) in seen:
                    raise BTConfigError("[%s] %s is changed twice in one request."
                                        % (section, option))
                seen.add((kind, pair))
                parsed.append({'op': kind, 'section': section, 'option': option,
                               'text': text, 'value': raw.get('value'), 'restart': True,
                               'path': path, 'replace': replace})
            elif kind == 'module':
                mid, enable = raw.get('id'), raw.get('enable')
                if not isinstance(mid, str) or mid not in _BT_MODULES:
                    raise BTConfigError("op %d: module needs an id: %s."
                                        % (n, ', '.join(sorted(_BT_MODULES))))
                if not isinstance(enable, bool):
                    raise BTConfigError("op %d: module %s needs enable: true or false."
                                        % (n, mid))
                if ('module', mid) in seen:
                    raise BTConfigError("module %s is changed twice in one request." % (mid,))
                seen.add(('module', mid))
                if enable:
                    enabling.append(mid)
                parsed.append({'op': 'module', 'id': mid, 'enable': enable, 'restart': True,
                               'path': self._cfg_target_path({'target': 'customize'}, None)})
            elif kind == 'generate':
                gid = raw.get('id')
                if not isinstance(gid, str):
                    raise BTConfigError("op %d: generate needs an id: %s."
                                        % (n, ', '.join(sorted(_BT_GENERATE))))
                if gid in _BT_GENERATE_ON_HOLD:
                    raise BTConfigError(
                        "generate: '%s' isn't available yet." % (gid,))
                if gid not in _BT_GENERATE:
                    raise BTConfigError("op %d: generate needs an id: %s."
                                        % (n, ', '.join(sorted(_BT_GENERATE))))
                if ('generate', gid) in seen:
                    raise BTConfigError("generate %s is used twice in one request." % (gid,))
                seen.add(('generate', gid))
                parsed.append({'op': 'generate', 'id': gid, 'restart': True,
                               'carry': (self._cfg_homing_carry(n, raw)
                                         if gid == 'homing' else None),
                               'lift': (self._cfg_homing_lift(n, raw)
                                        if gid == 'homing' else None),
                               'pair': (self._cfg_print_pair(n, raw)
                                        if gid == 'print_macros' else None),
                               'translations': (self._cfg_alias_translations(n, raw)
                                                if gid == 'print_start_alias' else ()),
                               'path': self._cfg_target_path({'target': 'customize'}, None)})
            elif kind in ('macro_lines', 'macro_lines_remove'):
                if ('macro_lines',) in seen:
                    raise BTConfigError("one print macro change per request.")
                seen.add(('macro_lines',))
                parsed.append(self._cfg_parse_macro_op(n, kind, raw))
            elif kind in ('add_tool', 'edit_tool', 'remove_tool', 'tool_verified',
                          'tool_protection', 'convert_fan', 'sensor_bypass',
                          'migrate_tools'):
                parsed.append(self._cfg_parse_tool_op(n, kind, raw, seen))
            else:
                raise BTConfigError("unknown op %r." % (kind,))
        return parsed

    def _cfg_homing_carry(self, n, raw):
        """The optional home_x / home_y / speed of `generate homing`: the position and speed
        of the [safe_z_home] it replaces, written into the override as fixed numbers. All
        three or none. Numbers only, the position inside the axis travel, the speed above
        0, so a hand-built request can't write anything else into the template."""
        given = [k for k in _BT_HOMING_CARRY_KEYS if k in raw]
        if not given:
            return None
        if len(given) != len(_BT_HOMING_CARRY_KEYS):
            raise BTConfigError(
                "op %d: generate homing: give home_x, home_y and speed together (or none)."
                % (n,))
        carry = {}
        for key in _BT_HOMING_CARRY_KEYS:
            value = raw[key]
            try:
                number = None if isinstance(value, bool) or not isinstance(value, (int, float)) \
                    else float(value)       # a huge JSON integer overflows here
            except OverflowError:
                number = None
            if number is None or not math.isfinite(number):
                raise BTConfigError("op %d: generate homing: %s must be a number (got %s)."
                                    % (n, key, repr(value)[:40]))
            carry[key] = number
        if not (_BT_HOMING_SPEED_MIN <= carry['speed'] <= _BT_HOMING_SPEED_MAX):
            raise BTConfigError(
                "op %d: generate homing: speed must be from %s to %s mm/s (got %s)."
                % (n, _bt_fmt_num(_BT_HOMING_SPEED_MIN), _bt_fmt_num(_BT_HOMING_SPEED_MAX),
                   _bt_fmt_num(carry['speed'])))
        for key, lo, hi in (('home_x', getattr(self, 'x_min', None), getattr(self, 'x_max', None)),
                            ('home_y', getattr(self, 'y_min', None), getattr(self, 'y_max', None))):
            if lo is not None and hi is not None and not (lo <= carry[key] <= hi):
                raise BTConfigError(
                    "op %d: generate homing: %s %s is outside the travel (%s to %s)."
                    % (n, key, _bt_fmt_num(carry[key]), _bt_fmt_num(lo), _bt_fmt_num(hi)))
        return carry

    def _cfg_homing_lift(self, n, raw):
        """The optional lift / lift_speed of `generate homing`: how far BT_SAFE_Z_LIFT
        raises Z before anything homes, in mm, and how fast, in mm/s. Absent or 0 means no
        lift (Klipper's own behavior). Numbers only: the lift from 0 to the Z travel, the
        speed inside the homing-speed bounds, so nothing else can reach the template.
        Returns (lift, speed); with no lift the speed is the default and is not written."""
        lift = self._cfg_homing_number(n, raw, 'lift', 0.0)
        speed = self._cfg_homing_number(n, raw, 'lift_speed', _BT_LIFT_SPEED_DEFAULT)
        travel = self._z_travel()
        if lift < 0 or (travel is not None and lift > travel):
            raise BTConfigError(
                "op %d: generate homing: lift must be a number from 0 to %s mm (got %s)."
                % (n, _bt_fmt_num(travel) if travel is not None else 'the Z travel',
                   _bt_fmt_num(lift)))
        if lift > 0 and travel is None:
            raise BTConfigError(
                "op %d: generate homing: BBox Launchpad can't read the Z travel, so it can't check "
                "the lift." % (n,))
        if lift > 0 and not (_BT_LIFT_SPEED_MIN <= speed <= _BT_LIFT_SPEED_MAX):
            raise BTConfigError(
                "op %d: generate homing: lift_speed must be from %s to %s mm/s (got %s)."
                % (n, _bt_fmt_num(_BT_LIFT_SPEED_MIN), _bt_fmt_num(_BT_LIFT_SPEED_MAX),
                   _bt_fmt_num(speed)))
        return (lift, speed)

    @staticmethod
    def _cfg_homing_number(n, raw, key, default):
        """raw[key] as a finite float, or `default` when absent. A bool, a string or a number
        too big for a float is refused."""
        if key not in raw:
            return default
        value = raw[key]
        try:
            number = None if isinstance(value, bool) or not isinstance(value, (int, float)) \
                else float(value)           # a huge JSON integer overflows here
        except OverflowError:
            number = None
        if number is None or not math.isfinite(number):
            raise BTConfigError("op %d: generate homing: %s must be a number (got %s)."
                                % (n, key, repr(value)[:40]))
        return number

    def _z_travel(self):
        """The loaded [stepper_z] travel (position_max minus position_min) in mm, or None
        when it can't be read."""
        try:
            z = self._settings_config().get('stepper_z') or {}
            low, high = float(z.get('position_min', 0.0)), float(z['position_max'])
        except Exception:
            return None
        return high - low if math.isfinite(high - low) and high > low else None

    def _cfg_parse_tool_op(self, n, kind, raw, seen):
        """The hotend tool and sensor bypass ops. Shape and values are checked here; which tool
        numbers are free
        or managed depends on the files, so that is checked when the op runs."""
        if kind == 'sensor_bypass':
            if not isinstance(raw.get('enable'), bool):
                raise BTConfigError("op %d: sensor_bypass needs enable: true or false." % n)
            if ('sensor_bypass',) in seen:
                raise BTConfigError("sensor_bypass is used twice in one request.")
            seen.add(('sensor_bypass',))
            return {'op': kind, 'enable': raw['enable'], 'restart': True,
                    'path': self._cfg_target_path({'target': 'customize'}, None)}
        tools_path = self._bt_tools_path()
        base = {'op': kind, 'restart': True, 'path': tools_path, 'create': True}
        if kind == 'migrate_tools':
            if (kind,) in seen:
                raise BTConfigError("migrate_tools is used twice in one request.")
            seen.add((kind,))
            return base
        if kind == 'convert_fan':
            name = _bt_norm_name(raw['section']) if isinstance(raw.get('section'), str) else ''
            if not _BT_COMMENT_SECTION_RES[1].fullmatch(name):
                raise BTConfigError(
                    "op %d: convert_fan needs a [heater_fan <name>] that is not a bt_* "
                    "fan (got %r)." % (n, name))
            if (kind, name) in seen:
                raise BTConfigError("[%s] is converted twice in one request." % (name,))
            seen.add((kind, name))
            base['name'] = name
            # With tool: that tool's own fan (bt_tool_fan_N); without: the shared
            # bt_hotend_fan.
            tool = raw.get('tool')
            if tool is not None and (isinstance(tool, bool) or not isinstance(tool, int)
                                     or not 0 <= tool < BT_MAX_TOOLS):
                raise BTConfigError(
                    "op %d: convert_fan: tool must be a tool number from 0 to %d (got %s)."
                    % (n, BT_MAX_TOOLS - 1, repr(tool)[:40]))
            base['tool'] = tool
            # With dock: true, the shared fan for the docks (bt_dock_fan).
            dock = raw.get('dock', False)
            if not isinstance(dock, bool):
                raise BTConfigError("op %d: convert_fan: dock must be true or false (got %s)."
                                    % (n, repr(dock)[:40]))
            if dock and tool is not None:
                raise BTConfigError("op %d: convert_fan: give dock or a tool number, not both."
                                    % (n,))
            base['dock'] = dock
            return base
        if kind == 'add_tool':
            for key in ('heater_pin', 'sensor_pin'):
                value = raw.get(key)
                if not isinstance(value, str) or not _BT_PIN_RE.fullmatch(value):
                    raise BTConfigError("op %d: add_tool %s: %r is not a valid pin."
                                        % (n, key, value))
            base.update(self._cfg_tool_pin_options(n, kind, raw, require_all=True))
            return base
        tool = raw.get('tool')
        if isinstance(tool, bool) or not isinstance(tool, int):
            raise BTConfigError("op %d: %s needs a tool number." % (n, kind))
        if tool == 0 and kind != 'edit_tool':
            raise BTConfigError("op %d: T0 is the plain [extruder] section, which you "
                                "configure yourself; %s only handles T1 and up." % (n, kind))
        if not 0 <= tool < BT_MAX_TOOLS:
            raise BTConfigError("op %d: %s: tool must be from 1 to %d (got %r)."
                                % (n, kind, BT_MAX_TOOLS - 1, tool))
        if (kind, tool) in seen:
            raise BTConfigError("T%d is changed twice in one request." % (tool,))
        seen.add((kind, tool))
        base['tool'] = tool
        if tool == 0:
            # T0's wiring is overridden from bt_customize.cfg (see _cfg_t0_op); it never
            # goes into bt_tools.cfg, so this op doesn't create that file.
            base['path'] = self._cfg_target_path({'target': 'customize'}, None)
            del base['create']
        if kind == 'edit_tool':
            base.update(self._cfg_tool_pin_options(n, kind, raw, require_all=False))
            if not any(k in base for k in ('heater_pin', 'sensor_pin', 'sensor_type')):
                raise BTConfigError("op %d: edit_tool has nothing to change." % (n,))
        if kind == 'tool_protection':
            for key in raw:
                if key not in ('op', 'tool', 'protected'):
                    raise BTConfigError("op %d: tool_protection: %s is not an option it "
                                        "takes." % (n, key))
            if not isinstance(raw.get('protected'), bool):
                raise BTConfigError("op %d: tool_protection needs protected: true (sensor "
                                    "protection on) or false (off)." % (n,))
            base['protected'] = raw['protected']
        return base

    @staticmethod
    def _cfg_tool_pin_options(n, kind, raw, require_all):
        """heater_pin / sensor_pin / sensor_type of an add_tool or edit_tool, validated.
        Nothing else is ever written to a tool, so an option such as pid_kp or control
        in the request is refused."""
        allowed = ('op', 'tool', 'heater_pin', 'sensor_pin', 'sensor_type')
        for key in raw:
            if key not in allowed:
                raise BTConfigError("op %d: %s: %s is not an option the configurator may "
                                    "write for a tool." % (n, kind, key))
        out = {}
        for key in ('heater_pin', 'sensor_pin'):
            if key in raw and not require_all:
                value = raw[key]
                if not isinstance(value, str) or not _BT_PIN_RE.fullmatch(value):
                    raise BTConfigError("op %d: %s %s: %r is not a valid pin."
                                        % (n, kind, key, value))
            if key in raw:
                out[key] = raw[key]
        if raw.get('sensor_type') is not None:
            value = raw['sensor_type']
            if isinstance(value, str):
                value = value.strip(' \t')
            if not isinstance(value, str) or not _BT_SENSOR_TYPE_RE.fullmatch(value):
                raise BTConfigError("op %d: %s sensor_type: %r is not a valid sensor type."
                                    % (n, kind, value))
            out['sensor_type'] = value
        return out

    def _cfg_check_cross_fields(self, ops):
        """Rules that span settings, checked against the merged state (live values
        overlaid with this request) so they see the final result. Only rules whose
        inputs are in the request run, so an unrelated save is never blocked by an
        oddity already in the config."""
        batch = {o['name']: o['value'] for o in ops
                 if o['op'] == 'var' and o['macro'] == '_BT_VARIABLES'}
        if not batch:
            return
        merged = dict(self.var_macro.variables)
        merged.update(batch)
        retract = float(merged.get('retract_during_dock', 0) or 0)
        delta = float(merged.get('unretract_during_dock_delta', 0) or 0)
        kind = str(merged.get('toolchanger_type', '') or '').lower()
        if ('retract_during_dock' in batch or 'toolchanger_type' in batch) \
                and kind == 'yudx' and retract > BT_MAX_YUDX_RETRACT:
            raise BTConfigError(
                "retract_during_dock: %s is above the limit of %d mm for YUDX."
                % (retract, BT_MAX_YUDX_RETRACT))
        if ('retract_during_dock' in batch or 'unretract_during_dock_delta' in batch) \
                and retract > 0 and delta >= retract:
            raise BTConfigError(
                "unretract_during_dock_delta: %s must be less than retract_during_dock "
                "(%s)." % (delta, retract))

    def _cfg_check_z_spot(self, ops):
        """The Z switch spot, checked against the merged state: the spot
        and probe offsets in this request over the loaded ones. The spot is a bed coordinate
        and must be inside the bed travel. The toolhead has to be at spot minus the probe
        offset to reach it, so that position must also be inside the travel and, for Y, on
        the bed side of the dock entrance (dock_y + dock_safe_y: the sign of dock_safe_y
        points from the bays out to the entrance), or the head would be asked to go into a
        bay. Runs only when the request carries the spot or an offset, and an axis whose
        loaded spot isn't set (outside the travel, the 10000 placeholder) is skipped when
        only an offset changes, so saving an offset is never blocked by a spot not chosen yet."""
        batch = {o['name']: o['value'] for o in ops
                 if o['op'] == 'var' and o['macro'] == '_BT_VARIABLES'
                 and o['name'] in ('z_switch_x', 'z_switch_y')}
        offs = {}
        for o in ops:
            if o['op'] == 'section' and o['name'] == 'probe':
                for key in ('x_offset', 'y_offset'):
                    if key in o['options']:
                        offs[key] = float(o['options'][key])
            elif (o['op'] == 'override_option' and o['section'] == 'probe'
                  and o['option'] in ('x_offset', 'y_offset')):
                offs[o['option']] = float(o['value'])
        if not batch and not offs:
            return
        try:
            live_probe = self._settings_config().get('probe', {}) or {}
        except Exception:
            live_probe = {}
        for axis in ('x', 'y'):
            lo, hi = getattr(self, axis + '_min', None), getattr(self, axis + '_max', None)
            key, off_key = 'z_switch_' + axis, axis + '_offset'
            if lo is None or hi is None or (key not in batch and off_key not in offs):
                continue
            try:
                spot = float(batch[key]) if key in batch else \
                    float(self.get_var(key, _BT_Z_SWITCH_PLACEHOLDER))
            except (TypeError, ValueError):
                continue
            if key not in batch and not lo <= spot <= hi:
                continue
            if not lo <= spot <= hi:
                raise BTConfigError(
                    "%s: %s is outside the %s travel (%s to %s)."
                    % (key, _bt_fmt_num(spot), axis.upper(), _bt_fmt_num(lo), _bt_fmt_num(hi)))
            try:
                offset = offs[off_key] if off_key in offs else \
                    float(live_probe.get(off_key, 0.0) or 0.0)
            except (TypeError, ValueError):
                offset = 0.0
            head = spot - offset
            if not lo <= head <= hi:
                raise BTConfigError(
                    "%s: with %s %s the toolhead would have to be at %s %s to put the switch "
                    "over %s, outside its travel (%s to %s). Pick a spot the switch can reach."
                    % (key, off_key, _bt_fmt_num(offset), axis.upper(), _bt_fmt_num(head),
                       _bt_fmt_num(spot), _bt_fmt_num(lo), _bt_fmt_num(hi)))
            if axis != 'y':
                continue
            try:
                dock_y = float(self.get_var('dock_y', BT_XLOCS_PLACEHOLDER))
                safe_y = float(self.get_var('dock_safe_y', 0) or 0)
            except (TypeError, ValueError):
                continue
            if dock_y >= BT_XLOCS_PLACEHOLDER or safe_y == 0:
                continue                # docks not set up yet: nothing to be in front of
            line = dock_y + safe_y
            if (safe_y > 0 and head < line) or (safe_y < 0 and head > line):
                raise BTConfigError(
                    "%s: the toolhead would have to be at Y %s to put the switch over %s, "
                    "past the dock entrance line (Y %s). Pick a spot the switch can reach "
                    "without going into the bays."
                    % (key, _bt_fmt_num(head), _bt_fmt_num(spot), _bt_fmt_num(line)))

    def _cfg_check_override_fields(self, ops):
        """Klipper refuses a config whose min_extrude_temp is below min_temp. Checked
        against the merged state: the values in this request over the loaded ones."""
        want = {(o['section'], o['option']): o['value'] for o in ops
                if o['op'] == 'override_option' and o['section'] == 'extruder'}
        new_min = want.get(('extruder', 'min_temp'))
        new_ext = want.get(('extruder', 'min_extrude_temp'))
        if new_min is None and new_ext is None:
            return
        try:
            live = self._settings_config().get('extruder', {})
        except Exception:
            live = {}
        min_temp = new_min if new_min is not None else live.get('min_temp')
        ext_temp = new_ext if new_ext is not None else live.get('min_extrude_temp')
        if min_temp is None or ext_temp is None:
            return
        if float(ext_temp) < float(min_temp):
            raise BTConfigError(
                "[extruder] min_extrude_temp (%s) can't be below min_temp (%s): Klipper "
                "would refuse to start. Set min_temp too." % (
                    _bt_fmt_num(ext_temp), _bt_fmt_num(min_temp)))

    def _cfg_other_file_hits(self, name, target):
        """Files other than `target` that define [name], as repo-relative paths. For
        [probe], a z_offset-only stub (what `move_saved_option` leaves in printer.cfg)
        isn't a definition, so BBox can still edit the probe it added."""
        tkey = os.path.realpath(target)
        out = []
        hits = (self._probe_definitions() if ' '.join(name.split()) == 'probe'
                else self._find_sections(name))
        for path, _, _ in hits:
            if os.path.realpath(path) != tkey and self._cfg_rel(path) not in out:
                out.append(self._cfg_rel(path))
        return out

    def _cfg_file_op(self, op, peek, edit):
        """Run one section op or user-file op on the in-memory lines (`peek` reads,
        `edit` is the write-checked version; see _cfg_apply). Returns the list of
        `changed` entries, empty when the files already held this."""
        kind = op['op']
        tree = self._walk_includes()
        out = []

        def entry(**kw):
            base = {'op': kind, 'restart': True}
            base.update(kw)
            return base

        def prefix_defs(section, option, skip_for=None, only_not=None, faithful=False,
                        details=None):
            """Turn off every uncommented definition of [section] option in the include
            tree. Returns the relative paths that changed (as written in the config, so a
            linked file keeps its link name). `faithful` finds them as Klipper's parser does
            (any case, indented; see _bt_klipper_option_defs); `details`, a list, is given
            {'file', 'line', 'text'} for every line turned off."""
            hit = []
            for path in tree:
                if only_not is not None and os.path.realpath(path) == only_not:
                    continue
                lines = peek(path)
                skip = None
                if skip_for is not None and os.path.realpath(path) == skip_for[0]:
                    skip = skip_for[1]
                if faithful:
                    defs = [i for i in _bt_klipper_option_defs(lines, section, option)
                            if skip is None or not skip[0] <= i < skip[1]]
                else:
                    defs = _bt_option_defs(lines, section, option, skip)
                if not defs:
                    continue
                shown = self._cfg_rel_link(path)
                lines = edit(path)
                for i in defs:
                    if details is not None:
                        details.append({'file': shown, 'line': i + 1,
                                        'text': lines[i].rstrip('\r\n')})
                    lines[i] = BT_OFF_PREFIX + lines[i]
                hit.append(shown)
            return hit

        if kind in ('section', 'section_delete'):
            name, spec, target = op['name'], op['spec'], op['path']
            if not spec.get('merge_ok'):
                elsewhere = self._cfg_other_file_hits(name, target)
                if elsewhere:
                    raise BTConfigError(
                        "[%s] is already defined in %s, which the configurator won't "
                        "change here. Edit it there, or remove it first, so it isn't "
                        "defined twice." % (name, ', '.join(elsewhere)))
            lines = edit(target)
            before = ''.join(lines)
            rel = self._cfg_rel(target)
            whole = {o for o, k in (spec.get('options') or {}).items()
                     if k in _BT_WHOLE_NUMBER_KINDS}
            try:
                if kind == 'section_delete':
                    _bt_delete_sections(lines, name)
                elif _bt_section_ranges(lines, name):
                    _bt_set_section_options(lines, name, op['options'], whole)
                elif _bt_uncomment_template(lines, name):
                    _bt_set_section_options(lines, name, op['options'], whole)
                else:
                    _bt_append_section(lines, name, op['options'])
            except BTConfigError as e:
                raise BTConfigError("%s: %s" % (rel, e))
            if ''.join(lines) != before:
                shown = ', '.join('%s = %s' % kv for kv in op['options'].items())
                out.append(entry(section=name, option=None, name='[%s]' % (name,),
                                 value=dict(op['options']), file=rel,
                                 shown=('removed' if kind == 'section_delete'
                                        else (shown or 'added'))))
            return out

        if kind == 'remove_probe':
            return self._cfg_remove_probe_op(op, peek, edit, entry)

        if kind == 'edit_tool' and op['tool'] == 0:
            return self._cfg_t0_op(op, tree, peek, edit, entry, prefix_defs)

        if kind in ('add_tool', 'edit_tool', 'remove_tool', 'tool_verified',
                    'tool_protection'):
            return self._cfg_tool_op(op, tree, peek, edit, entry)

        if kind == 'convert_fan':
            return self._cfg_convert_fan_op(op, tree, peek, edit, entry)

        if kind == 'sensor_bypass':
            return self._cfg_bypass_op(op, edit, entry)

        if kind == 'migrate_tools':
            return self._cfg_migrate_op(op, tree, peek, edit, entry)

        if kind == 'module':
            return self._cfg_module_op(op, tree, peek, edit, entry)

        if kind == 'generate':
            return self._cfg_generate_op(op, tree, peek, edit, entry)

        if kind in ('macro_lines', 'macro_lines_remove'):
            return self._cfg_macro_op(op, peek, edit, entry)

        if kind == 'comment_section':
            name = op['name']
            files_hit = []
            for path in tree:
                if _bt_section_ranges(peek(path), name):
                    _bt_comment_section(edit(path), name)
                    files_hit.append(self._cfg_rel(path))
            if files_hit:
                out.append(entry(section=name, option=None, name='[%s]' % (name,),
                                 value='commented out', shown='commented out',
                                 file=', '.join(files_hit)))
            return out

        section, option = op['section'], op['option']
        label = '[%s] %s' % (section, option)

        if kind == 'comment_option':
            files_hit = prefix_defs(section, option)
            if files_hit:
                out.append(entry(section=section, option=option, name=label,
                                 value='commented out', shown='commented out',
                                 file=', '.join(files_hit)))
            return out

        if kind == 'override_option':
            target = op['path']
            tkey = os.path.realpath(target)
            try:
                block = _bt_overrides_block(peek(target))
            except BTConfigError as e:
                raise BTConfigError("%s: %s" % (self._cfg_rel(target), e))
            if not any(_bt_section_ranges(peek(p), section) for p in tree):
                raise BTConfigError(
                    "[%s] isn't defined in this config, so there is nothing to override."
                    % (section,))
            files_hit = prefix_defs(section, option,
                                    skip_for=(tkey, block) if block else None)
            lines = edit(target)
            try:
                set_it = _bt_set_override(lines, section, option, op['text'])
            except BTConfigError as e:
                raise BTConfigError("%s: %s" % (self._cfg_rel(target), e))
            if set_it and self._cfg_rel(target) not in files_hit:
                files_hit.insert(0, self._cfg_rel(target))
            if files_hit:
                out.append(entry(section=section, option=option, name=label,
                                 value=op['value'], shown=op['text'],
                                 file=self._cfg_rel(target), also=files_hit))
            return out

        # move_saved_option. Options are matched as Klipper reads them (any case, indented),
        # the Z options too. `replace`
        # (the importer's) makes the given value the live one: it overwrites a different value
        # in printer.cfg's own text and moves the value although the SAVE_CONFIG block holds one.
        root = op['path']
        rkey = os.path.realpath(root)
        lines = edit(root)
        vkind, placeholder = _bt_saved_option_spec(section, option)
        replace = bool(op.get('replace'))
        if _bt_saved_block_has(lines, section, option, fold=True) and not replace:
            return out
        text = op['text']
        if text is None:
            try:
                current = self._settings_config().get(section, {}).get(option)
                text = (None if current is None else
                        _bt_coerce_option_value(vkind, section, option, current))
            except Exception:
                text = None             # not a usable running value: carry nothing over
            if text is None and placeholder is not None:
                text = _bt_fmt_num(placeholder)
            if text is None:
                raise BTConfigError(
                    "%s has no value to carry over. Give one." % (label,))
        # Order matters when the include and printer.cfg disagree about a multi-line value: any
        # refusal comes before an edit is kept (the whole request is all or nothing anyway).
        include_won = self._include_definition_wins(section, option, rkey)
        commented = []
        files_hit = prefix_defs(section, option, only_not=rkey, faithful=True,
                                details=commented)
        # When an include's definition WINS on load (an own line above the include loses to
        # it), the moved value must become the live one, or turning the include's line off
        # would silently change the running value to the own line's. So an own line holding
        # another value is rewritten then, `replace` or not. An own line that already wins is
        # left alone.
        added = _bt_insert_above_marker(lines, section, option, text, faithful=True,
                                        replace=replace or include_won)
        if added:
            files_hit.insert(0, self._cfg_rel_link(root))
        if files_hit:
            out.append(entry(section=section, option=option, name=label,
                             value=text, shown=text, file=self._cfg_rel_link(root),
                             also=files_hit, commented=commented,
                             stub=({'file': self._cfg_rel_link(root),
                                    'text': '%s: %s' % (option, text)} if added else None)))
        return out

    def _cfg_remove_probe_op(self, op, peek, edit, entry):
        """remove_probe: take out the toolhead Z switch the add wizard wrote, that is, the
        `[probe]` in bt_customize.cfg and the z_offset-only stub in printer.cfg. Refused
        unless BBox owns the probe (see _probe_owned), so a user's own wiring is never
        deleted; refused while Z homes on the switch (the bed would have no endstop, the
        same reason "stop using" is refused). A `[probe]` saved in printer.cfg's SAVE_CONFIG
        block (the z_offset from calibrating) is removed too: Klipper merges that block into
        the loaded config, so it would otherwise load a [probe] with no pin and stop."""
        owned = self._probe_owned()
        if owned is None:
            raise BTConfigError("remove_probe: there is no [probe] to remove.")
        if not owned:
            raise BTConfigError(
                "remove_probe: the [probe] isn't one BBox Launchpad added (it is in %s, or has an "
                "override in bt_customize.cfg), so BBox Launchpad won't remove it. Edit it there."
                % (self._probe_file(),))
        if self._z_homes_to() == 'probe':
            raise BTConfigError(
                "remove_probe: [stepper_z] homes on the [probe] switch, so removing it would "
                "leave Z with no endstop. Move Z homing back to a max endstop first.")
        target, root = op['path'], op['root']
        files = []
        lines = edit(target)
        before = ''.join(lines)
        _bt_delete_sections(lines, 'probe')
        if ''.join(lines) != before:
            # The add wizard appends the section after a blank line; don't leave that
            # behind, or every add and remove would add one more at the end of the file.
            while len(lines) > 1 and lines[-1].strip() == '':
                lines.pop()
            files.append(self._cfg_rel(target))
        lines = edit(root)
        before = ''.join(lines)
        _bt_delete_stub_sections(lines, 'probe')
        _bt_delete_saved_section(lines, 'probe')
        if ''.join(lines) != before and self._cfg_rel(root) not in files:
            files.append(self._cfg_rel(root))
        if not files:
            return []
        return [entry(section='probe', option=None, name='[probe]', value='removed',
                      shown='removed', file=', '.join(files))]

    def _cfg_module_op(self, op, tree, peek, edit, entry):
        """module: turn an optional module's include line on or off in bt_customize.cfg.
        Enabling when any file in the include tree already pulls the module in writes
        nothing. The include is never added for a file that doesn't exist (a missing
        plain include stops Klipper)."""
        mid, spec = op['id'], _BT_MODULES[op['id']]
        basename = os.path.basename(spec['file'])
        target = op['path']
        in_tree = [p for p in tree if os.path.basename(p) == basename]
        rel = self._cfg_rel(target)
        shown = {'id': mid, 'loaded': list(spec['loaded'])}
        if not op['enable']:
            if not in_tree:
                return []
            lines = edit(target)
            if not _bt_disable_module(lines, basename):
                holders = []
                for p in tree:
                    try:
                        held = _bt_include_lines(peek(p), basename)
                    except BTConfigError:
                        continue
                    if any(state == 'on' for _, state in held):
                        holders.append(self._cfg_rel(p))
                raise BTConfigError(
                    "module %s is included from %s, not from %s, so the configurator won't "
                    "turn it off here. Remove that include by hand."
                    % (mid, ', '.join(holders) or 'another file', rel))
            return [entry(name='module %s' % mid, value='off', shown='turned off',
                          file=rel, module=shown)]
        if in_tree:
            return []
        module_path = os.path.join(self._cfg_dir(), spec['file'])
        if not os.path.isfile(module_path):
            raise BTConfigError(
                "module %s: %s doesn't exist, and including a missing file stops Klipper. "
                "%s" % (mid, spec['file'],
                        "It is seeded once by the installer: run its Update to get it."
                        if spec.get('user_owned') else
                        "Update BBox Launchpad so the file is installed."))
        include_text = os.path.relpath(module_path, os.path.dirname(target)).replace(os.sep, '/')
        lines = edit(target)
        try:
            changed = _bt_enable_module(lines, include_text, basename, spec['vars'])
        except BTConfigError as e:
            raise BTConfigError("%s: %s" % (rel, e))
        if not changed:
            return []
        return [entry(name='module %s' % mid, value='on', shown='[include %s]' % include_text,
                      file=rel, module=shown)]

    @staticmethod
    def _cfg_print_pair(n, raw):
        """The pair of names a `generate print_macros` op asks for."""
        pair = raw.get('pair', _BT_PRINT_PAIR_DEFAULT)
        if not isinstance(pair, str) or pair not in _BT_PRINT_PAIRS:
            raise BTConfigError("op %d: generate print_macros: pair must be %s."
                                % (n, ' or '.join(sorted(_BT_PRINT_PAIRS))))
        return pair

    @staticmethod
    def _cfg_alias_translations(n, raw):
        """((sent, wanted), ...) for a `generate print_start_alias` op. A blank target, or
        the name the slicer already sends, means pass through only."""
        out = []
        for key, sent in _BT_ALIAS_FIELDS:
            wanted = raw.get(key)
            if wanted is None or wanted == '' or wanted == sent:
                continue
            others = [s for _, s in _BT_ALIAS_FIELDS if s != sent]
            if (not isinstance(wanted, str) or not _BT_PARAM_NAME_RE.fullmatch(wanted)
                    or wanted in _BT_ALIAS_RESERVED or wanted in others):
                raise BTConfigError(
                    "op %d: generate print_start_alias: %s must be an upper-case parameter "
                    "name that BBox Launchpad's slicer line doesn't already use for something else, "
                    "or blank." % (n, key))
            if wanted in [w for _, w in out]:
                raise BTConfigError(
                    "op %d: generate print_start_alias: extruder_to and bed_to can't be "
                    "the same name." % (n,))
            out.append((sent, wanted))
        return tuple(out)

    def _cfg_section_files(self, name, tree, peek):
        """The files of `tree` with a live [name], any case."""
        files = []
        for path in tree:
            try:
                lines = peek(path)
            except BTConfigError:
                continue
            if _bt_has_section_ci(lines, name):
                files.append(path)
        return files

    def _cfg_generate_op(self, op, tree, peek, edit, entry):
        """generate: append a fixed, marked template to bt_customize.cfg. Refused when any
        section it would write exists anywhere in the include tree (including edits made
        earlier in the same request). An alias is also refused when the macro it forwards
        to isn't defined, or calls the alias back."""
        gid = op['id']
        spec = _BT_GENERATE[gid]
        for name in spec.get('conflicts', spec['sections']):
            found = self._cfg_section_files(name, tree, peek)
            if found:
                raise BTConfigError(
                    "[%s] is already defined in %s, so BBox Launchpad won't generate it. Merge "
                    "the template by hand instead." % (name, self._cfg_rel(found[0])))
        text = note = None
        sections = list(spec['sections'])
        detail = ''
        if gid == 'homing':
            self._cfg_homing_lift_check()
            lift, lift_speed = op.get('lift') or (0.0, _BT_LIFT_SPEED_DEFAULT)
            text = _bt_homing_text(op.get('carry'), lift, lift_speed)
            if op.get('carry'):
                detail = ' (Z homes after moving to X %s, Y %s)' % (
                    _bt_fmt_num(op['carry']['home_x']), _bt_fmt_num(op['carry']['home_y']))
            if lift > 0:
                detail += ' (lifts Z by %s mm before homing)' % (_bt_fmt_num(lift),)
        elif gid == 'print_macros':
            pair = op['pair']
            text = _bt_print_macros_text(pair)
            sections = ['gcode_macro %s' % n for n in _BT_PRINT_PAIRS[pair]]
            if pair != _BT_PRINT_PAIR_DEFAULT:
                note = ', '.join(_BT_PRINT_PAIRS[pair])
        elif 'target' in spec:
            target = spec['target']
            alias = sections[0].split()[-1]
            if not self._cfg_section_files('gcode_macro %s' % target, tree, peek):
                raise BTConfigError(
                    "There is no [gcode_macro %s] for a %s alias to call." % (target, alias))
            try:
                raw = self._raw_config()
            except Exception:
                logging.exception("[BBox] could not read the loaded config for an alias")
                raw = {}
            chain, macros = self._macro_chain(
                raw, target, lambda line, _text, name: self._line_invokes(line, name))
            if any(self._line_invokes(line, alias)
                   for name in chain for gcode in macros.get(name, ())
                   for line in self._code_lines(gcode)):
                raise BTConfigError(
                    "%s calls %s (directly or through a helper), so an alias would call "
                    "itself. BBox Launchpad won't add it." % (target, alias))
            text = _bt_alias_text(alias, target, op['translations'])
            detail = ': forwards to %s' % target
            if op['translations']:
                detail += ' (%s)' % ', '.join('%s also as %s' % t for t in op['translations'])
        target_path = op['path']
        lines = edit(target_path)
        _bt_append_generated(lines, gid, text, note)
        shown = ' and '.join('[%s]' % n for n in sections) + ' added' + detail
        return [entry(name='generated %s' % gid, value='added', shown=shown,
                      file=self._cfg_rel(target_path), sections=sections)]

    def _cfg_homing_lift_check(self):
        """Refuse `generate homing` while the LOADED [safe_z_home] moves from the previous
        position (move_to_previous). Commenting that section out in the same request is how
        the replace form gets past the "already defined" refusal, and a generated override
        has no such move, so dropping the section would lose it. Its z_hop is not a
        reason: the override can lift through BT_SAFE_Z_LIFT, and the lift written
        is the user's to edit. The loaded settings are read, not the files, so a hand-built
        request can't claim otherwise."""
        try:
            loaded = self._settings_config().get('safe_z_home')
        except Exception:
            loaded = None
        if not loaded:
            return
        if loaded.get('move_to_previous'):
            raise BTConfigError(
                "generate homing: the loaded [safe_z_home] moves back to the previous "
                "position (move_to_previous), and the generated override has no such move "
                "to carry over, so BBox Launchpad won't replace it. Merge the snippet into your "
                "homing by hand instead.")

    # --- Lines in the user's own print macro ----------------------------------------

    @staticmethod
    def _cfg_parse_macro_op(n, kind, raw):
        """`macro_lines` {which, digest, items: [{id, at}]} and `macro_lines_remove`
        {which, digest}. Ids and positions only: the text written is always BBox's own."""
        which = raw.get('which')
        if not isinstance(which, str) or which not in _BT_MACRO_LINE_ITEMS:
            raise BTConfigError("op %d: %s needs which: %s."
                                % (n, kind, ' or '.join(sorted(_BT_MACRO_LINE_ITEMS))))
        allowed = {'op', 'which', 'digest'}
        if kind == 'macro_lines':
            allowed.add('items')
        extra = sorted(set(raw) - allowed)
        if extra:
            raise BTConfigError("op %d: %s doesn't take %s." % (n, kind, ', '.join(extra)))
        digest = raw.get('digest')
        if digest is not None and not isinstance(digest, str):
            raise BTConfigError("op %d: digest must be text." % (n,))
        items = raw.get('items', [])
        if not isinstance(items, list):
            raise BTConfigError("op %d: items must be a list." % (n,))
        clean, ids = [], set()
        for item in items:
            if (not isinstance(item, dict) or set(item) != {'id', 'at'}
                    or not isinstance(item['id'], str)
                    or not _bt_macro_item_ok(which, item['id'])
                    or isinstance(item['at'], bool) or not isinstance(item['at'], int)):
                raise BTConfigError("op %d: each item is {id, at}, with an id this macro "
                                    "can be offered and a line position." % (n,))
            if item['id'] in ids:
                raise BTConfigError("op %d: %s is listed twice." % (n, item['id']))
            ids.add(item['id'])
            clean.append((item['id'], item['at']))
        if clean and not digest:
            raise BTConfigError("op %d: adding lines needs the digest of the preview." % (n,))
        return {'op': kind, 'which': which, 'digest': digest, 'items': clean,
                'restart': True, 'path': None}

    def _cfg_find_macro(self, which, peek):
        """The macro the user owns for `which`: {'name', 'alias', 'path', 'start', 'end',
        'lines'}. Refused unless exactly one definition of it is in the config files."""
        raw = self._raw_config()
        called = self._print_macro_name(raw, _BT_MACRO_NAMES[which])
        if called is None:
            raise BTConfigError("there is no %s macro to add lines to."
                                % ' or '.join(_BT_MACRO_NAMES[which]))
        own = self._print_macro_own_name(raw, called)
        root = os.path.realpath(self.printer.get_start_args()['config_file'])
        found, seen = [], set()
        for path, _, _ in self._walk_includes_ordered(read=peek):
            key = os.path.realpath(path)
            if key in seen:
                continue
            seen.add(key)
            lines = peek(path)
            for i, line in enumerate(lines):
                if key == root and line.startswith(_BT_SAVE_CONFIG_MARKER):
                    break
                m = _BT_HEADER_RE.match(line)
                parts = m.group(1).split() if m else []
                if len(parts) == 2 and parts[0] == 'gcode_macro' and parts[1].upper() == own:
                    found.append((path, i, lines))
        if not found:
            raise BTConfigError("[gcode_macro %s] isn't in the config files." % own)
        if len(found) > 1:
            raise BTConfigError(
                "[gcode_macro %s] is defined more than once (%s), so BBox Launchpad won't edit it."
                % (own, ', '.join('%s line %d' % (self._cfg_rel_link(p), i + 1)
                                  for p, i, _ in found)))
        path, start, lines = found[0]
        self._check_writable(path)
        end = _bt_macro_extent(lines, start)
        return {'name': own, 'alias': called if called != own else None, 'called': called,
                'path': path, 'start': start, 'end': end, 'lines': lines[start:end]}

    def _print_macro_has_marks(self, which):
        """True when the user's `which` print macro holds lines BBox added, i.e. there is
        something for "Remove BBox's lines" to do. False when BBox couldn't edit it anyway."""
        try:
            macro = self._cfg_find_macro(
                which, lambda path: _bt_split_lines(self._cfg_read_text(path)))
        except BTConfigError:
            return False
        except Exception:
            logging.exception("[BBox] could not read the %s print macro", which)
            return False
        return bool(_bt_macro_marks(macro['lines'])[0])

    @staticmethod
    def _cfg_macro_gcode(section):
        """The template Klipper would compile from a macro's lines."""
        values = [v for _, opt, v in _bt_klipper_options(section) if opt == 'gcode']
        return values[-1] if values else ''

    def _cfg_compile_macro(self, section, name):
        """Compile (never run) the edited template with the environment Klipper compiles
        macros with. Syntax errors only: Klipper would not start on one."""
        env = getattr(self.printer.lookup_object('gcode_macro', None), 'env', None)
        if env is None:
            raise BTConfigError("the edited %s can't be checked, so nothing was changed."
                                % name)
        try:
            env.from_string(self._cfg_macro_gcode(section))
        except Exception as e:
            raise BTConfigError("the edited %s would not load (%s), so nothing was changed."
                                % (name, e))

    def _cfg_macro_raw(self, name, section):
        """The loaded config with `name`'s text as it is in the file (a save before the
        restart counts), its helpers as loaded."""
        raw = dict(self._raw_config())
        for key in list(raw):
            parts = str(key).split()
            if len(parts) == 2 and parts[0] == 'gcode_macro' and parts[1].upper() == name:
                del raw[key]
        raw['gcode_macro %s' % name] = {'gcode': self._cfg_macro_gcode(section)}
        return raw

    def _cfg_macro_calls(self, name, section, command):
        """_macro_calls_command over _cfg_macro_raw."""
        return self._macro_calls_command(self._cfg_macro_raw(name, section), name, command)

    def _cfg_start_proposals(self, macro, layout, commands):
        """(proposals, left_alone) for the start macro: each warning that still applies,
        judged on the file's own text, with the line BBox would write and where; and what
        BBox leaves alone, with the reason. A proposal is {id, at, command, text} (+ for a
        replacement: replace, old, new), `at` None when there is no clear place."""
        name, section = macro['name'], macro['lines']
        raw = self._cfg_macro_raw(name, section)
        needed = {p.id for p in self._print_macro_call_problems(raw, macro['called'], None)}
        file_line = lambda i: macro['start'] + i + 1
        positions = _bt_start_positions(layout, commands)
        proposals, left_alone = [], []
        has_t = [i for i in sorted(commands) if re.fullmatch(r'T\d*', commands[i][0] if commands[i] else '')]
        for pid, command in _BT_MACRO_LINE_ITEMS['start'].items():
            if pid not in needed:
                continue
            if pid == 'print_start_tool' and has_t:
                left_alone.append({'id': pid, 'reason': (
                    "%s already has a T line (line %d), so BBox Launchpad adds none. To pick up the "
                    "print's first tool, make it %s." % (name, file_line(has_t[0]), command))})
                continue
            at = positions[pid]
            proposals.append({'id': pid, 'at': at, 'command': command,
                              'text': _bt_added_line(section, layout,
                                                     layout['first'] if at is None else at,
                                                     command)})
        heats = {i: _bt_heat_line(text) for i, text in layout['code'].items()}
        live = any(kind in ('plain', 'mixed') for kind in heats.values())
        for i, kind in sorted(heats.items()):
            if kind is None or (kind == 'has_t' and not live):
                continue
            shown = layout['code'][i]
            if kind == 'plain' and i == layout['gcode_at']:
                left_alone.append({'id': 'print_start_heat_tool:%d' % i, 'reason': (
                    "%s (line %d) is on the gcode: line itself, which BBox Launchpad doesn't edit."
                    % (shown, file_line(i)))})
            elif kind == 'plain':
                new = _bt_with_tool(section[i].rstrip('\r\n'))
                proposals.append({
                    'id': 'print_start_heat_tool:%d' % i, 'at': i, 'replace': True,
                    'old': section[i].rstrip('\r\n'),
                    'new': new[:-len(_BT_ADDED_MARK)].rstrip(), 'text': new,
                    'command': _bt_klipper_cut(new).strip()})
            else:
                why = {'mixed': "it is mixed with {% %} tags or runs on to the next line",
                       'has_t': "it already has a T",
                       'heater': "SET_HEATER_TEMPERATURE names its heater, so it has no T"}[kind]
                left_alone.append({'id': 'print_start_heat_tool:%d' % i, 'reason': (
                    "%s (line %d) is left as it is: %s." % (shown, file_line(i), why))})
        if 'print_start_heat_tool' in needed:
            for helper in self._cfg_heating_helpers(raw, macro['called']):
                left_alone.append({'id': 'print_start_heat_tool:%s' % helper, 'reason': (
                    "%s, which %s calls, heats a hotend without a T. BBox Launchpad edits only %s: "
                    "give it a T by hand." % (helper, name, name))})
        return proposals, left_alone

    def _cfg_heating_helpers(self, raw, start):
        """The macros `start` calls (BBox's own and the heating macros excluded) that heat a
        hotend with an M104/M109 lacking a T."""
        order, macros = self._macro_chain(raw, start)
        out = []
        for helper in order[1:]:
            if helper.startswith(('BT_', '_BT_')) or helper in ('M104', 'M109'):
                continue
            lines = [line for gcode in macros.get(helper, ())
                     for line in self._uncommented_lines(gcode, upper=False)]
            if any(_bt_heat_line(line.strip()) in ('plain', 'mixed') for line in lines):
                out.append(helper)
        return out

    def _cfg_macro_op(self, op, peek, edit, entry):
        """macro_lines / macro_lines_remove. Leaves what the preview shows in op['report']."""
        macro = self._cfg_find_macro(op['which'], peek)
        name, section = macro['name'], macro['lines']
        digest = hashlib.sha256(''.join(
            [self._cfg_rel_link(macro['path']), '\n'] + section).encode('utf-8')).hexdigest()
        shown = [line.rstrip('\r\n') for line in section]
        op['report'] = report = {
            'which': op['which'], 'name': name, 'alias': macro['alias'],
            'file': self._cfg_rel_link(macro['path']), 'line': macro['start'] + 1,
            'digest': digest, 'lines': shown}
        if op['digest'] is not None and op['digest'] != digest:
            raise BTConfigError("%s changed since the preview. Look at it again." % name)
        if op['op'] == 'macro_lines_remove':
            return self._cfg_macro_remove(op, macro, edit, entry, report)

        layout = _bt_macro_layout(section)
        if layout is None:
            raise BTConfigError("[gcode_macro %s] has no gcode option." % name)
        commands = {i: next(iter(self._code_lines(text)), '').split()
                    for i, text in layout['code'].items()}
        report['positions'] = {'first': layout['first'], 'last': layout['last'],
                               'blocked': sorted(layout['blocked']),
                               'in_block': sorted(layout['in_block'])}
        if op['which'] == 'start':
            found, left_alone = self._cfg_start_proposals(macro, layout, commands)
            proposals = {p['id']: p for p in found}
        else:
            proposals, left_alone = {}, []
            for pid, command in _BT_MACRO_LINE_ITEMS[op['which']].items():
                if self._cfg_macro_calls(name, section, command):
                    left_alone.append({'id': pid, 'reason': '%s already calls %s.'
                                                            % (name, command)})
                    continue
                at = _bt_end_position(layout, commands)
                proposals[pid] = {
                    'id': pid, 'at': at, 'command': command,
                    'text': _bt_added_line(section, layout,
                                           layout['first'] if at is None else at, command)}
        report['proposals'] = list(proposals.values())
        report['left_alone'] = left_alone
        if not op['items']:
            return []

        added = []
        for pid, at in op['items']:
            if pid not in proposals:
                raise BTConfigError("%s isn't offered for %s." % (pid, name))
            if proposals[pid].get('replace'):
                # a line is given its T where it stands
                if at != proposals[pid]['at']:
                    raise BTConfigError("%s can only be changed where it is." % pid)
                added.append({'id': pid, 'at': at, 'in_block': False, 'replace': True,
                              'old': proposals[pid]['old'], 'text': proposals[pid]['text']})
                continue
            if not layout['first'] <= at <= layout['last'] or at in layout['blocked']:
                raise BTConfigError("a line can't go at position %d of %s." % (at, name))
            added.append({'id': pid, 'at': at, 'in_block': at in layout['in_block'],
                          'text': _bt_added_line(section, layout, at,
                                                 proposals[pid]['command'])})
        report['added'] = added
        lines = edit(macro['path'])
        eol = _bt_eol(lines)
        # Several lines at one position keep the order they were asked in, and a replacement
        # follows the line it turned off.
        inserts = []
        for order, item in enumerate(added):
            if item.get('replace'):
                lines[macro['start'] + item['at']] = BT_OFF_PREFIX + lines[macro['start'] + item['at']]
                inserts.append((item['at'] + 1, 0, order, item['text']))
            else:
                inserts.append((item['at'], 1, order, item['text']))
        for at, _, _, text in sorted(inserts, reverse=True):
            _bt_insert_line(lines, macro['start'] + at, text, eol)
        self._cfg_compile_macro(lines[macro['start']:macro['end'] + len(added)], name)
        what = ', '.join(('a T on ' + proposals[a['id']]['old'].strip()) if a.get('replace')
                         else proposals[a['id']]['command']
                         + (' (inside a block)' if a['in_block'] else '') for a in added)
        return [entry(name='%s lines' % name, value='added', shown='added %s' % what,
                      file=self._cfg_rel_link(macro['path']),
                      section='gcode_macro %s' % name,
                      commands=[proposals[a['id']]['command'] for a in added])]

    def _cfg_macro_remove(self, op, macro, edit, entry, report):
        """The undo: take BBox's lines out of the macro and turn the originals back on."""
        name, section = macro['name'], macro['lines']
        remove, restore, kept_off = _bt_macro_marks(section)

        def item(i, text):
            return {'at': i, 'text': text.rstrip('\r\n')}

        report['remove'] = [item(i, section[i]) for i in remove]
        report['restore'] = [item(i, section[i][len(BT_OFF_PREFIX):]) for i in restore]
        report['kept_off'] = [item(i, section[i]) for i in kept_off]
        if not remove and not restore:
            return []
        if not op['dry_run'] and op['digest'] is None:
            raise BTConfigError("removing lines needs the digest of the preview.")
        lines = edit(macro['path'])
        for i in restore:
            at = macro['start'] + i
            lines[at] = lines[at][len(BT_OFF_PREFIX):]
        for i in reversed(remove):
            _bt_delete_line(lines, macro['start'] + i)
        self._cfg_compile_macro(lines[macro['start']:macro['end'] - len(remove)], name)
        return [entry(name='%s lines' % name, value='removed',
                      shown='removed %d, restored %d' % (len(remove), len(restore)),
                      file=self._cfg_rel_link(macro['path']),
                      section='gcode_macro %s' % name)]

    # --- Hotend tools, sensor bypass, migration -------------------------------------

    def _cfg_tool_inventory(self, tree, tools_path, peek):
        """{tool number: [file, ...]} for every live [extruder] / [extruderN] in the
        include tree plus bt_tools.cfg (which may not be on disk yet, or may hold edits
        made earlier in this request)."""
        inv = {}
        tkey = os.path.realpath(tools_path)
        paths = list(tree)
        if all(os.path.realpath(p) != tkey for p in paths):
            paths.append(tools_path)
        for path in paths:
            try:
                lines = peek(path)
            except BTConfigError:
                continue
            for name in _bt_section_names(lines):
                n = _bt_tool_of_section(name)
                if n is not None:
                    inv.setdefault(n, []).append(path)
        root = os.path.realpath(self.printer.get_start_args()['config_file'])
        for n in self._pid_placeholder_tools(paths, peek):
            inv[n] = [p for p in inv[n] if os.path.realpath(p) != root]
        return inv

    def _cfg_extruder_value(self, option, peek):
        """(value, path) of the definition of [extruder] `option` Klipper would use, over the
        in-memory lines of this request, or (None, None)."""
        value = where = None
        for path, _, lines in self._walk_includes_ordered(read=peek):
            for i in _bt_klipper_option_defs(lines, 'extruder', option, strict=False):
                m = _BT_OPTCRE.match(_bt_klipper_cut(lines[i].rstrip('\r\n')).strip())
                value, where = m.group('value').strip(), path
        return value, where

    def _cfg_t0_op(self, op, tree, peek, edit, entry, prefix_defs):
        """edit_tool on T0: heater_pin / sensor_pin / sensor_type of the user's own
        [extruder]. Every live definition of a changed option is turned off and the new line
        goes in the overrides block of bt_customize.cfg; nothing else in [extruder] is
        touched. A value the files already give is left alone. _cfg_finish_t0 then adds the
        sensor bypass."""
        if not any(_bt_section_ranges(peek(p), 'extruder') for p in tree):
            raise BTConfigError("T0 isn't defined: there is no [extruder].")
        changes = {k: op[k] for k in _BT_T0_WIRING
                   if k in op
                   and not _bt_wiring_same(k, self._cfg_extruder_value(k, peek)[0], op[k])}
        if not changes:
            return []
        target = op['path']
        tkey, rel = os.path.realpath(target), self._cfg_rel(target)
        try:
            block = _bt_overrides_block(peek(target))
        except BTConfigError as e:
            raise BTConfigError("%s: %s" % (rel, e))
        files_hit = [rel]
        for option, value in changes.items():
            # Found as Klipper reads options: a differently cased or indented line left
            # live would win over the override.
            hit = prefix_defs('extruder', option, faithful=True,
                              skip_for=(tkey, block) if block else None)
            files_hit += [f for f in hit if f not in files_hit]
            # Turning lines off moves no line, but the block may not exist before the
            # first option.
            lines = edit(target)
            try:
                _bt_set_override(lines, 'extruder', option, value)
                block = _bt_overrides_block(lines)
            except BTConfigError as e:
                raise BTConfigError("%s: %s" % (rel, e))
        for option, value in changes.items():
            loaded, where = self._cfg_extruder_value(option, peek)
            if loaded != value:
                raise BTConfigError(
                    "T0: BBox Launchpad couldn't make the new %s take effect: Klipper would still read "
                    "%s from %s. Check the [extruder] lines in that file."
                    % (option, loaded, self._cfg_rel(where) if where else 'the config'))
        op['t0_changed'] = changes
        return [entry(tool=0, section='extruder', option=None, name='T0',
                      value=dict(changes), file=rel, also=files_hit,
                      shown=', '.join('%s = %s' % kv for kv in changes.items())
                            + ' (override; the old lines are turned off)')]

    def _cfg_options_view(self, read):
        """{(section, option): value} of the config as Klipper would merge it, over `read`'s
        lines. bt_tools.cfg counts even before anything includes it, or while it is only in
        memory (a first tool being added)."""
        pieces = self._walk_includes_ordered(read=read)
        try:
            tools_path = self._bt_tools_path()
        except BTConfigError:
            tools_path = None
        if tools_path and all(os.path.realpath(p) != os.path.realpath(tools_path)
                              for p, _, _ in pieces):
            try:
                pieces.append((tools_path, 0, read(tools_path)))
            except (BTConfigError, OSError):
                pass
        view = {}
        for _, _, lines in pieces:
            for section, option, value in _bt_klipper_options(lines):
                view[(section, option)] = value
        return view

    def _cfg_check_pins(self, ops, before, peek):
        """Refuse a request whose result Klipper would not start on for a pin: a pin it
        newly uses twice, or a new T0 pin on a board the config doesn't define."""
        after = self._cfg_options_view(peek)
        sections = {section for section, _ in after}
        for op in ops:
            for option, value in sorted((op.get('t0_changed') or {}).items()):
                if option.endswith('_pin') and not _bt_chip_defined(value, sections):
                    chip = _bt_pin_key(value).split(':', 1)[0]
                    raise BTPinConflict(
                        "[extruder] %s: %s is on '%s', which this config doesn't define, so "
                        "Klipper wouldn't start. Add it first (a second board: Add MCU)."
                        % (option, value, chip), ['extruder'])
        clash = _bt_pin_clash(self._cfg_options_view(before), after)
        if clash:
            section, option, pin, other, other_option = clash
            raise BTPinConflict(
                "[%s] %s: pin %s is also used by [%s] %s, and Klipper won't start with one "
                "pin used twice." % (section, option, pin, other, other_option),
                [section, other])

    def _t0_unloaded(self, read=None):
        """The T0 wiring options whose value in the files differs from what Klipper has
        loaded: saved, but not restarted with, so not checked on hardware either. Empty
        when the loaded settings can't be read."""
        try:
            loaded = self._settings_config().get('extruder') or {}
        except Exception:
            return []
        view = self._cfg_options_view(
            read or (lambda path: _bt_split_lines(self._cfg_read_text(path))))
        out = []
        for option in _BT_T0_WIRING:
            wanted = view.get(('extruder', option))
            running = loaded.get(option)
            if wanted is not None and running is not None \
                    and not _bt_wiring_same(option, wanted, str(running)):
                out.append(option)
        return out

    def _cfg_check_t0_pending(self, ops, before, peek):
        """While T0's new wiring is saved but not loaded, nothing may turn sensor
        protection back on: Klipper would come up with it on a sensor nobody has checked.
        Covers turning the bypass off and any other write that cancels it (a min_temp
        override comments the block's own line out). A request that changes T0 itself is
        _cfg_finish_t0's."""
        if any(o.get('t0_changed') for o in ops):
            return
        if self._cfg_bypass_wins(before)[0] and not self._cfg_bypass_wins(peek)[0] \
                and self._t0_unloaded(before):
            raise BTConfigError(
                "T0's wiring was changed and Klipper hasn't restarted with it yet, so its "
                "sensor hasn't been checked, and this would turn sensor protection back on. "
                "Restart, run T0's heater test, then try again.")

    def _cfg_t0_followers(self, view):
        """The tools that take their sensor_type from [extruder] (BBox's inheritance), in
        the merged config `view`. Numbering stops at the first gap, as Klipper's does."""
        excluded = view.get(('bbox_toolchanger', 'extruder_inherit_exclude'), '')
        if 'sensor_type' in [x.strip().lower() for x in re.split(r'[,\n]', excluded)]:
            return []
        sections = {section for section, _ in view}
        out, n = [], 1
        while 'extruder%d' % n in sections:
            if ('extruder%d' % n, 'sensor_type') not in view:
                out.append(n)
            n += 1
        return out

    def _forget_heater_result(self, tool):
        """Drop this session's heater test result of a tool whose wiring just changed: it
        says nothing about the new one."""
        status = self._setup_status.get('heater_test') or {}
        results = dict(status.get('results') or {})
        if results.pop(str(tool), None) is not None:
            self._setup_set(heater_test=dict(status, results=results))

    def _cfg_bypass_wins(self, peek):
        """(True when the [extruder] min_temp Klipper would use turns sensor protection off,
        the file of that definition)."""
        value, where = self._cfg_extruder_value('min_temp', peek)
        try:
            return float(value) < BT_BYPASS_LOW_TEMP, where
        except (TypeError, ValueError):
            return False, where

    def _cfg_finish_t0(self, ops, peek, edit, changed):
        """After every op: a request that changed T0's wiring turns the sensor bypass on in
        the same write, because Klipper shuts down on a sensor that isn't wired yet. Run
        last, so nothing else in the request can cancel it unnoticed."""
        op = next((o for o in ops if o.get('t0_changed')), None)
        if op is None:
            return
        if any(o['op'] == 'sensor_bypass' and not o['enable'] for o in ops):
            raise BTConfigError(
                "T0's wiring can't be changed in the same request that turns the sensor "
                "bypass off: the new sensor may not be connected. Save the pin change, "
                "restart, run T0's heater test, then turn the bypass off.")
        target = op['path']
        rel = self._cfg_rel(target)
        lines = edit(target)
        try:
            added = _bt_bypass_on(lines)
            moved = False
            if not self._cfg_bypass_wins(peek)[0]:
                # A min_temp read after the block cancels it: put the block last.
                _bt_bypass_off(lines)
                _bt_bypass_on(lines)
                moved = True
        except BTConfigError as e:
            raise BTConfigError("%s: %s" % (rel, e))
        wins, where = self._cfg_bypass_wins(peek)
        if not wins:
            raise BTConfigError(
                "T0 was not changed: [extruder] min_temp in %s is read after %s, so the sensor "
                "bypass would have no effect and Klipper could shut down on T0's new sensor. "
                "Move that line (or its [extruder] section) above the BBox Launchpad include lines, "
                "then try again." % (self._cfg_rel(where) if where else 'a later file', rel))
        if 'sensor_type' in op['t0_changed']:
            followers = self._cfg_t0_followers(self._cfg_options_view(peek))
            for c in changed:
                if c['op'] == 'edit_tool' and c.get('tool') == 0 and followers:
                    c['followers'] = followers
                    c['shown'] += '. ' + _bt_followers_warning(followers)
        if added:
            shown = ('on: min_temp -273 on [extruder]. Sensor protection is turned off for '
                     'T0 and every tool without its own min_temp, and prints are refused '
                     'until it is on again')
        elif moved:
            shown = ('already on: the block moves to the end of the file, so that a later '
                     'min_temp can\'t cancel it')
        else:
            return
        changed[:] = [c for c in changed if c['op'] != 'sensor_bypass']
        changed.append({'op': 'sensor_bypass', 'name': 'sensor bypass', 'value': 'on',
                        'shown': shown, 'file': rel, 'restart': True})

    def _cfg_tool_op(self, op, tree, peek, edit, entry):
        """add_tool / edit_tool / remove_tool / tool_verified / tool_protection, always
        inside bt_tools.cfg. A tool defined anywhere else is read-only until migrated."""
        kind, tools_path = op['op'], op['path']
        tkey = os.path.realpath(tools_path)
        rel = self._cfg_rel(tools_path)
        inv = self._cfg_tool_inventory(tree, tools_path, peek)

        def managed(n):
            return all(os.path.realpath(p) == tkey for p in inv.get(n, []))

        def elsewhere(n):
            return ', '.join(sorted({self._cfg_rel(p) for p in inv.get(n, [])
                                     if os.path.realpath(p) != tkey}))

        if kind == 'add_tool':
            numbered = sorted(n for n in inv if n >= 1)
            if numbered != list(range(1, len(numbered) + 1)):
                missing = [n for n in range(1, numbered[-1] + 1) if n not in numbered]
                raise BTConfigError(
                    "the tool numbering has a gap ([extruder%d] is missing). Klipper stops "
                    "at the first gap, so a new tool would be ignored. Fix the numbering "
                    "first." % (missing[0],))
            n = len(numbered) + 1
            if n >= BT_MAX_TOOLS:
                raise BTConfigError("BBox Launchpad supports at most %d tools; there are already %d."
                                    % (BT_MAX_TOOLS, n))
            lines = edit(tools_path)
            _bt_append_tool(lines, n, op['heater_pin'], op['sensor_pin'],
                            op.get('sensor_type'))
            return [entry(tool=n, section='extruder%d' % n, option=None, name='T%d' % n,
                          value='added', file=rel,
                          shown='[extruder%d] added (heater %s, sensor %s)'
                                % (n, op['heater_pin'], op['sensor_pin']))]

        n = op['tool']
        header = 'extruder%d' % n
        if n not in inv:
            raise BTConfigError("T%d isn't defined: there is no [%s]." % (n, header))
        if not managed(n):
            if kind == 'tool_verified':
                return []           # nothing of ours to clear on a tool defined elsewhere
            raise BTConfigError(
                "T%d ([%s]) is defined in %s, not in bt_config/%s, so the configurator "
                "treats it as read-only. Move it first (Hotend Tools, Move tools), or "
                "edit it there." % (n, header, elsewhere(n), BT_TOOLS_FILE))

        if kind == 'edit_tool':
            lines = edit(tools_path)
            before = ''.join(lines)
            opts = {k: op[k] for k in ('heater_pin', 'sensor_pin', 'sensor_type') if k in op}
            try:
                if _bt_set_section_options(lines, header, opts):
                    _bt_tool_mark_on(lines, header)
            except BTConfigError as e:
                raise BTConfigError("%s: %s" % (rel, e))
            if ''.join(lines) == before:
                return []
            return [entry(tool=n, section=header, option=None, name='T%d' % n,
                          value=dict(opts), file=rel,
                          shown=', '.join('%s = %s' % kv for kv in opts.items())
                                + ' (not tested again yet)')]

        if kind == 'tool_protection':
            lines = edit(tools_path)
            try:
                if not op['protected']:
                    if not _bt_tool_mark_on(lines, header):
                        return []
                    return [entry(tool=n, section=header, option=None, name='T%d' % n,
                                  value='protection_off', file=rel,
                                  shown='sensor protection turned off (temporary '
                                        'min_temp -273 line added)')]
                if not _bt_tool_mark_off(lines, header):
                    return []
            except BTConfigError as e:
                raise BTConfigError("%s: %s" % (rel, e))
            note = self._tool_protection_check(n, lines)
            return [entry(tool=n, section=header, option=None, name='T%d' % n,
                          value='protection_on', file=rel,
                          shown='sensor protection turned on (temporary min_temp line '
                                'removed)' + note)]

        if kind == 'tool_verified':
            lines = edit(tools_path)
            if not _bt_tool_mark_off(lines, header):
                return []
            return [entry(tool=n, section=header, option=None, name='T%d' % n,
                          value='verified', file=rel,
                          shown='temporary min_temp line removed')]

        # remove_tool
        if n != max(inv):
            raise BTConfigError(
                "only the highest-numbered tool (T%d) can be removed, so the numbering "
                "stays unbroken." % (max(inv),))
        names = [header, 'multi_pin extruder%d_heaters' % n,
                 'heater_fan bt_tool_fan_%d' % n, 'verify_heater extruder%d' % n]
        for name in names[1:]:
            for path in tree:
                if os.path.realpath(path) != tkey and _bt_section_ranges(peek(path), name):
                    raise BTConfigError(
                        "[%s] belongs to T%d but is defined in %s, which the configurator "
                        "won't change here. Remove it there first, or move the tools."
                        % (name, n, self._cfg_rel(path)))
        lines = edit(tools_path)
        removed = [name for name in names if _bt_delete_sections(lines, name)]
        shown = 'removed ' + ', '.join('[%s]' % r for r in removed)
        # printer.cfg's PID placeholder and the tool's saved values go too: a saved
        # [extruderN] left behind would load as a tool with nothing but PID, and stop Klipper.
        root = self.printer.get_start_args()['config_file']
        also = []
        probe = list(peek(root))
        stubs = _bt_delete_pid_stubs(probe, header)
        saved = _bt_delete_saved_section(probe, header)
        extra = {}
        if stubs + saved:
            lines = edit(root)
            _bt_delete_pid_stubs(lines, header)
            _bt_delete_saved_section(lines, header)
            also.append(self._cfg_rel(root))
            shown += ', and its PID values in %s' % also[0]
        if saved:
            # the running Klipper still holds the section, and SAVE_CONFIG would write it back
            extra['saved_removed'] = True
            shown += '. Restart before any SAVE_CONFIG'
        return [entry(tool=n, section=header, option=None, name='T%d' % n,
                      value='removed', file=rel, also=also, shown=shown, **extra)]

    def _tool_protection_check(self, n, lines):
        """Turning sensor protection on for T<n>: `lines` is bt_tools.cfg with the temporary
        min_temp line already taken out. Refuses (BTConfigError) unless the heater's live
        reading is inside the limits Klipper will apply once the line is gone, because with
        a disconnected sensor Klipper stops at the next start. Returns a note for the result
        text ('' when there is nothing to add)."""
        header = 'extruder%d' % n
        label = 'T%d' % n
        try:
            heater = self.printer.lookup_object('heaters').lookup_heater(header)
        except Exception:
            raise BTConfigError(
                "%s: Klipper has not loaded [%s] yet, so its sensor can't be read. Restart "
                "Klipper first, then try again." % (label, header))
        try:
            reading = float(heater.get_temp(self.printer.get_reactor().monotonic())[0])
        except Exception as e:
            raise BTConfigError("%s: the sensor reading failed (%s), so protection can't "
                                "be checked. Try again." % (label, e))
        if not math.isfinite(reading):
            raise BTConfigError("%s: the sensor reading (%s) is not a number, so protection "
                                "can't be checked." % (label, reading))
        try:
            settings = self._settings_config()
        except Exception:
            settings = {}
        # The reading is the running heater's. If this tool's wiring in the file differs from
        # what Klipper loaded (a pin or sensor type edited, not restarted yet), the reading says
        # nothing about the new sensor, and turning protection on could stop the next start.
        running = settings.get(header) or {}
        for option in ('heater_pin', 'sensor_pin', 'sensor_type'):
            wanted = None
            for start, end in _bt_section_ranges(lines, header):
                found = _bt_section_option(lines, start, end, option)
                if found is not None:
                    wanted = found
            if wanted is not None and running.get(option) is not None \
                    and str(running[option]).strip() != wanted.strip():
                raise BTConfigError(
                    "%s: its %s was changed to %s, but Klipper still has %s loaded, so the "
                    "reading is from the old wiring. Restart Klipper first, then try again."
                    % (label, option, wanted, running[option]))
        loaded = settings.get('extruder', {}) or {}
        limits = {}
        for option, default in (('min_temp', 0.0), ('max_temp', 300.0)):
            value, own = None, False
            for start, end in _bt_section_ranges(lines, header):
                found = _bt_section_option(lines, start, end, option)
                if found is not None:
                    try:
                        value, own = float(found), True
                    except ValueError:
                        raise BTConfigError("%s: %s in [%s] is not a number (%s)."
                                            % (label, option, header, found))
            if value is None:
                try:
                    value = float(loaded[option])
                except (KeyError, TypeError, ValueError):
                    value = default
            limits[option] = (value, own)
        low, low_own = limits['min_temp']
        high = limits['max_temp'][0]
        if reading <= low:
            raise BTConfigError(
                "%s reads %s C, which is below its min_temp (%s C): Klipper would stop at "
                "the next restart. Connect the sensor first."
                % (label, _bt_fmt_num(round(reading, 1)), _bt_fmt_num(low)))
        if reading >= high:
            raise BTConfigError(
                "%s reads %s C, which is above its max_temp (%s C): Klipper would stop at "
                "the next restart. Check the sensor first."
                % (label, _bt_fmt_num(round(reading, 1)), _bt_fmt_num(high)))
        if not low_own and low < BT_BYPASS_LOW_TEMP:
            return (" (note: [extruder] min_temp is %s, which this tool inherits, so "
                    "protection stays off for it until that is removed)" % (_bt_fmt_num(low),))
        return ''

    def _cfg_convert_fan_op(self, op, tree, peek, edit, entry):
        """convert_fan: copy a user's [heater_fan <name>] to [heater_fan bt_hotend_fan], with
        dock to [heater_fan bt_dock_fan], or with a tool number to that tool's
        [heater_fan bt_tool_fan_N], in bt_tools.cfg, verbatim minus `heater:`, and turn the
        original off."""
        name, tools_path = op['name'], op['path']
        tool = op.get('tool')
        if op.get('dock'):
            target = 'heater_fan bt_dock_fan'
        elif tool is None:
            target = 'heater_fan bt_hotend_fan'
        else:
            if not self._cfg_tool_inventory(tree, tools_path, peek).get(tool):
                raise BTConfigError(
                    "there is no T%d, so [%s] can't become its fan." % (tool, name))
            target = 'heater_fan bt_tool_fan_%d' % (tool,)
        paths = list(tree)
        if all(os.path.realpath(p) != os.path.realpath(tools_path) for p in paths):
            paths.append(tools_path)
        hits = []
        for path in paths:
            try:
                lines = peek(path)
            except BTConfigError:
                continue
            if _bt_has_section_ci(lines, target):
                raise BTConfigError(
                    "[%s] already exists (in %s), so [%s] can't be converted to it."
                    % (target, self._cfg_rel(path), name))
            for start, end in _bt_section_ranges(lines, name):
                hits.append((path, start, end))
        if not hits:
            raise BTConfigError("[%s] isn't in this config." % (name,))
        if len(hits) > 1:
            raise BTConfigError(
                "[%s] is defined %d times (%s). Merge them into one first."
                % (name, len(hits), ', '.join(sorted({self._cfg_rel(h[0]) for h in hits}))))
        path, start, end = hits[0]
        copy = _bt_convert_fan_lines(list(peek(path)[start:end]), target)
        src = edit(path)
        _bt_comment_range(src, start, end)
        dest = edit(tools_path)
        eol = _bt_eol(dest) if dest else _bt_eol(src)
        if dest and not dest[-1].endswith('\n'):
            dest[-1] += eol
        if dest and dest[-1].strip() != '':
            dest.append(eol)
        dest.append('# Converted from [%s] by BBox Launchpad. Its heater: line is dropped, Launchpad sets it.%s'
                    % (name, eol))
        for line in copy:
            dest.append(line if line.endswith('\n') else line + eol)
        return [entry(section=target, option=None, name='[%s]' % (target,),
                      value='converted', file=self._cfg_rel(tools_path),
                      shown='converted from [%s] (%s)' % (name, self._cfg_rel(path)),
                      also=[self._cfg_rel(path)])]

    def _cfg_bypass_op(self, op, edit, entry):
        """sensor_bypass: add or remove the marked block at the end of bt_customize.cfg."""
        target = op['path']
        lines = edit(target)
        rel = self._cfg_rel(target)
        try:
            changed = _bt_bypass_on(lines) if op['enable'] else _bt_bypass_off(lines)
        except BTConfigError as e:
            raise BTConfigError("%s: %s" % (rel, e))
        if not changed:
            return []
        return [entry(name='sensor bypass', value='on' if op['enable'] else 'off',
                      file=rel, shown=('on: min_temp -273 on [extruder]' if op['enable']
                                       else 'off: the marked block was removed'))]

    def _cfg_migrate_op(self, op, tree, peek, edit, entry):
        """migrate_tools: move every [extruderN] (N >= 1), the [multi_pin ...] heaters they
        use, every [heater_fan bt_*] and every [verify_heater extruderN] out of the user's
        files into bt_tools.cfg, text unchanged, originals commented out. [extruder] (T0)
        never moves. A file the configurator may not write is listed with what to move."""
        tools_path = op['path']
        tkey = os.path.realpath(tools_path)
        rel_tools = self._cfg_rel(tools_path)
        others = [p for p in tree if os.path.realpath(p) != tkey]
        loaded = {}
        for path in others:
            try:
                loaded[path] = peek(path)
            except BTConfigError:
                continue
        # printer.cfg's PID placeholders stay: moving one would put the values back into a
        # file SAVE_CONFIG can't write past.
        root = os.path.realpath(self.printer.get_start_args()['config_file'])
        holders = self._pid_placeholder_tools(list(tree) + [tools_path], peek)
        for n in sorted(holders):
            overlap = self._pid_overlap('extruder%d' % n, others, peek)
            if overlap:
                raise BTConfigError(
                    "[extruder%d] %s is set both in printer.cfg and in %s, and moving the tool "
                    "could change which one Klipper uses. Remove one of the two lines first."
                    % (n, ', '.join(o for o, _ in overlap),
                       ', '.join(sorted({self._cfg_rel(p) for _, ps in overlap for p in ps}))))

        def stays(path, name):
            return os.path.realpath(path) == root and _bt_tool_of_section(name) in holders

        tool_nums, multi_pins = set(), set()
        for path, lines in loaded.items():
            for name in _bt_section_names(lines):
                n = _bt_tool_of_section(name)
                if n is None or n < 1 or stays(path, name):
                    continue
                tool_nums.add(n)
                for start, end in _bt_section_ranges(lines, name):
                    m = re.match(r'[\^~!]*multi_pin:(\S+)',
                                 _bt_section_option(lines, start, end, 'heater_pin') or '')
                    if m:
                        multi_pins.add(m.group(1))

        def order_key(name):
            """Sort tools first, each with its multi_pin and verify_heater, then fans."""
            n = _bt_tool_of_section(name)
            if n is not None:
                return (0, n, 0, name)
            m = re.search(r'extruder([1-9][0-9]*)', name)
            if name.startswith(('multi_pin ', 'verify_heater ')) and m:
                return (0, int(m.group(1)), 1 if name.startswith('multi_pin') else 2, name)
            return (1, 0, 0, name)

        def wanted(name):
            n = _bt_tool_of_section(name)
            if n is not None:
                return n >= 1
            if re.fullmatch(r'heater_fan bt_[A-Za-z0-9_.-]+', name):
                return True
            if re.fullmatch(r'verify_heater extruder[1-9][0-9]*', name):
                return True
            m = re.fullmatch(r'multi_pin (\S+)', name)
            if m:
                mm = re.fullmatch(r'extruder([1-9][0-9]*)_heaters', m.group(1))
                return m.group(1) in multi_pins or bool(mm and int(mm.group(1)) in tool_nums)
            return False

        moved, blocked, copies = [], [], []
        for path, lines in loaded.items():
            found = []
            for name in _bt_section_names(lines):
                if wanted(name) and not stays(path, name):
                    found += [(start, end, name)
                              for start, end in _bt_section_ranges(lines, name)]
            if not found:
                continue
            found.sort(reverse=True)
            rel = self._cfg_rel_link(path)
            try:
                self._check_writable(path)
            except BTConfigError as e:
                blocked.append({
                    'file': rel, 'reason': str(e),
                    'sections': ['[%s]' % name for _, _, name in sorted(found)],
                    'text': ''.join(''.join(lines[start:end]).rstrip('\r\n') + '\n'
                                    for start, end, _ in sorted(found))})
                continue
            lines = edit(path)
            eol = _bt_eol(lines)
            for start, end, name in found:
                text = list(lines[start:end])
                if not text[-1].endswith('\n'):
                    text[-1] += eol
                copies.append((order_key(name), rel, name, text))
                _bt_comment_range(lines, start, end)
                lines.insert(start, BT_MIGRATED_NOTE + eol)
                moved.append({'name': name, 'file': rel})
        out = []
        if copies:
            dest = edit(tools_path)
            eol = _bt_eol(dest)
            for _, _, name, text in sorted(copies, key=lambda c: (c[0], c[1])):
                if dest and not dest[-1].endswith('\n'):
                    dest[-1] += eol
                if dest and dest[-1].strip() != '':
                    dest.append(eol)
                dest.extend(text)
        moved.sort(key=lambda m: (order_key(m['name']), m['file']))
        for m in moved:
            out.append(entry(section=m['name'], option=None, name='[%s]' % m['name'],
                             value='moved', file=m['file'],
                             shown='moved to %s' % rel_tools))
        op['report'] = {'moved': moved, 'blocked': blocked, 'to': rel_tools}
        return out

    def _cfg_finish_tools(self, ops, peek, edit, files, changed):
        """After the ops: size x_locs to the final tool count when tools were added or
        removed (padding with placeholders, cutting from the end, never touching a
        calibrated value), and make a new or changed bt_tools.cfg complete: its header
        comment, and an include line for it in bt_customize.cfg."""
        if any(o['op'] in ('add_tool', 'remove_tool') for o in ops):
            tools_path = next(o['path'] for o in ops if o.get('create'))
            tree = self._walk_includes()
            inv = self._cfg_tool_inventory(tree, tools_path, peek)
            if inv:
                count = max(inv) + 1
                customize = self._cfg_target_path({'target': 'customize'}, None)
                lines = edit(customize)
                current = _bt_read_var(lines, _BT_V, 'x_locs')
                if current is None:
                    current = list(self.get_var('x_locs', []) or [])
                sized = _bt_size_x_locs(current, count)
                if sized != list(current):
                    literal = _bt_format_literal(sized)
                    try:
                        if not _bt_set_var_in_section(lines, _BT_V, 'x_locs', literal):
                            _bt_append_var_section(lines, _BT_V, 'x_locs', literal)
                    except BTConfigError as e:
                        raise BTConfigError("%s: %s" % (self._cfg_rel(customize), e))
                    changed.append({'op': 'tool_x_locs', 'macro': _BT_V, 'name': 'x_locs',
                                    'value': sized, 'file': self._cfg_rel(customize),
                                    'restart': True})
        tools_path = next((o['path'] for o in ops if o.get('create')), None)
        if tools_path is None:
            return
        entry = files.get(os.path.realpath(tools_path))
        if entry is None or not entry['lines'] or ''.join(entry['lines']) == entry['orig']:
            return
        if not entry['existed']:
            entry['lines'][0:0] = _bt_split_lines(_BT_TOOLS_HEADER)
        for path in self._walk_includes():
            try:
                if _bt_has_include_of(peek(path), os.path.dirname(path), tools_path):
                    return
            except BTConfigError:
                continue
        customize = self._cfg_target_path({'target': 'customize'}, None)
        if _bt_has_include_of(peek(customize), os.path.dirname(customize), tools_path):
            return
        _bt_add_include(edit(customize), BT_TOOLS_INCLUDE)
        changed.append({'op': 'tools_include', 'name': BT_TOOLS_INCLUDE,
                        'value': 'added', 'shown': 'added', 'restart': True,
                        'file': self._cfg_rel(customize)})

    def _cfg_update_manifest(self, label, originals):
        """Record the previous content of each file about to change. An existing manifest
        is never overwritten, only extended with files it doesn't hold yet, so two saves
        and one restart still return to the last config that worked. `originals` is
        {path: previous text, or None for a file that doesn't exist yet}. Returns True
        if this call created the manifest."""
        mpath = self._rollback_path()
        created = False
        if os.path.exists(mpath):
            try:
                with open(mpath, 'r', encoding='utf-8') as f:
                    manifest = json.load(f)
                if not isinstance(manifest, dict) or not isinstance(manifest.get('files'), dict):
                    raise ValueError("unexpected layout")
            except Exception:
                raise BTConfigError(
                    "the rollback file %s can't be read. Remove it (or restore from it by "
                    "hand) before saving again." % (mpath,))
        else:
            manifest = {'written_at': time.strftime('%Y-%m-%dT%H:%M:%S'),
                        'label': label, 'files': {}}
            created = True
        dirty = created
        for path, text in originals.items():
            rel = self._cfg_rel(path)
            if rel in manifest['files']:
                continue
            manifest['files'][rel] = ({'existed': False} if text is None
                                      else {'existed': True, 'content': text})
            dirty = True
        if dirty:
            os.makedirs(os.path.dirname(mpath), exist_ok=True)
            self._cfg_write_text(mpath, json.dumps(manifest, indent=2) + '\n')
        return created

    def _cfg_apply_live(self, macro, name, value):
        obj = self.var_macro if macro == '_BT_VARIABLES' \
            else self.printer.lookup_object('gcode_macro %s' % macro, None)
        if obj is None or name not in obj.variables:
            return
        v = dict(obj.variables)
        v[name] = value
        obj.variables = v

    def _cfg_apply(self, payload, dry_run=False, trial=False, check_pins=True):
        """Everything BT_CONFIG_WRITE does, minus the gcode plumbing. In order, with no
        file written before step 5: decode (done by the caller), refuse restart-only
        changes during a print, load every target, apply each op to the in-memory
        lines, validate the merged result, then update the rollback manifest, write, and
        record the result. Raises BTConfigError with nothing changed on any failure.
        `trial` (with dry_run) is the importer asking "would this be accepted?" many times:
        it runs every check but leaves the cached preview and Setup status alone.
        `check_pins` False leaves out the pin check, for the importer to run on the whole
        of what it accepts (two tools that swap pins only make sense together)."""
        if not isinstance(payload, dict):
            raise BTConfigError("the request must be a JSON object.")
        label = ''.join(c for c in str(payload.get('label') or 'Config change')
                        if c.isprintable())[:60] or 'Config change'
        ops = self._cfg_parse_ops(payload)
        if any(o['restart'] for o in ops) and self._print_active():
            raise BTConfigError(
                "a setting in this request only takes effect after a restart, which "
                "can't be done during a print.")
        for o in ops:
            o['dry_run'] = dry_run
        self._cfg_check_cross_fields(ops)
        self._cfg_check_override_fields(ops)
        self._cfg_check_z_spot(ops)

        # realpath -> {'orig': text, 'lines': [...], 'existed': bool}, filled by edit().
        # A file that doesn't exist yet (bt_tools.cfg) starts empty with existed False.
        files = {}

        def peek(path):
            """Lines to read: the in-memory copy if an earlier op already changed the
            file, else a fresh read. Never checks writability: reading is always fine."""
            key = os.path.realpath(path)
            if key in files:
                return files[key]['lines']
            return _bt_split_lines(self._cfg_read_text(path))

        def edit(path, create=False):
            """Lines to change. The first call refuses a file the configurator must not
            write (see _check_writable), so a refusal always comes before any write.
            `create` lets a file that doesn't exist yet be started empty."""
            key = os.path.realpath(path)
            if key not in files:
                self._check_writable(path)
                if create and not os.path.exists(path):
                    files[key] = {'orig': '', 'lines': [], 'existed': False}
                else:
                    text = self._cfg_read_text(path)
                    files[key] = {'orig': text, 'lines': _bt_split_lines(text),
                                  'existed': True}
            return files[key]['lines']

        for op in ops:
            if op['path'] is not None:
                edit(op['path'], op.get('create', False) or op.get('make', False))

        changed = []
        for op in ops:
            if op['op'] not in ('var', 'seed_x_locs', 'dock', 'tool_offsets'):
                changed.extend(self._cfg_file_op(op, peek, edit))
                continue
            lines = edit(op['path'])
            if op['op'] == 'dock' and op['name'] == 'x_locs':
                self._cfg_check_dock_count(op, peek)
            if op['op'] == 'tool_offsets' and not lines:
                lines.extend(BT_TOOL_OFFSETS_HEADER.splitlines(True))
            before = ''.join(lines)
            literal = _bt_format_literal(op['value'])
            comment = None
            if op['op'] == 'var' and op['spec'].get('comment') == 'mm_s':
                comment = _bt_mm_s_comment(op['value'])
            try:
                if not _bt_set_var_in_section(lines, op['macro'], op['name'], literal,
                                              comment):
                    _bt_append_var_section(lines, op['macro'], op['name'], literal, comment)
            except BTConfigError as e:
                raise BTConfigError("%s: %s" % (self._cfg_rel(op['path']), e))
            if ''.join(lines) != before:
                changed.append({'op': op['op'], 'macro': op['macro'], 'name': op['name'],
                                'value': op['value'], 'file': self._cfg_rel(op['path']),
                                'restart': op['restart']})

        self._cfg_finish_tools(ops, peek, edit, files, changed)
        self._cfg_finish_t0(ops, peek, edit, changed)

        def before(path):
            """The lines of `path` as they were before this request."""
            held = files.get(os.path.realpath(path))
            if held is None:
                return _bt_split_lines(self._cfg_read_text(path))
            return _bt_split_lines(held['orig']) if held['existed'] else []

        if any(''.join(e['lines']) != e['orig'] for e in files.values()):
            self._cfg_check_t0_pending(ops, before, peek)
            if check_pins:
                self._cfg_check_pins(ops, before, peek)
        for op in ops:
            if op['op'] == 'migrate_tools':
                report = op.get('report') or {'moved': [], 'blocked': [], 'to': None}
                self._setup_set(migration=dict(report, preview=bool(dry_run)))

        new_text = {p: ''.join(e['lines']) for p, e in files.items()}
        to_write = [p for p in files if new_text[p] != files[p]['orig']]
        if dry_run:
            # Everything above ran for real, so a refusal is the same refusal. Nothing is
            # written, no manifest is made, nothing is applied live.
            preview = {'label': label, 'changed': changed,
                       'restart_required': any(c['restart'] for c in changed),
                       'files': [{'file': self._cfg_rel(p),
                                  'diff': _bt_diff_lines(files[p]['orig'], new_text[p],
                                                         self._cfg_rel(p))}
                                 for p in sorted(to_write)]}
            for op in ops:
                if 'report' in op and op['op'].startswith('macro_lines'):
                    preview['macro'] = op['report']
            if not trial:
                self._preview = preview
                self._refresh_setup_status()
            return preview
        self._preview = None
        if to_write:
            customize = None
            try:
                customize = os.path.realpath(self._bt_customize_path())
            except Exception:
                pass
            # Files that don't exist yet first, the file holding the include line last,
            # so a crash can't leave an include pointing at nothing.
            to_write.sort(key=lambda p: (os.path.exists(p), p == customize, p))
            manifest_created = self._cfg_update_manifest(
                label, {p: (files[p]['orig'] if files[p]['existed'] else None)
                        for p in to_write})
            written = []
            failed = None
            try:
                for p in to_write:
                    failed = p
                    self._cfg_write_text(p, new_text[p])
                    written.append(p)
            except Exception as e:
                for p in written:
                    try:
                        if files[p]['existed']:
                            self._cfg_write_text(p, files[p]['orig'])
                        else:
                            os.remove(p)
                    except Exception:
                        logging.exception("[BBox] could not restore %s", p)
                if manifest_created:
                    try:
                        os.remove(self._rollback_path())
                    except OSError:
                        pass
                raise BTConfigError("writing %s failed (%s); files written so far were "
                                    "put back." % (os.path.basename(failed), e))
            self._config_written_since_ready = True
            if any(o.get('t0_changed') for o in ops):
                self._forget_heater_result(0)

        # Applied live only after the files are safely written. A restart-only setting
        # is never applied live: it is read once at klippy:connect, and a changed
        # variable would then disagree with the behavior already fixed from it.
        for op in ops:
            if op['op'] == 'var' and not op['restart']:
                self._cfg_apply_live(op['macro'], op['name'], op['value'])

        result = {'ok': True, 'label': label, 'changed': changed,
                  'restart_required': any(c['restart'] for c in changed)}
        self._last_write = result
        self._refresh_tools_status()
        self._refresh_setup_status()
        return result

    # --- What the Hotend Tools page reads, and the commands behind it ----------------

    def _setup_tools(self):
        """One entry per tool found in the config files (T0 included), for the Hotend Tools
        page: where it is defined, whether the configurator manages it (it lives in
        bt_tools.cfg), whether it still carries the temporary min_temp line, and its pins.
        Read from the files, not the running config, so it follows a save before restart."""
        try:
            tools_path = self._bt_tools_path()
        except BTConfigError:
            tools_path = None
        tkey = os.path.realpath(tools_path) if tools_path else None
        found = {}
        pieces = self._setup_pieces(tools_path)
        holders = self._pid_placeholder_tools([p for p, _, _ in pieces], self._read_lines)
        root = os.path.realpath(self.printer.get_start_args()['config_file'])
        # In Klipper's order, so the last definition of a pin is the one that wins.
        for path, _, lines in pieces:
            for name in _bt_section_names(lines):
                n = _bt_tool_of_section(name)
                if n is None or (n in holders and os.path.realpath(path) == root):
                    continue
                item = found.setdefault(n, {
                    'tool': n, 'section': name, 'files': [], 'managed': True,
                    'marked': False, 'heater_pin': None, 'sensor_pin': None,
                    'sensor_type': None})
                rel = self._cfg_rel_link(path)
                if rel not in item['files']:
                    item['files'].append(rel)
                if os.path.realpath(path) != tkey:
                    item['managed'] = False
                item['marked'] = item['marked'] or _bt_tool_marked(lines, name)
            # As Klipper reads them: a "Heater_Pin" or indented line is T0's pin too.
            for section, opt, value in _bt_klipper_options(lines):
                item = found.get(_bt_tool_of_section(section))
                if item is not None and item['section'] == section and opt in _BT_T0_WIRING:
                    item[opt] = value
        out = []
        for n in sorted(found):
            item = found[n]
            item['file'] = ', '.join(item.pop('files'))
            item['managed'] = bool(item['managed'] and n >= 1)
            out.append(item)
        return out

    def _setup_fans(self):
        """Every [heater_fan ...] section in the config files, for the Fans part of the Hotend
        Tools page: its name, the file it is defined in (as written, so a linked file keeps its
        link name), whether the configurator manages it (it is in bt_tools.cfg and named
        bt_*) and the options the page edits. Read from the files, so it follows a save
        before the restart."""
        try:
            tools_path = self._bt_tools_path()
        except BTConfigError:
            tools_path = None
        tkey = os.path.realpath(tools_path) if tools_path else None
        out = []
        pieces = self._setup_pieces(tools_path)
        # A file included twice is still one fan, listed where Klipper last reads it, so the
        # last entry of a name is the one that wins, as it does in Klipper.
        last = {(os.path.realpath(p), at): i for i, (p, at, _) in enumerate(pieces)}
        for i, (path, start_at, lines) in enumerate(pieces):
            if last[(os.path.realpath(path), start_at)] != i:
                continue
            for name in _bt_section_names(lines):
                if not name.startswith('heater_fan '):
                    continue
                for start, end in _bt_section_ranges(lines, name):
                    item = {'name': name, 'file': self._cfg_rel_link(path),
                            'managed': os.path.realpath(path) == tkey and
                                       name.startswith('heater_fan bt_'),
                            'has_heater': _bt_section_option(lines, start, end,
                                                             'heater') is not None}
                    for opt in ('pin', 'heater_temp', 'max_power', 'kick_start_time',
                                'hardware_pwm'):
                        item[opt] = _bt_section_option(lines, start, end, opt)
                    out.append(item)
        return out

    def _setup_bypass(self):
        """The sensor bypass as the Setup page needs it. `active` follows the loaded
        [extruder] min_temp, so a hand-edited -273 is caught too; `block` is whether the
        marked block is in bt_customize.cfg; `loaded` whether the running config has it
        (variable_sensor_bypass); `overridden` is a block that loaded but whose min_temp
        another section overrides."""
        out = {'active': False, 'min_temp': None, 'block': False, 'loaded': False,
               'overridden': False, 'pending': False, 'file': None, 't0_unloaded': []}
        try:
            low = self._settings_config().get('extruder', {}).get('min_temp')
            out['min_temp'] = None if low is None else float(low)
        except Exception:
            out['min_temp'] = None
        out['active'] = out['min_temp'] is not None and out['min_temp'] < BT_BYPASS_LOW_TEMP
        try:
            out['loaded'] = int(self.get_var('sensor_bypass', 0) or 0) == 1
        except (TypeError, ValueError):
            out['loaded'] = False
        try:
            customize = self._bt_customize_path()
            out['block'] = _bt_bypass_block(
                _bt_split_lines(self._cfg_read_text(customize))) is not None
        except Exception:
            out['block'] = False
        out['pending'] = out['block'] != out['loaded']
        try:
            out['t0_unloaded'] = self._t0_unloaded()
        except Exception:
            logging.exception("[BBox] could not compare T0's wiring with what is loaded")
        out['overridden'] = out['loaded'] and not out['active']
        if out['active'] and not out['loaded']:
            # Somebody's own low min_temp: name the file that sets it.
            try:
                for path, _, lines in self._walk_includes_ordered():
                    for start, end in _bt_section_ranges(lines, 'extruder'):
                        v = _bt_section_option(lines, start, end, 'min_temp')
                        if v is not None and float(v) < BT_BYPASS_LOW_TEMP:
                            out['file'] = self._cfg_rel(path)
            except Exception:
                pass
        return out

    def _refresh_tools_status(self):
        """Refresh the cached `tools` list, `sensor_bypass` flag and facts['bypass']. Each
        half is independent, like _recompute_setup_checks."""
        try:
            self._setup_set(tools=self._setup_tools())
        except Exception:
            logging.exception("[BBox] tool list refresh failed")
        try:
            bypass = self._setup_bypass()
            self._setup_set(sensor_bypass=bool(bypass['active']),
                            merge_facts={'bypass': bypass})
        except Exception:
            logging.exception("[BBox] sensor bypass refresh failed")
        try:
            self._setup_set(merge_facts={'fan_sections': self._setup_fans()})
        except Exception:
            logging.exception("[BBox] fan list refresh failed")

    def _hotend_tool_problems(self):
        """Config checks for the hotend tools: sensor protection off, and tools whose heater has
        not passed the test. Nothing is said about tools defined outside bt_tools.cfg
        (an existing printer's own wiring is not a fault)."""
        problems = []
        try:
            bypass = self._setup_bypass()
            if bypass['active']:
                problems.append(BTProblem(
                    "  WARNING: Sensor protection is off: Klipper will not stop a heater "
                    "whose sensor reads nothing. Connect the sensors, then turn protection "
                    "back on from the Hotend Tools tab.", 'sensor_bypass'))
            if bypass['overridden']:
                problems.append(BTProblem(
                    "  WARNING: \"Test without temperature sensors\" is not taking effect: "
                    "an [extruder] minimum temperature read after bt_customize.cfg's block "
                    "replaces it (loaded as {}).".format(
                        _bt_fmt_num(bypass['min_temp'])), 'sensor_bypass'))
            for tool in self._setup_tools():
                if tool['marked']:
                    problems.append(BTProblem(
                        "  WARNING: T{0} has not passed the heater test. Run it on the "
                        "Hotend Tools tab, or turn T{0}'s sensor protection on there if its "
                        "sensor is connected.".format(tool['tool']), 'tool_untested'))
        except Exception:
            logging.exception("[BBox] hotend tool checks failed")
        return problems

    def _cfg_report(self, gcmd, result, dry_run):
        """The console reply of a BT_CONFIG_WRITE-style command."""
        if dry_run:
            gcmd.respond_info("[BBOX] Preview of '%s': %d file(s) would change. Nothing "
                              "was written." % (result['label'], len(result['files'])))
            return
        if result['changed']:
            lines = ["[BBOX] Saved '%s':" % result['label']]
            for c in result['changed']:
                shown = c['shown'] if 'shown' in c else _bt_format_literal(c['value'])
                lines.append("  %s = %s  (%s)" % (c['name'], shown, c['file']))
            if result['restart_required']:
                lines.append("  A restart is needed for this to take effect.")
        else:
            lines = ["[BBOX] '%s': the files already held these values." % result['label']]
        gcmd.respond_info("\n".join(lines))

    def BT_SENSOR_BYPASS(self, gcmd):
        """ENABLE=1 adds, ENABLE=0 removes, the marked "Test without temperature sensors"
        block at the end of bt_customize.cfg (min_temp and min_extrude_temp -273 on
        [extruder]). Only Klipper's heating-rate check remains with the bypass on. Needs a
        restart, and prints are refused while it is on. Not allowed during a print."""
        enable = gcmd.get_int('ENABLE', None)
        if enable not in (0, 1):
            raise gcmd.error("BT_SENSOR_BYPASS: ENABLE=1 or ENABLE=0 is required.")
        try:
            result = self._cfg_apply({'label': 'Sensor bypass %s' % ('on' if enable else 'off'),
                                      'ops': [{'op': 'sensor_bypass', 'enable': bool(enable)}]})
        except BTConfigError as e:
            raise gcmd.error("BT_SENSOR_BYPASS refused: %s" % (e,))
        self._cfg_report(gcmd, result, False)

    def BT_TOOL_PROTECTION(self, gcmd):
        """TOOL=n ENABLE=1 turns sensor protection on for one tool (T1 and up): the temporary
        'min_temp: -273' line comes out of its [extruderN], so Klipper's own min_temp stops a
        heater whose sensor reads nothing. Refused while the sensor reads outside its limits.
        ENABLE=0 puts the line back (for a tool whose sensor is not connected yet). PREVIEW=1
        shows the change and writes nothing. Needs a restart; not allowed during a print."""
        tool = gcmd.get_int('TOOL', None)
        enable = gcmd.get_int('ENABLE', None)
        if tool is None or enable not in (0, 1):
            raise gcmd.error("BT_TOOL_PROTECTION: TOOL=<n> and ENABLE=1 (protection on) or "
                             "ENABLE=0 (off) are required.")
        preview = gcmd.get_int('PREVIEW', 0) != 0
        try:
            result = self._cfg_apply(
                {'label': 'Sensor protection T%d %s' % (tool, 'on' if enable else 'off'),
                 'ops': [{'op': 'tool_protection', 'tool': tool, 'protected': bool(enable)}]},
                dry_run=preview)
        except BTConfigError as e:
            raise gcmd.error("BT_TOOL_PROTECTION refused: %s" % (e,))
        self._cfg_report(gcmd, result, preview)
        if preview:
            for c in result['changed']:
                gcmd.respond_info("[BBOX]   %s: %s" % (c['name'], c['shown']))
            if not result['changed']:
                gcmd.respond_info("[BBOX] Nothing would change: the file already holds this.")

    def BT_MIGRATE_TOOLS(self, gcmd):
        """Move [extruderN] (N >= 1), their [multi_pin ...] heaters, every
        [heater_fan bt_*] and any [verify_heater extruderN] into bt_config/bt_tools.cfg,
        text unchanged, the originals commented out. T0's [extruder] never moves.
        PREVIEW=1 shows what would move and writes nothing."""
        preview = gcmd.get_int('PREVIEW', 0) != 0
        try:
            result = self._cfg_apply({'label': 'Move tools to bt_tools.cfg',
                                      'ops': [{'op': 'migrate_tools'}]}, dry_run=preview)
        except BTConfigError as e:
            raise gcmd.error("BT_MIGRATE_TOOLS refused: %s" % (e,))
        info = self._setup_status.get('migration') or {}
        self._cfg_report(gcmd, result, preview)
        if not info.get('moved') and not info.get('blocked'):
            gcmd.respond_info("[BBOX] Nothing to move: every tool is already in bt_tools.cfg.")
        for b in info.get('blocked', []):
            gcmd.respond_info("[BBOX] NOT moved: %s in %s (%s). Move these lines into "
                              "bt_config/%s by hand:\n%s" % (
                                  ', '.join(b['sections']), b['file'], b['reason'],
                                  BT_TOOLS_FILE, b['text']))

    # --- BT_HEATER_TEST ---------------------------------------------------------------

    def _heater_temp(self, name):
        pheaters = self.printer.lookup_object('heaters')
        heater = pheaters.lookup_heater(name)
        now = self.printer.get_reactor().monotonic()
        return float(heater.get_temp(now)[0])

    def _set_heater_target(self, name, target):
        pheaters = self.printer.lookup_object('heaters')
        pheaters.lookup_heater(name).set_temp(float(target))

    def _heater_test_record(self, tool, state, message):
        status = self._setup_status.get('heater_test') or {}
        results = dict(status.get('results') or {})
        results[str(tool)] = {'state': state, 'message': message}
        self._setup_set(heater_test={'running': None, 'results': results})
        self._refresh_setup_status()

    def _heater_test_finish(self, tool, name, state, message):
        """End a test: the heater target goes to 0 first, whatever else happens, then the
        result is recorded. A pass removes the temporary min_temp line."""
        try:
            if name is not None:
                self._set_heater_target(name, 0.0)
        except Exception:
            logging.exception("[BBox] could not switch the heater off after the test")
            message += " WARNING: could not confirm the heater is off; check it."
            state = 'failed' if state == 'passed' else state
        finally:
            self._heater_test = None
            if self._heater_test_timer is not None:
                reactor = self.printer.get_reactor()
                reactor.update_timer(self._heater_test_timer, reactor.NEVER)
        if state in ('passed', 'skipped'):
            message = self._heater_test_clear_mark(tool, message)
        self._heater_test_record(tool, state, message)
        self.gcode.respond_info("[BBOX] Heater test T%d %s: %s" % (tool, state.upper(), message))

    def _heater_test_clear_mark(self, tool, message):
        """After a pass or a skip: take the temporary min_temp line off a managed tool."""
        if tool < 1:
            return message
        try:
            result = self._cfg_apply({'label': 'Heater test T%d' % tool,
                                      'ops': [{'op': 'tool_verified', 'tool': tool}]})
        except BTConfigError as e:
            return "%s (Could not remove the temporary min_temp line: %s)" % (message, e)
        if result['restart_required']:
            return message + " Restart to remove the temporary min_temp line."
        return message

    def _heater_test_step(self, eventtime):
        reactor = self.printer.get_reactor()
        t = self._heater_test
        if t is None:
            return reactor.NEVER
        try:
            temps = {h: self._heater_temp(h) for h in t['base']}
            verdict = _bt_heater_test_verdict(t['name'], t['base'], temps,
                                              eventtime - t['started'])
        except Exception as e:
            logging.exception("[BBox] heater test step failed")
            verdict = ('failed', "Heater test error: %s" % (e,))
        if verdict is None:
            return eventtime + BT_HEATER_TEST_INTERVAL
        self._heater_test_finish(t['tool'], t['name'], verdict[0], verdict[1])
        return reactor.NEVER

    def _stop_heater_test(self):
        """Cancel a running test and switch its heater off. True if one was running."""
        t = getattr(self, '_heater_test', None)
        if t is None:
            return False
        self._heater_test_finish(t['tool'], t['name'], 'failed', "Stopped.")
        return True

    def BT_HEATER_TEST(self, gcmd):
        """BT_HEATER_TEST TOOL=n [SKIP=1] [STOP=1]: heat one tool to 60 C and watch every
        extruder's sensor. The tool must rise by 8 C within 45 s and no other tool by 3 C or
        more; a failure says why (no sensor, no rise, or heater and sensor crossed with
        another tool). The target goes back to 0 on every exit. A pass, or SKIP=1 ("hardware
        installed, skip the test"), removes the temporary min_temp -273 line of a tool
        BBox manages, which needs a restart. Returns at once; the result is in the setup
        status and the console. Not allowed during a print."""
        if gcmd.get_int('STOP', 0):
            self.gcode.respond_info("[BBOX] Heater test stopped" if self._stop_heater_test()
                                    else "[BBOX] No heater test running")
            return
        if self._print_active():
            raise gcmd.error("BT_HEATER_TEST: not allowed while printing")
        if self._heater_test is not None:
            raise gcmd.error("BT_HEATER_TEST: a test of T%d is already running (STOP=1 "
                             "cancels it)" % (self._heater_test['tool'],))
        tool = gcmd.get_int('TOOL', None)
        heaters = self.find_extruder_heaters()
        name = None if tool is None or tool < 0 else ('extruder' if tool == 0
                                                       else 'extruder%d' % tool)
        if name not in heaters:
            raise gcmd.error("BT_HEATER_TEST: TOOL=%s has no heater (extruders: %s)"
                             % (tool, ', '.join(self._tool_label(h) for h in heaters) or 'none'))
        if gcmd.get_int('SKIP', 0):
            self._heater_test_finish(tool, None, 'skipped',
                                     "Marked as installed without a test.")
            return
        base = {h: self._heater_temp(h) for h in heaters}
        start = base[name]
        if not BT_HEATER_TEST_START_MIN <= start <= BT_HEATER_TEST_START_MAX:
            self._heater_test_finish(
                tool, None, 'failed',
                "Sensor not connected or reading wrong (it reads %.1f C, not 5 to 50 C). "
                "The heater was not turned on." % (start,))
            return
        reactor = self.printer.get_reactor()
        if self._heater_test_timer is None:
            self._heater_test_timer = reactor.register_timer(self._heater_test_step,
                                                             reactor.NEVER)
        self._heater_test = {'tool': tool, 'name': name, 'base': base,
                             'started': reactor.monotonic()}
        try:
            self._set_heater_target(name, BT_HEATER_TEST_TARGET)
        except Exception as e:
            self._heater_test_finish(tool, name, 'failed',
                                     "Could not turn the heater on: %s" % (e,))
            return
        status = self._setup_status.get('heater_test') or {}
        self._setup_set(heater_test={'running': tool,
                                     'results': dict(status.get('results') or {})})
        self._refresh_setup_status()
        self.gcode.respond_info("[BBOX] Heater test T%d: heating to %d C, up to %d s"
                                % (tool, BT_HEATER_TEST_TARGET, BT_HEATER_TEST_TIMEOUT))
        reactor.update_timer(self._heater_test_timer, reactor.NOW)

    def BT_CONFIG_WRITE(self, gcmd):
        """Apply a batch of configurator changes: DATA=<base64 of UTF-8 JSON>, e.g.
        {"label": "Tuning", "ops": [{"op": "var", "macro": "_BT_VARIABLES",
        "name": "feed_fast", "value": 18000}]}. Every value is validated first, and
        if any is refused no file is changed. DRY_RUN=1 does all of that except the
        writing and leaves what would change in the setup status ('preview')."""
        dry_run = gcmd.get_int('DRY_RUN', 0) != 0
        try:
            payload = self._cfg_decode(gcmd.get('DATA', None))
            result = self._cfg_apply(payload, dry_run=dry_run)
        except BTConfigError as e:
            raise gcmd.error("BT_CONFIG_WRITE refused: %s" % (e,))
        self._cfg_report(gcmd, result, dry_run)

    # --- BT_EXPORT_SETTINGS -------------------------------------------------------------

    @staticmethod
    def _natural_key(name):
        return [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', str(name))]

    def _export_variables(self, user_pieces):
        """The `variable_*` values the user set in files (the shipped bbox_toolchanger/ files
        hold only defaults), in Klipper's order so the last definition wins. Returns
        (variables {macro: {name: value}}, dock, offsets, sources {macro.name: file},
        left_out {macro: [names]}, unreadable [{macro, name, file, reason}])."""
        macros = sorted({m for (m, _) in _BT_CONFIG_VARS} | {_BT_V})
        found = {m: {} for m in macros}
        for path, _, lines in user_pieces:
            rel = self._cfg_rel_link(path)
            for macro in macros:
                values, problems = _bt_read_all_vars(lines, macro)
                for name, value in values.items():
                    found[macro][name] = (True, value, rel)
                for name, why in problems.items():
                    found[macro][name] = (False, why, rel)
        variables, dock, offsets = {}, {}, {}
        sources, left_out, unreadable = {}, {}, []
        for macro in macros:
            for name in sorted(found[macro], key=self._natural_key):
                ok, value, rel = found[macro][name]
                if macro == _BT_V and name in _BT_EXPORT_DOCK_NAMES:
                    target = dock
                elif macro == _BT_V and _BT_EXPORT_OFFSET_RE.fullmatch(name):
                    target = offsets
                elif (macro, name) in _BT_CONFIG_VARS:
                    target = variables.setdefault(macro, {})
                elif macro == _BT_V and (name in _BT_EXPORT_HANDLED_ELSEWHERE
                                         or name in _BT_RETIRED_VARS):
                    continue
                else:
                    left_out.setdefault(macro, []).append(name)
                    continue
                if not ok:
                    unreadable.append({'macro': macro, 'name': name, 'file': rel,
                                       'reason': value})
                    continue
                target[name] = value
                sources['%s.%s' % (macro, name)] = rel
        return variables, dock, offsets, sources, left_out, unreadable

    def _export_sections(self, user_pieces):
        """{section: {'options': {name: text}, 'file': rel}} for every section the writer
        may write (pins, [probe], [bed_mesh]...) that the user's files define. heater_fan
        sections are in `fans`. Values stay the text from the file."""
        out = {}
        for path, _, lines in user_pieces:
            rel = self._cfg_rel_link(path)
            for name in _bt_section_names(lines):
                if name.startswith('heater_fan '):
                    continue
                try:
                    norm, spec = _bt_match_section(name)
                except BTConfigError:
                    continue
                if not spec['options']:
                    continue
                for start, end in _bt_section_ranges(lines, norm):
                    for option in spec['options']:
                        value = _bt_section_option(lines, start, end, option)
                        if value is None:
                            continue
                        entry = out.setdefault(norm, {'options': {}, 'file': rel})
                        entry['options'][option] = value
                        entry['file'] = rel
        for name, owned in (('probe', self._probe_owned), ('bed_mesh', self._bed_mesh_owned)):
            if name in out:
                try:
                    out[name]['owned'] = owned()
                except Exception:
                    out[name]['owned'] = None
        return out

    def _export_eddy_coil(self, user_pieces):
        """The [bbox_eddy_calibrate] coil location, or None when no file sets one."""
        out = {}
        for _, _, lines in user_pieces:
            for start, end in _bt_section_ranges(lines, 'bbox_eddy_calibrate'):
                for option in _BT_EXPORT_EDDY_OPTIONS:
                    value = _bt_section_option(lines, start, end, option)
                    if value is not None:
                        out[option] = value
        return out or None

    def _export_saved_variables(self):
        """(values, left_out names, path, text) of the save_variables file, read from the
        file itself. Only the user's own bt_* data is kept; statistics are not."""
        sv = self.printer.lookup_object('save_variables', None)
        path = getattr(sv, 'filename', None)
        if not path:
            return {}, [], None, None
        path = os.path.expanduser(path)
        if not os.path.isfile(path):
            return {}, [], path, None
        text = self._cfg_read_text(path)
        parser = configparser.RawConfigParser()
        parser.read_string(text)
        values, left_out = {}, []
        for key, raw in (parser.items('Variables') if parser.has_section('Variables') else []):
            if _BT_EXPORT_SAVED_RE.fullmatch(key):
                try:
                    values[key] = _bt_json_value(ast.literal_eval(raw))
                except (ValueError, SyntaxError):
                    left_out.append(key)
            elif key.startswith('bt_') and not _BT_EXPORT_STATS_RE.fullmatch(key):
                left_out.append(key)
        return (dict(sorted(values.items(), key=lambda kv: self._natural_key(kv[0]))),
                sorted(left_out, key=self._natural_key), path, text)

    def _export_raw(self, saved_path, saved_text, problems):
        """Verbatim copies of the files and printer.cfg blocks the values came from. For
        reading only: the import never replays them."""
        files = {}
        finders = (self._bt_customize_path, self._bt_tools_path, self._bt_tool_offsets_path,
                   lambda: self._resolve_included_path('bt_prime_tools.cfg'),
                   lambda: self._resolve_included_path('bt_eddy_customize.cfg'))
        for find in finders:
            try:
                path = find()
                if path and os.path.isfile(path):
                    files[os.path.basename(path)] = {'path': self._cfg_rel_link(path),
                                                     'text': self._cfg_read_text(path)}
            except Exception as e:
                # A module that isn't included has no include line to find: not a problem.
                if isinstance(e, BTConfigError):
                    problems.append({'part': 'raw', 'message': str(e)})
        if saved_text is not None:
            files[os.path.basename(saved_path)] = {'path': self._cfg_rel_link(saved_path),
                                                   'text': saved_text}
        raw = {'note': "Reference only. BT_IMPORT_SETTINGS never reads this.",
               'files': files, 'printer_cfg_bbox_block': None,
               'printer_cfg_save_config': None}
        try:
            lines = _bt_split_lines(self._cfg_read_text(
                self.printer.get_start_args()['config_file']))
            raw['printer_cfg_bbox_block'] = _bt_marker_block(lines)
            for i, line in enumerate(lines):
                if line.startswith(_BT_SAVE_CONFIG_MARKER):
                    raw['printer_cfg_save_config'] = ''.join(lines[i:])
                    break
        except BTConfigError as e:
            problems.append({'part': 'raw', 'message': str(e)})
        return raw

    def _export_own_values(self):
        """{(section, option): text} for the values Klipper keeps (_BT_EXPORT_SAVED_CONFIG)
        that printer.cfg's own text defines and wins with: where `move_saved_option` puts
        them, so the SAVE_CONFIG block alone doesn't have them. None as the text means the
        own line wins but is no value worth keeping (the add wizard's `z_offset: 0`), and the
        saved copy it overrides isn't either."""
        root = self.printer.get_start_args()['config_file']
        rkey = os.path.realpath(root)
        own = _bt_own_text(_bt_split_lines(self._cfg_read_text(root)))
        names = sorted({_bt_norm_name(m.group(1)) for m in
                        (_BT_ANY_HEADER_RE.match(line) for line in own) if m})
        pieces = list(self._walk_includes_ordered())
        out = {}
        for section in names:
            wanted = next((opts for rx, opts in _BT_EXPORT_SAVED_CONFIG
                           if rx.fullmatch(section)), ())
            for option in wanted:
                winner = None
                for path, _, lines in pieces:
                    at = _bt_klipper_option_defs(lines, section, option, strict=False)
                    if at:
                        winner = (path, lines[at[-1]])
                if winner is None or os.path.realpath(winner[0]) != rkey:
                    continue
                m = _BT_OPTCRE.match(_bt_klipper_cut(winner[1].rstrip('\r\n')).strip())
                value = m.group('value').strip() if m else ''
                if not value or value == 'watermark':
                    continue
                if option == 'z_offset' and _bt_import_saved_number(value, 0, 0) is not None:
                    value = None
                out[(section, option)] = value
        return out

    def _export_bundle(self, name=None):
        """The settings bundle (format 1) as plain JSON data. Everything is read from the
        files in Klipper's order, never from the live macro variables, so it shows what
        is configured, not what Klipper happened to load. A part that can't be read is
        left out and named in `problems`; the rest still exports."""
        problems = []

        def part(label, fn, default):
            try:
                return fn()
            except Exception as e:
                logging.exception("[BBox] settings export: %s failed", label)
                problems.append({'part': label, 'message': str(e)})
                return default

        pieces = part('config files', self._walk_includes_ordered, [])
        user_pieces = [p for p in pieces if not _bt_is_shipped_path(p[0])]
        variables, dock, offsets, sources, left_out, unreadable = part(
            'variables', lambda: self._export_variables(user_pieces),
            ({}, {}, {}, {}, {}, []))
        saved, saved_left_out, saved_path, saved_text = part(
            'saved variables', self._export_saved_variables, ({}, [], None, None))
        tree = part('include tree', self._walk_includes, [])
        modules = {}
        for mid, spec in _BT_MODULES.items():
            base = os.path.basename(spec['file'])
            hits = [self._cfg_rel_link(p) for p in tree if os.path.basename(p) == base]
            modules[mid] = {'included': bool(hits), 'file': hits[0] if hits else None}

        def bypass_block():
            lines = _bt_split_lines(self._cfg_read_text(self._bt_customize_path()))
            return {'block': _bt_bypass_block(lines) is not None}

        def klipper_saved():
            lines = _bt_split_lines(self._cfg_read_text(
                self.printer.get_start_args()['config_file']))
            record = _bt_saved_config_record(_bt_parse_save_config(lines))
            for (section, option), value in self._export_own_values().items():
                if value is None:
                    record.get(section, {}).pop(option, None)
                    if not record.get(section, True):
                        del record[section]
                else:
                    record.setdefault(section, {})[option] = value
            return record

        x_locs = dock.get('x_locs')
        bundle = {
            'format': BT_SETTINGS_EXPORT_FORMAT,
            'created': _bt_export_time(),
            'printer': name or socket.gethostname(),
            'tool_count': len(x_locs) if isinstance(x_locs, list) else None,
            'variables': variables,
            'dock': dock,
            'offsets': dict(sorted(offsets.items(), key=lambda kv: self._natural_key(kv[0]))),
            'tools': part('tools', self._setup_tools, []),
            'fans': part('fans', self._setup_fans, []),
            'sensor_bypass': part('sensor bypass', bypass_block, None),
            'modules': modules,
            'sections': part('sections', lambda: self._export_sections(user_pieces), {}),
            'saved_variables': saved,
            'klipper_saved': part('klipper saved values', klipper_saved, {}),
            'eddy_coil': part('eddy coil', lambda: self._export_eddy_coil(user_pieces), None),
            'sources': sources,
            'left_out': {'variables': left_out, 'saved_variables': saved_left_out,
                         'unreadable': unreadable},
        }
        bundle['raw'] = part('raw copies', lambda: self._export_raw(
            saved_path, saved_text, problems), {})
        bundle['problems'] = problems
        return bundle

    def _export_path(self):
        return os.path.join(self._cfg_dir(), 'bt_config', BT_SETTINGS_EXPORT_FILE)

    def BT_EXPORT_SETTINGS(self, gcmd):
        """Write every user-chosen BBox setting to bt_config/bt_settings_export.json: the
        values (to restore from after a reset) plus verbatim copies of the files (to read).
        Changes no config. One file, overwritten each time. Usage:
        BT_EXPORT_SETTINGS [NAME=<printer name>]"""
        try:
            bundle = self._export_bundle(gcmd.get('NAME', None))
            path = self._export_path()
            os.makedirs(os.path.dirname(path), exist_ok=True)
            self._cfg_write_text(path, json.dumps(bundle, indent=2) + '\n')
        except (BTConfigError, OSError) as e:
            raise gcmd.error("BT_EXPORT_SETTINGS failed: %s" % (e,))
        rel = self._cfg_rel_link(path)
        count = sum(len(v) for v in bundle['variables'].values())
        lines = ["[BBOX] Exported settings to %s (Moonraker: config/%s)." % (rel, rel),
                 "  %d setting(s), %d dock value(s), %d offset value(s), %d tool(s), "
                 "%d fan(s), %d saved variable(s)." % (
                     count, len(bundle['dock']), len(bundle['offsets']),
                     len(bundle['tools']), len(bundle['fans']),
                     len(bundle['saved_variables']))]
        left = bundle['left_out']
        names = sorted(n for v in left['variables'].values() for n in v) + left['saved_variables']
        if names or left['unreadable']:
            lines.append("  Not exported (only in the raw copies): %s." % ', '.join(
                names + ['%s.%s (%s)' % (u['macro'], u['name'], u['reason'])
                         for u in left['unreadable']]))
        for p in bundle['problems']:
            lines.append("  PROBLEM (%s): %s" % (p['part'], p['message']))
        gcmd.respond_info("\n".join(lines))
        return bundle

    # --- BT_IMPORT_SETTINGS -------------------------------------------------------------
    #
    # Replays a BT_EXPORT_SETTINGS bundle onto this printer's files through the writer's
    # own transaction (_cfg_apply), so the rollback manifest, the write checks and the
    # restart prompt all apply. The bundle is cut into small "items" (one setting, one
    # tool, one section). Each item is tried against the files with a dry run; the ones
    # the target refuses are reported with the reason and left out, and everything the
    # target accepts is written in ONE all-or-nothing transaction. `raw` and anything not
    # in the allow-lists is never read.

    def _import_load(self, name):
        """The bundle (a dict of format 1) from FILE=. A relative name is read from the
        config folder; a file outside it is refused."""
        base = os.path.realpath(self._cfg_dir())
        path = self._export_path() if not name else os.path.join(
            base, os.path.expanduser(str(name)))
        real = os.path.realpath(path)
        try:
            inside = os.path.commonpath([real, base]) == base
        except ValueError:
            inside = False
        if not inside:
            raise BTConfigError("FILE must be inside the config folder (%s)." % (base,))
        if not os.path.isfile(real):
            raise BTConfigError("%s not found. Copy the exported bundle into the config "
                                "folder first." % (os.path.relpath(real, base),))
        if os.path.getsize(real) > BT_IMPORT_MAX_BYTES:
            raise BTConfigError("%s is too large to be a settings bundle."
                                % (os.path.basename(real),))
        try:
            with open(real, 'r', encoding='utf-8') as f:
                bundle = json.load(f)
        except (OSError, ValueError, RecursionError) as e:
            raise BTConfigError("%s can't be read as a settings bundle (%s)."
                                % (os.path.basename(real), type(e).__name__))
        if not isinstance(bundle, dict):
            raise BTConfigError("%s is not a settings bundle." % (os.path.basename(real),))
        fmt = bundle.get('format')
        if type(fmt) is not int or fmt != BT_SETTINGS_EXPORT_FORMAT:
            raise BTConfigError(
                "this bundle is format %s; this version of BBox Launchpad reads format %d only. Export "
                "it again from a printer running the same version." % (
                    repr(fmt)[:20], BT_SETTINGS_EXPORT_FORMAT))
        return bundle

    def _import_items(self, bundle, parts):
        """([item], [(label, reason)], [note]) for the bundle: the writer ops grouped so each
        item can be refused on its own, what can't be replayed at all, and what the person
        should know. An item is {'part', 'label', 'ops', 'chain'?, 'tool'?}. Nothing is
        written and no file is changed here. An item may also carry 't0_holds' (T0's present
        pins, on T0's own item) or 'pins' (the pins an edited tool moves to)."""
        items, skipped, notes = [], [], []

        def add(part, label, ops, **extra):
            items.append(dict(part=part, label=label, ops=ops, **extra))

        def mapping(key):
            value = bundle.get(key)
            return value if isinstance(value, dict) else {}

        def sequence(key):
            value = bundle.get(key)
            return [v for v in value if isinstance(v, dict)] if isinstance(value, list) else []

        modules = mapping('modules')
        module_on = {mid: isinstance(modules.get(mid), dict) and
                     modules[mid].get('included') is True for mid in _BT_MODULES}

        if 'modules' in parts:
            for mid in _BT_MODULES:
                if module_on[mid]:
                    add('modules', 'module %s' % mid,
                        [{'op': 'module', 'id': mid, 'enable': True}], module=mid)
            for mid in modules:
                if mid not in _BT_MODULES:
                    skipped.append(('module %s' % (mid,), "this version doesn't know that module"))

        if 'tools' in parts:
            try:
                have = {t['tool']: t for t in self._setup_tools()}
            except Exception as e:
                have = {}
                skipped.append(('tools', "this printer's tools can't be read (%s)" % (e,)))
            numbered = sorted(n for n in have if n >= 1)
            next_n = numbered[-1] + 1 if numbered else 1
            for t in sorted(sequence('tools'), key=lambda t: t.get('tool')
                            if isinstance(t.get('tool'), int) else 0):
                n = t.get('tool')
                if isinstance(n, bool) or not isinstance(n, int):
                    skipped.append(('a tool entry', "it has no tool number"))
                    continue
                label = 'T%d' % n
                heater, sensor = t.get('heater_pin'), t.get('sensor_pin')
                sensor_type = t.get('sensor_type')
                if n == 0:
                    # The user's own [extruder]: only its wiring is restored, as overrides.
                    # Tool 0 sorts first, so its old pins are free before a later tool
                    # takes them.
                    mine = have.get(0)
                    if mine is None:
                        skipped.append((label, "this printer has no [extruder] to restore "
                                               "its wiring onto"))
                        continue
                    ops = {k: v for k, v in (('heater_pin', heater), ('sensor_pin', sensor),
                                             ('sensor_type', sensor_type))
                           if v is not None and not _bt_wiring_same(k, mine.get(k), v)}
                    if ops:
                        add('tools', label, [dict(op='edit_tool', tool=0, **ops)],
                            t0_holds={_bt_pin_key(mine[k])
                                      for k in ('heater_pin', 'sensor_pin') if mine.get(k)})
                    continue
                if not heater or not sensor:
                    skipped.append((label, "the bundle has no heater or sensor pin for it"))
                    continue
                if n in have:
                    ops = {k: v for k, v in (('heater_pin', heater), ('sensor_pin', sensor),
                                             ('sensor_type', sensor_type))
                           if v is not None and not _bt_wiring_same(k, have[n].get(k), v)}
                    if ops:
                        add('tools', label, [dict(op='edit_tool', tool=n, **ops)],
                            pins={_bt_pin_key(v) for k, v in ops.items() if k != 'sensor_type'})
                elif n == next_n:
                    op = {'op': 'add_tool', 'heater_pin': heater, 'sensor_pin': sensor}
                    if sensor_type:
                        op['sensor_type'] = sensor_type
                    add('tools', label, [op], chain='add_tool', tool=n)
                    next_n += 1
                else:
                    skipped.append((label, "T%d can't be added before T%d exists"
                                    % (n, next_n)))

        if 'fans' in parts:
            for f in sequence('fans'):
                fname = f.get('name')
                if not isinstance(fname, str) or not fname.startswith('heater_fan bt_'):
                    skipped.append((str(fname), "not a BBox Launchpad fan"))
                    continue
                if f.get('managed') is not True or f.get('has_heater'):
                    notes.append("[%s] was defined by hand on the source printer (%s); it is "
                                 "not restored." % (fname, f.get('file')))
                    continue
                try:
                    norm, spec = _bt_match_section(fname)
                except BTConfigError as e:
                    skipped.append((fname, str(e)))
                    continue
                opts = {k: _bt_import_option_value(spec['options'][k], f[k])
                        for k in spec['options'] if f.get(k) is not None}
                add('fans', '[%s]' % norm, [{'op': 'section', 'name': norm, 'options': opts}])

        if 'sections' in parts:
            for sname, info in mapping('sections').items():
                if not isinstance(info, dict) or not isinstance(info.get('options'), dict):
                    skipped.append(('[%s]' % (sname,), "its entry is malformed"))
                    continue
                if not (info.get('owned') is True or _bt_import_is_bbox_file(info.get('file'))):
                    notes.append("[%s] was defined in %s on the source printer, which is the "
                                 "printer's own file; it is not restored." % (
                                     sname, info.get('file')))
                    continue
                try:
                    norm, spec = _bt_match_section(sname)
                except BTConfigError as e:
                    skipped.append(('[%s]' % (sname,), str(e)))
                    continue
                opts = {k: _bt_import_option_value(spec['options'].get(k), v)
                        for k, v in info['options'].items()}
                add('sections', '[%s]' % norm, [{'op': 'section', 'name': norm, 'options': opts}])

        dock = mapping('dock')
        if 'dock' in parts:
            for key in ('x_locs', 'dock_y'):
                if key in dock:
                    add('dock', key, [{'op': 'dock', 'values': {key: dock[key]}}])

        if 'offsets' in parts:
            for key, value in mapping('offsets').items():
                add('offsets', key, [{'op': 'tool_offsets', 'values': {key: value}}])

        if 'variables' in parts:
            by_macro = {spec['vars']: mid for mid, spec in _BT_MODULES.items() if spec['vars']}
            for macro, values in mapping('variables').items():
                if not isinstance(values, dict):
                    skipped.append((str(macro), "its entry is malformed"))
                    continue
                mid = by_macro.get(macro)
                cross = []
                for name, value in values.items():
                    label = '%s.%s' % (macro, name)
                    if macro == _BT_V and name in _BT_RETIRED_VARS:
                        notes.append(_BT_RETIRED_VAR_NOTE)
                        continue
                    if (macro, name) not in _BT_CONFIG_VARS:
                        skipped.append((label, "not a setting this version can write"))
                        continue
                    if mid is not None and not module_on[mid]:
                        skipped.append((label, "the %s module is off in the bundle" % mid))
                        continue
                    if (macro, name) == (_BT_V, 'z_switch_mode') \
                            and value == _BT_Z_SWITCH_OLD_ON:
                        value = BT_Z_SWITCH_ON          # the old spelling of the same mode
                    op = {'op': 'var', 'macro': macro, 'name': name, 'value': value}
                    if macro == _BT_V and name in _BT_IMPORT_CROSS_FIELDS:
                        cross.append(op)
                    else:
                        add('variables', label, [op], needs_module=mid)
                if cross:
                    add('variables', 'dock handling (%s)' % ', '.join(o['name'] for o in cross),
                        cross)

        if 'bypass' in parts and mapping('sensor_bypass').get('block') is True:
            add('bypass', 'sensor bypass', [{'op': 'sensor_bypass', 'enable': True}])

        coil = bundle.get('eddy_coil')
        if isinstance(coil, dict) and coil:
            notes.append("The eddy coil location (%s) is not restored here: set it with "
                         "BT_EDDY_SAVE_COIL_LOCATION PERSIST=1 once the eddy module is on."
                         % ', '.join('%s=%s' % kv for kv in sorted(coil.items())))
        left = mapping('left_out').get('variables')
        if isinstance(left, dict) and any(left.values()):
            notes.append("The bundle says these settings were not exported (export again "
                         "from a printer running this version to include them): %s." % (
                             ', '.join('%s.%s' % (m, n) for m, names in sorted(left.items())
                                       if isinstance(names, list) for n in names)))
        return items, skipped, notes

    def _module_in_tree(self, mid):
        """True when some file of the include tree already pulls module `mid` in."""
        base = os.path.basename(_BT_MODULES[mid]['file'])
        return any(os.path.basename(p) == base for p in self._walk_includes())

    def _import_partition(self, items):
        """(accepted, [(item, reason)]): the items the files take (see _import_judge) and
        that, taken together, leave no pin Klipper would refuse. Pins are judged on the
        whole accepted set, since tools that swap pins only make sense together; the item
        that brings in a refused pin is then left out and the rest judged again."""
        if not items:
            return [], []

        def verify(group):
            self._cfg_apply({'label': 'Import trial',
                             'ops': [op for it in group for op in it['ops']]},
                            dry_run=True, trial=True)

        # The common case: the target takes everything. One dry run says so, and costs one
        # pass over the files (a Pi would block Klipper's reactor for seconds otherwise).
        try:
            verify(items)
            return list(items), []
        except BTConfigError:
            pass
        banned = {}                 # id(item) -> why the accepted set can't hold it
        while True:
            accepted, refused = self._import_judge(items, banned)
            if not accepted:
                return accepted, refused
            try:
                verify(accepted)
                return accepted, refused
            except BTPinConflict as e:
                culprit = self._import_pin_culprit(accepted, e)
                if culprit is None:
                    raise
                banned[id(culprit)] = str(e)

    @staticmethod
    def _import_pin_culprit(accepted, conflict):
        """The accepted item that writes a section of `conflict` (the section being newly
        written first), else the last module turned on, else None."""
        def writes(item):
            out = set()
            for op in item['ops']:
                if op['op'] == 'add_tool':
                    out.add('extruder%d' % item['tool'])
                elif op['op'] == 'edit_tool':
                    out.add('extruder%d' % op['tool'] if op['tool'] else 'extruder')
                elif op['op'] == 'section':
                    out.add(_bt_norm_name(op['name']))
            return out

        for section in conflict.sections:
            for item in reversed(accepted):
                if section in writes(item):
                    return item
        return next((i for i in reversed(accepted) if i.get('module')), None)

    def _import_judge(self, items, banned):
        """(accepted, [(item, reason)]): the items the files take, judged with dry runs
        against everything accepted before them, so an item is judged as it will be written.
        `banned` ({id(item): reason}) are refused outright; pins are not looked at here.
        An item that follows a refused one of the same chain is refused too (tools are
        numbered in order; a gap would renumber the rest). When T0's new pins are refused,
        no tool is added and none is moved onto a pin T0 still holds (two tools on one pin
        stop Klipper), and a variable of a module that isn't on, and can't be turned on, is
        never written (it would define a macro with no `gcode:`, which stops Klipper)."""
        def attempt(group):
            self._cfg_apply({'label': 'Import trial',
                             'ops': [op for it in group for op in it['ops']]},
                            dry_run=True, trial=True, check_pins=False)

        accepted, refused, broken = [], [], {}
        held = set()                # pins T0 keeps because its change was refused

        def refuse(item, why):
            refused.append((item, why))
            if item.get('chain'):
                broken.setdefault(item['chain'], "an earlier item of the same kind was refused")
            if 't0_holds' in item:
                held.update(item['t0_holds'])
                broken.setdefault('add_tool', "T0's new pins were refused, and this tool could "
                                              "need a pin T0 still holds")

        def settle(group):
            """Accept what can be accepted of `group`, in order. A group the files refuse is
            split in two and each half settled in turn: k refusals among n items cost about
            k * log(n) dry runs, not n."""
            usable, pending_modules = [], set()
            for it in group:
                need = it.get('needs_module')
                if id(it) in banned:
                    refuse(it, banned[id(it)])
                elif it.get('chain') in broken:
                    refused.append((it, broken[it['chain']]))
                elif held & it.get('pins', set()):
                    refuse(it, "it uses a pin T0 still holds, because T0's change was refused")
                elif need and need not in pending_modules \
                        and not any(i.get('module') == need for i in accepted) \
                        and not self._module_in_tree(need):
                    refused.append((it, "the %s module is not on, and could not be turned "
                                        "on" % need))
                else:
                    usable.append(it)
                    if it.get('module'):
                        pending_modules.add(it['module'])
            if not usable:
                return
            try:
                attempt(accepted + usable)
            except BTConfigError as e:
                if len(usable) == 1:
                    refuse(usable[0], str(e))
                    return
                half = len(usable) // 2
                settle(usable[:half])
                settle(usable[half:])
                return
            accepted.extend(usable)

        settle(items)
        return accepted, refused

    def _import_saved_plan(self, bundle, parts):
        """({key: VALUE text} to write with SAVE_VARIABLE, [(label, reason)] left out),
        comparing with what the printer's save_variables file holds so a no-op isn't
        listed. Nothing is written."""
        if 'saved_variables' not in parts:
            return {}, []
        values = bundle.get('saved_variables')
        if not isinstance(values, dict):
            return {}, []
        sv = self.printer.lookup_object('save_variables', None)
        try:
            current = dict(sv.allVariables) if sv is not None else {}
        except Exception:
            current = {}
        todo, skipped = {}, []
        for key, value in values.items():
            ok, text = _bt_import_saved_value(key, value)
            if not ok:
                skipped.append((str(key), text))
            elif key not in current or current[key] != value:
                todo[key] = text
        return todo, skipped

    def _import_saved_conflict(self, section, option):
        """The file (other than printer.cfg itself) that defines [section] option, which
        SAVE_CONFIG would refuse to override, named as written in the config; None when there
        is none. Options are looked for as Klipper reads them (any case, indented), the same
        reader as the move and the step-1 scan, so the three always agree."""
        root = os.path.realpath(self.printer.get_start_args()['config_file'])
        for path in self._walk_includes():
            if os.path.realpath(path) == root:
                continue
            try:
                lines = _bt_split_lines(self._cfg_read_text(path))
                held = _bt_klipper_option_defs(lines, section, option, strict=False)
            except BTConfigError:
                held = [0]
            if held:
                return self._cfg_rel_link(path)
        return None

    def _include_definition_wins(self, section, option, root_key):
        """True when the LAST definition of [section] option, in the order Klipper reads the
        files, is in an included file and not in printer.cfg (`root_key` is its realpath).
        Read as Klipper reads options (_bt_klipper_option_defs)."""
        winner = None
        for path, _, lines in self._walk_includes_ordered():
            if _bt_klipper_option_defs(lines, section, option, strict=False):
                winner = os.path.realpath(path)
        return winner is not None and winner != root_key

    @staticmethod
    def _import_move_ops(pairs):
        """The `move_saved_option` ops that put the bundle's values (section, option, text)
        into printer.cfg's own text. `replace` makes the bundle's value the live one even
        when printer.cfg or the SAVE_CONFIG block holds another."""
        ops = []
        for section, option, text in pairs:
            value = text if option == 'control' else float(text)
            ops.append({'op': 'move_saved_option', 'section': section, 'option': option,
                        'value': value, 'replace': True})
        return ops

    def _import_klipper_plan(self, bundle, wanted, accepted):
        """(entries, notes, skipped) for the values Klipper keeps in the SAVE_CONFIG block
        (z_offset, position_endstop, PID). Returns (entries, notes, skipped, moves). Each
        entry is (kind, label, [(section, option, text)]) for values to stage with
        configfile.set; `moves` holds {'kind', 'label', 'pairs', 'ops'} for values an included
        file defines (SAVE_CONFIG refuses those): the ops are `move_saved_option` ops for the
        same all-or-nothing write as the rest of the import. An option is moved only when an
        include defines it; the others of the same entry are staged as before. PID is never
        applied to the heated bed (the export keeps a copy for reference), nor to a heater
        running watermark control. `skipped` names a kind the target can't take, with the
        reason. Without APPLY_SAVED they are only
        reported."""
        saved = bundle.get('klipper_saved')
        saved = saved if isinstance(saved, dict) else {}

        def sect(name):
            value = saved.get(name)
            return value if isinstance(value, dict) else {}
        entries, notes, skipped, moves = [], [], [], []
        if not saved:
            return entries, notes, skipped, moves
        if not wanted:
            names = [n for n, present in (
                ('z_offset', 'probe' in saved),
                ('position_endstop', 'stepper_z' in saved),
                ('PID', any(_BT_IMPORT_PID_EXTRUDER_RE.fullmatch(s) for s in saved)))
                if present]
            if names:
                notes.append("Values Klipper keeps itself are NOT applied (%s). Re-run with "
                             "APPLY_SAVED=all (or a list of: %s) to stage them, or calibrate "
                             "again." % (', '.join(names), ', '.join(BT_IMPORT_SAVED_KINDS)))
            return entries, notes, skipped, moves
        try:
            have_tools = {t['tool'] for t in self._setup_tools()}
        except Exception:
            have_tools = set()
        have_tools |= {i['tool'] for i in accepted if i.get('tool') is not None}
        probe_in_files = any(i['part'] == 'sections' and i['label'] == '[probe]'
                             for i in accepted)
        if not probe_in_files:
            try:
                probe_in_files = bool(self._probe_definitions())
            except Exception:
                probe_in_files = False

        def place(kind, label, pairs):
            """Stage what no include defines; move what one does. An include's definition
            makes SAVE_CONFIG refuse, so the value is written into printer.cfg's own text and
            the include's copy is turned off (the same write as the rest of the import). If
            that cannot be done for one option, the whole entry is skipped: a PID with half
            its values moved is worse than none."""
            stage, move, where = [], [], {}
            for section, option, text in pairs:
                found = self._import_saved_conflict(section, option)
                if found:
                    move.append((section, option, text))
                    where[(section, option)] = found
                else:
                    stage.append((section, option, text))
            if move:
                ops = self._import_move_ops(move)
                try:
                    self._cfg_apply({'label': 'Import settings', 'ops': ops}, dry_run=True,
                                    trial=True)
                except BTConfigError as e:
                    section, option, _ = move[0]
                    skipped.append((label, "[%s] %s is set in %s, and SAVE_CONFIG refuses an "
                                           "option an included file defines. BBox Launchpad could not "
                                           "move it: %s" % (section, option,
                                                            where[(section, option)], e)))
                    return
                moves.append({'kind': kind, 'label': label, 'pairs': move, 'ops': ops})
            if stage:
                entries.append((kind, label, stage))

        if 'z_offset' in wanted and 'probe' in saved:
            value = _bt_import_saved_number(sect('probe').get('z_offset'), -10, 10)
            if value is None:
                skipped.append(('z_offset', "the bundle's value is missing or not a sane number"))
            elif not probe_in_files:
                skipped.append(('z_offset', "this printer has no [probe] defined: a saved "
                                            "z_offset alone would stop Klipper"))
            else:
                place('z_offset', 'z_offset', [('probe', 'z_offset', '%.3f' % value)])
        if 'position_endstop' in wanted and 'stepper_z' in saved:
            z = self._settings_config().get('stepper_z', {}) or {}
            try:
                low, high = float(z['position_min']), float(z['position_max'])
            except (KeyError, TypeError, ValueError):
                low = high = None
            value = _bt_import_saved_number(
                sect('stepper_z').get('position_endstop'),
                low if low is not None else float('-inf'),
                high if high is not None else float('inf'))
            if low is None:
                skipped.append(('position_endstop', "[stepper_z] limits can't be read"))
            elif value is None:
                skipped.append(('position_endstop', "the bundle's value is missing or outside "
                                                    "Z travel (%s to %s)"
                                % (_bt_fmt_num(low), _bt_fmt_num(high))))
            elif self._z_homes_to() != 'max':
                skipped.append(('position_endstop', "Z doesn't home to a max endstop on this "
                                                    "printer"))
            else:
                place('position_endstop', 'position_endstop',
                      [('stepper_z', 'position_endstop', '%.3f' % value)])
        if 'pid' in wanted:
            for section in sorted(saved, key=self._natural_key):
                if section == 'heater_bed':
                    skipped.append(('pid heater_bed', "BBox Launchpad doesn't change the heated bed"))
                    continue
                if not _BT_IMPORT_PID_EXTRUDER_RE.fullmatch(section):
                    continue
                opts = sect(section)
                label = 'pid %s' % section
                n = _bt_tool_of_section(section)
                exists = n in have_tools or (n == 0)
                if not exists:
                    skipped.append((label, "[%s] isn't defined on this printer" % section))
                    continue
                values = {k: _bt_import_saved_number(opts.get(k), 0, BT_PID_MAX)
                          for k in _BT_IMPORT_PID_OPTIONS}
                if opts.get('control') not in _BT_IMPORT_PID_CONTROLS \
                        or any(v is None for v in values.values()):
                    skipped.append((label, "the bundle's PID values are missing or not sane"))
                    continue
                if self._runs_watermark(section):
                    skipped.append((label, "[%s] is on watermark control, which BBox Launchpad leaves "
                                           "alone" % section))
                    continue
                pairs = [(section, 'control', opts['control'])] + [
                    (section, k, '%.3f' % values[k]) for k in _BT_IMPORT_PID_OPTIONS]
                place('pid', label, pairs)
        return entries, notes, skipped, moves

    def _import_settings(self, bundle, parts=None, apply_saved=(), dry_run=False):
        """Everything BT_IMPORT_SETTINGS does, minus the gcode plumbing. Returns a dict:
        applied (the writer's `changed` list, without the moved values), moved (the
        writer's entries for values moved out of an include into printer.cfg, each with the
        lines it turned off and the line it wrote), refused [(label, reason)], notes, saved
        (SAVE_VARIABLE keys written or, on a dry run, that would be), staged (the Klipper
        values staged for SAVE_CONFIG), result (the writer's result or preview) and
        label. Raises BTConfigError, with nothing written, when the bundle can't be read or
        a print is running."""
        if self._print_active():
            raise BTConfigError("not during a print.")
        parts = set(BT_IMPORT_PARTS) if parts is None else set(parts)
        items, pre_skipped, notes = self._import_items(bundle, parts)
        accepted, refused = self._import_partition(items)
        refused = [(it['label'], why) for it, why in refused]
        ops = [op for it in accepted for op in it['ops']]
        if any(it.get('chain') == 'add_tool' for it in accepted):
            notes.append("Restored tools start with sensor protection OFF (the temporary "
                         "min_temp line). Run the heater test for each one (Setup > Hotend "
                         "Tools, or BT_HEATER_TEST TOOL=<n>) once restarted.")
        printer_name = bundle.get('printer')
        label = ''.join(c for c in 'Import settings%s' % (
            ' from %s' % printer_name if isinstance(printer_name, str) else '')
            if c.isprintable())[:60]
        todo, saved_skipped = self._import_saved_plan(bundle, parts)
        # Planned before anything is written, so a dry run and a real run see the same files.
        entries, klipper_notes, klipper_skipped, moves = self._import_klipper_plan(
            bundle, set(apply_saved), accepted)
        result = None
        move_ops = [op for m in moves for op in m['ops']]
        if ops or move_ops:
            # Values moved out of an include go through the same all-or-nothing write.
            result = self._cfg_apply({'label': label, 'ops': ops + move_ops}, dry_run=dry_run)
        changed = (result or {}).get('changed', [])
        moved = [c for c in changed if c['op'] == 'move_saved_option']
        applied = [c for c in changed if c['op'] != 'move_saved_option']
        if any(c['op'] == 'edit_tool' and c.get('tool') == 0 for c in changed):
            notes.append(
                "T0's wiring %s, so the sensor bypass %s: its new sensor may not be "
                "connected, and Klipper would shut down on it. Sensor protection is off for "
                "T0 and every tool without its own min_temp, and prints are refused. After "
                "the restart run T0's heater test "
                "(BT_HEATER_TEST TOOL=0), check the other sensors, then turn the bypass off "
                "(Setup > Hotend Tools, or BT_SENSOR_BYPASS ENABLE=0)."
                % (('would change', 'would be on') if dry_run else ('was changed', 'is on')))
        saved_done, staged = [], []
        if not dry_run:
            for key, text in todo.items():
                self.gcode.run_script_from_command(
                    "SAVE_VARIABLE VARIABLE=%s VALUE=%s" % (key, text))
                saved_done.append(key)
            if entries:
                configfile = self.printer.lookup_object('configfile')
                for kind, elabel, pairs in entries:
                    for section, option, text in pairs:
                        configfile.set(section, option, text)
                    staged.append(elabel)
        return {'label': label, 'result': result, 'dry_run': dry_run,
                'applied': applied, 'moved': moved,
                'refused': pre_skipped + refused + [(k, w) for k, w in saved_skipped]
                           + klipper_skipped,
                'notes': notes + klipper_notes,
                'saved': sorted(todo) if dry_run else saved_done,
                'staged': [e[1] for e in entries] if dry_run else staged,
                'staged_pairs': [p for e in entries for p in e[2]]}

    def BT_IMPORT_SETTINGS(self, gcmd):
        """Restore the settings of a BT_EXPORT_SETTINGS bundle onto this printer. Usage:
        BT_IMPORT_SETTINGS [FILE=<bundle, default bt_config/bt_settings_export.json>]
        [DRY_RUN=1] [SECTIONS=<parts>] [APPLY_SAVED=all|z_offset,position_endstop,pid]
        Everything the files accept is written in one all-or-nothing change; what they
        refuse is listed with the reason. DRY_RUN=1 changes nothing. Klipper's own saved
        values (z_offset, position_endstop, PID) are applied only when APPLY_SAVED is given.
        Staged ones are kept with SAVE_CONFIG. One an included file defines (SAVE_CONFIG
        refuses those) is moved instead: written into printer.cfg's own text and turned off in
        the include, in the same all-or-nothing change, so no SAVE_CONFIG is needed for it and
        a RESTART keeps it. Needs a restart; not during a print."""
        cmd = 'BT_IMPORT_SETTINGS'
        dry_run = gcmd.get_int('DRY_RUN', 0) != 0
        try:
            parts = _bt_import_parts(gcmd.get('SECTIONS', None))
            wanted = _bt_import_apply_saved(gcmd.get('APPLY_SAVED', None))
            bundle = self._import_load(gcmd.get('FILE', None))
            out = self._import_settings(bundle, parts, wanted, dry_run)
        except BTConfigError as e:
            raise gcmd.error("%s refused: %s" % (cmd, e))
        except OSError as e:
            raise gcmd.error("%s failed: %s" % (cmd, e))
        lines = ["[BBOX] %s '%s'%s:" % ('Preview of' if dry_run else 'Imported', out['label'],
                                        ' (nothing was written)' if dry_run else '')]
        applied, moved = out['applied'], out['moved']
        if applied:
            for c in applied:
                shown = c['shown'] if 'shown' in c else _bt_format_literal(c['value'])
                lines.append("  %s = %s  (%s)" % (c['name'], shown, c['file']))
        elif not moved:
            lines.append("  Nothing to change: the files already hold what the bundle has.")
        if moved:
            lines.append("  %s printer.cfg (an included file defines these, so SAVE_CONFIG would "
                         "refuse them; no SAVE_CONFIG is needed for these, and a RESTART keeps "
                         "them):" % ('Would move into' if dry_run else 'Moved into'))
            for c in moved:
                lines.append("    %s = %s" % (c['name'], c['shown']))
                for old in c['commented']:
                    lines.append("      turned off: %s line %d: %s" % (
                        old['file'], old['line'], old['text']))
                if c.get('stub'):
                    lines.append("      added to %s: %s" % (c['stub']['file'], c['stub']['text']))
        if out['saved']:
            lines.append("  Saved variables %s: %s." % (
                'that would be written' if dry_run else 'written', ', '.join(out['saved'])))
        if out['staged']:
            lines.append("  Klipper values %s: %s. Run SAVE_CONFIG to keep them (it restarts "
                         "Klipper); RESTART alone drops them." % (
                             'that would be staged' if dry_run else 'staged',
                             ', '.join(out['staged'])))
        if out['refused']:
            lines.append("  NOT restored (%d):" % len(out['refused']))
            for what, why in out['refused']:
                lines.append("    %s: %s" % (what, why))
        for note in out['notes']:
            lines.append("  Note: %s" % (note,))
        if (applied or moved) and any(c.get('restart') for c in applied + moved) \
                and not dry_run:
            lines.append("  A restart is needed for this to take effect (RESTART, or "
                         "SAVE_CONFIG if values were staged).")
        gcmd.respond_info("\n".join(lines))
        return out

    def BT_CALIBRATE_DOCK(self, gcmd):
        """
        Capture dock bay position (X per-tool, Y global) with the toolhead pushed
        by hand into the bay (METHOD=PUSH, the default).

        Workflow:
          1. M84                          (disable motors)
          2. Push carriage to dock bay N  (physically position it)
          3. BT_CALIBRATE_DOCK TOOL=N   (runs this command)

        BBox records every stepper's MCU step count, pulls straight out of the
        dock by dock_safe_y, runs the printer's own G28, then converts the
        recorded step counts into homed coordinates. Homing never changes the
        step count, so the count taken in the dock is still the dock's position
        once the real endstops have defined the frame. This works whichever side
        the X/Y endstops are on, whichever side the docks are on, and on CoreXY
        or cartesian kinematics.

        When the motors re-energize they can pull the carriage up to about two
        full steps (about 0.4mm on 20T GT2). That is unchanged from the earlier
        probing method, which also started from a hand-pushed position.

        Results are written directly into bt_customize.cfg's variable_x_locs /
        variable_dock_y lines (written atomically), which
        Klipper re-reads on the next restart — no variables.cfg involved.

        Optional:
          TEST=1        — display computed positions only, skip saving.
          AUTO=1,2,4    — comma-separated tool indices to also update, assuming
                           dock bays are spaced evenly dock_pitch_x mm apart
                           (signed; default 30) from TOOL's measured position.
                           TOOL itself is ignored if listed.
          METHOD=JOG    — method A: X and Y must already be homed; jog the
                           toolhead with its tool into the bay, then run this.
                           BBox only reads the position (no motion at all).
          METHOD=PUSH   — method B (the default), described above.
        """
        tool      = gcmd.get_int('TOOL', minval=0)
        test_mode = gcmd.get_int('TEST', 0) != 0

        # An earlier run's Y-limit suggestion is stale the moment another run starts.
        if (getattr(self, '_setup_status', None) or {}).get('dock_y_limit'):
            self._setup_set(dock_y_limit={})

        method = str(gcmd.get('METHOD', 'PUSH')).upper()
        if method not in ('PUSH', 'JOG'):
            raise gcmd.error(
                f"BT_CALIBRATE_DOCK: METHOD={method} is not valid (use PUSH or JOG).")

        self._require_dock_setup(gcmd, "BT_CALIBRATE_DOCK")

        x_locs = list(self.get_var('x_locs', []))
        num_tools = len(x_locs)
        if tool >= num_tools:
            raise gcmd.error(
                f"BT_CALIBRATE_DOCK: TOOL={tool} out of range (0-{num_tools - 1})")

        auto_tools = self._parse_tool_index_list(gcmd, 'AUTO', num_tools, exclude=tool)

        # Refuse before anything moves: a zero pitch would stack every AUTO bay on
        # TOOL's, and the carriage is about to be homed for nothing.
        pitch = float(self.get_var('dock_pitch_x', 30.0))
        if auto_tools and pitch == 0:
            raise gcmd.error(
                "BT_CALIBRATE_DOCK: AUTO= needs a non-zero dock_pitch_x (the signed X "
                "distance between neighboring bays); set it in bt_customize.cfg.")

        if method == 'JOG':
            dock_x, dock_y = self._measure_dock_jog(gcmd)
        else:
            dock_x, dock_y = self._measure_dock_push(gcmd)
        self._save_dock_measurement(gcmd, tool, auto_tools, dock_x, dock_y, test_mode)

    def _measure_dock_push(self, gcmd):
        """Method B: return (dock_x, dock_y) of a toolhead pushed by hand into a bay.

        Only step-count differences matter, so the made-up homed frame set below
        can be anywhere in range. Klipper's set_position and homing both preserve
        the MCU step count (they only move _mcu_position_offset), which is what
        lets counts recorded in the dock convert to real coordinates after G28.
        """
        # First, before the made-up homed frame below and before anything moves: the
        # printer's own G28 would start Y homing toward the docks, back into the bay.
        if self._y_homes_toward_docks():
            raise gcmd.error(
                "BT_CALIBRATE_DOCK: METHOD=PUSH backs out of the dock and then homes, "
                "which would drive the toolhead back into it. " +
                self._y_homing_explanation() + " Nothing was moved.")
        dock_safe_y = float(self.get_var('dock_safe_y', 0))
        if dock_safe_y == 0:
            raise gcmd.error("BT_CALIBRATE_DOCK: the dock entrance distance is zero, so "
                             "BBox Launchpad doesn't know which way to back out of the dock. Set it "
                             "on the Docks tab first.")
        if abs(dock_safe_y) >= self.y_max - self.y_min:
            raise gcmd.error("BT_CALIBRATE_DOCK: the dock entrance distance is larger "
                             "than the Y travel.")

        toolhead = self.printer.lookup_object('toolhead')
        kin = toolhead.get_kinematics()
        steppers = kin.get_steppers()

        # Any in-range frame will do. Start Y at the end opposite the back-out so
        # the back-out target stays in range.
        fx = (self.x_min + self.x_max) / 2.0
        fy = self.y_max if dock_safe_y < 0 else self.y_min
        fz = toolhead.get_position()[2]    # Reuse current Z (was valid before M84)
        self._set_position_homed(toolhead, [fx, fy, fz, 0.0])

        # Step counts at the docked position.
        saved = {s.get_name(): s.get_mcu_position() for s in steppers}

        try:
            # Pull straight out of the dock.
            toolhead.manual_move([None, fy + dock_safe_y, None, None],
                                 self.y_homing_speed)
            toolhead.wait_moves()

            # The printer's own homing, whatever its order.
            self.gcode.run_script_from_command("G28")
            toolhead.wait_moves()
        except Exception:
            # The homed position set above is made up. Klipper's G28 clears it when a
            # homing move fails, but not when the pull-out fails or the
            # [homing_override] gcode raises, so clear it here and let the original
            # error through, so no later move trusts that position.
            if not _bt_clear_homing_state(kin, 'xyz'):
                # An older Klipper: nothing can clear it from here, but the error that
                # got us here must still be the one the user sees.
                logging.warning("[BBox] dock calibration failed with the homed position "
                                "still set: this Klipper can't clear it (older than "
                                "2025-01-21). Home the printer again.")
            raise

        pos = kin.calc_position(
            {s.get_name(): s.mcu_to_commanded_position(saved[s.get_name()])
             for s in steppers})
        dock_x, dock_y = pos[0], pos[1]
        if self.x_min <= dock_x <= self.x_max and not (self.y_min <= dock_y <= self.y_max):
            near = self._dock_y_limit_suggestion(dock_y, dock_safe_y)
            if near is not None:
                self._setup_set(dock_y_limit=near)
                raise gcmd.error(
                    f"BT_CALIBRATE_DOCK: the dock is {near['past']:.2f} mm past the Y "
                    f"{'maximum' if near['option'] == 'position_max' else 'minimum'} "
                    f"([stepper_y] {near['option']}: {near['current']:g}); measured "
                    f"Y={dock_y:.2f}; nothing saved. Raise the limit to {near['suggested']:g} "
                    f"(the calibration dialog has an Adjust Y limit button) and calibrate "
                    f"again.")
        if not (self.x_min <= dock_x <= self.x_max and self.y_min <= dock_y <= self.y_max):
            raise gcmd.error(
                f"BT_CALIBRATE_DOCK: measured X={dock_x:.2f} Y={dock_y:.2f} is outside "
                f"the axis travel; nothing saved. The toolhead may have moved after the "
                f"motors were re-enabled.")
        return dock_x, dock_y

    def _dock_y_limit_suggestion(self, dock_y, dock_safe_y):
        """A measured dock Y just past the Y limit on the dock's own side: what to offer,
        else None. The dock side is the one `dock_safe_y` backs away from (negative: the dock
        is at the maximum end). Past the other end, or further than BT_DOCK_Y_OVERSHOOT_MAX,
        is no conservative limit, so nothing is offered. The suggestion is the dock Y plus
        BT_DOCK_Y_LIMIT_BUFFER, rounded outward to 0.1 mm so the buffer is never smaller."""
        if dock_safe_y < 0:
            option, current, past = 'position_max', self.y_max, dock_y - self.y_max
        else:
            option, current, past = 'position_min', self.y_min, self.y_min - dock_y
        if not (0 < past <= BT_DOCK_Y_OVERSHOOT_MAX):
            return None
        if option == 'position_max':
            suggested = math.ceil(round((dock_y + BT_DOCK_Y_LIMIT_BUFFER) * 10, 6)) / 10.0
        else:
            suggested = math.floor(round((dock_y - BT_DOCK_Y_LIMIT_BUFFER) * 10, 6)) / 10.0
        return {'option': option, 'current': current, 'measured': round(dock_y, 2),
                'past': round(past, 2), 'suggested': suggested}

    def _check_y_limit_widens(self, option, value):
        """Refuse a [stepper_y] limit that would narrow the loaded travel."""
        if _BT_Y_LIMIT_OPTIONS[option]:
            ok, loaded = value >= self.y_max, self.y_max
        else:
            ok, loaded = value <= self.y_min, self.y_min
        if not ok:
            raise BTConfigError(
                "[stepper_y] %s: BBox Launchpad only widens the Y limit. It is %g now and %g would "
                "narrow it." % (option, loaded, value))

    def _measure_dock_jog(self, gcmd):
        """Method A: return (dock_x, dock_y) of a toolhead the user jogged into a bay.

        No motion. X and Y must already be homed, since the position is only
        meaningful in the homed frame. toolhead.get_position() is the kinematic
        frame, so a tool gcode offset applied while jogging doesn't matter.
        """
        if not self._axes_homed('xy'):
            raise gcmd.error("BT_CALIBRATE_DOCK: METHOD=JOG needs X and Y homed. "
                             "Home them, jog the toolhead into the bay, then run it "
                             "again; nothing saved.")
        pos = self.printer.lookup_object('toolhead').get_position()
        return pos[0], pos[1]

    def _save_dock_measurement(self, gcmd, tool, auto_tools, dock_x, dock_y, test_mode):
        """Apply a measured (dock_x, dock_y) for TOOL, plus AUTO bays by dock_pitch_x."""
        x_locs = list(self.get_var('x_locs', []))
        pitch = float(self.get_var('dock_pitch_x', 30.0))

        # Compute TOOL's position, then any AUTO tools by dock_pitch_x-per-bay spacing.
        x_locs[tool] = round(dock_x, 2)
        for at in auto_tools:
            x_locs[at] = round(dock_x + pitch * (at - tool), 2)

        out_of_range = [at for at in auto_tools
                        if not (self.x_min <= x_locs[at] <= self.x_max)]

        if test_mode:
            auto_lines = "".join(
                f"\n  x_locs[{at}] = {x_locs[at]:.2f} mm  (AUTO)"
                + ("  ** outside X travel **" if at in out_of_range else "")
                for at in auto_tools)
            gcmd.respond_info(
                f"=== BT_CALIBRATE_DOCK TOOL={tool} [TEST — not saved] ===\n"
                f"  dock_x = {dock_x:.2f} mm\n"
                f"  dock_y = {dock_y:.2f} mm  (shared across all tools)"
                f"{auto_lines}\n"
                f"  current x_locs = {x_locs}"
            )
            return

        # A wrong sign or pitch would otherwise be written to bt_customize.cfg and
        # only show up as a crash into the dock; refuse with nothing saved.
        if out_of_range:
            bad = ", ".join(f"x_locs[{at}] = {x_locs[at]:.2f}" for at in out_of_range)
            raise gcmd.error(
                f"BT_CALIBRATE_DOCK: AUTO positions fall outside the X travel "
                f"({self.x_min} to {self.x_max}): {bad}. Check dock_pitch_x "
                f"({pitch}); nothing saved.")

        # Persist to bt_customize.cfg (single source of truth; no variables.cfg).
        x_locs_str = "[" + ", ".join(str(v) for v in x_locs) + "]"
        self._write_customize_updates({
            'x_locs': x_locs_str,
            'dock_y': str(round(dock_y, 2)),
        })

        self.set_var('x_locs', x_locs)
        self.set_var('dock_y', round(dock_y, 2))

        auto_lines = "".join(
            f"\n  x_locs[{at}] = {x_locs[at]:.2f} mm  (AUTO)" for at in auto_tools)
        gcmd.respond_info(
            f"=== BT_CALIBRATE_DOCK TOOL={tool} ===\n"
            f"  dock_x  = {dock_x:.2f} mm  (saved to x_locs[{tool}])\n"
            f"  dock_y  = {dock_y:.2f} mm  (saved globally)"
            f"{auto_lines}\n"
            f"  x_locs  = {x_locs}\n"
            f"  written to bt_customize.cfg"
        )

    def _num_tools(self):
        return len(self.get_var('x_locs', []))

    def _save_offset_and_baseline(self, tool, offset=None, eddy=None,
                                  eddy_z=None, synced_date=None):
        """Single writer for both halves of the camera+eddy hybrid pair.

        `offset` is [x, y, z] for variable_tool_offset_N, `eddy` is [dx, dy]
        for variable_tool_eddy_N, `eddy_z` is
        [contrast_hz, standoff, far_gap, rel_hz] for variable_tool_eddy_z_N;
        any may be None to leave that part alone.
        When both are given they land in **one** file rewrite, and
        that is deliberate: the correction delta is stored implicitly as
        delta_N = tool_offset_N[0:2] - tool_eddy_N, so accepting a hybrid
        recalibration must update both together or delta silently decays a
        little further on every cycle. Routing every writer through here is what
        makes that hard to get wrong.

        Updates the live gcode variables too, then writes the target file."""
        num_tools = max(self._num_tools(), tool + 1)
        updates = {}
        xy_moved = z_moved = False

        def _stamp(var, value):
            """Set one tool's entry in a per-tool date list, padding as needed."""
            dates = [str(v) for v in self.get_var(var, [])]
            while len(dates) < num_tools:
                dates.append('')
            dates[tool] = value
            self.set_var(var, dates)
            updates[var] = repr(dates)
            return dates

        def _mark_stale(var):
            dates = [str(v) for v in self.get_var(var, [])]
            while len(dates) < num_tools:
                dates.append('')
            if dates[tool] and not dates[tool].startswith(BT_STALE_PREFIX):
                _stamp(var, BT_STALE_PREFIX + dates[tool])

        if offset is not None:
            offsets = list(self.get_var('tool_offsets', []))
            while len(offsets) <= tool:
                offsets.append([0.0, 0.0, 0.0])
            prev = offsets[tool]
            xy_moved = (abs(round(offset[0], 4) - round(prev[0], 4)) > 1e-9 or
                        abs(round(offset[1], 4) - round(prev[1], 4)) > 1e-9)
            prev_z = prev[2] if len(prev) > 2 else 0.0
            z_moved = abs(round(offset[2], 4) - round(prev_z, 4)) > 1e-9
            offsets[tool] = [round(v, 4) for v in offset]
            self.set_var('tool_offsets', offsets)
            # Only tool_offset_0..15 are pre-declared in bt_base.cfg (SET_GCODE_VARIABLE
            # can't create a new variable name) — best-effort so a tool index beyond that
            # never blocks the disk write below, which is the actual persistence.
            try:
                self.set_var(f'tool_offset_{tool}', offsets[tool])
            except Exception:
                logging.exception(f"BBox: couldn't live-update tool_offset_{tool}")
            updates[f'tool_offset_{tool}'] = "[%.4f, %.4f, %.4f]" % tuple(offsets[tool])

        if eddy is not None:
            baselines = list(self.get_var('tool_eddy_baselines', []))
            while len(baselines) <= tool:
                baselines.append([0.0, 0.0])
            baselines[tool] = [round(v, 4) for v in eddy]
            self.set_var('tool_eddy_baselines', baselines)
            try:
                self.set_var(f'tool_eddy_{tool}', baselines[tool])
            except Exception:
                logging.exception(f"BBox: couldn't live-update tool_eddy_{tool}")
            updates[f'tool_eddy_{tool}'] = "[%.4f, %.4f]" % tuple(baselines[tool])
            _stamp('tool_eddy_synced', synced_date or time.strftime('%Y-%m-%d'))
        elif xy_moved:
            # An XY offset written without a baseline is a camera (or manual)
            # calibration: it moves one half of the pair, so the stored eddy
            # correction no longer describes this nozzle. Marking the date
            # rather than deleting it keeps the history visible while making
            # the hybrid refuse to use it - a stale correction applied silently
            # is worse than none at all.
            _mark_stale('tool_eddy_synced')

        if eddy_z is not None:
            z_baselines = list(self.get_var('tool_eddy_z_baselines', []))
            while len(z_baselines) <= tool:
                z_baselines.append([])
            # Hz to 1 decimal, geometry to 4: the contrast is a sensor reading
            # whose noise is ~4Hz, the standoff is a commanded position. rel_hz
            # is a difference of two contrasts, so it gets the same 1 decimal.
            z_baselines[tool] = [round(eddy_z[0], 1), round(eddy_z[1], 4),
                                 round(eddy_z[2], 4), round(eddy_z[3], 1)]
            self.set_var('tool_eddy_z_baselines', z_baselines)
            try:
                self.set_var(f'tool_eddy_z_{tool}', z_baselines[tool])
            except Exception:
                logging.exception(f"BBox: couldn't live-update tool_eddy_z_{tool}")
            updates[f'tool_eddy_z_{tool}'] = ("[%.1f, %.4f, %.4f, %.1f]"
                                              % tuple(z_baselines[tool]))
            _stamp('tool_eddy_z_synced', synced_date or time.strftime('%Y-%m-%d'))
        elif z_moved:
            # Exactly the XY story one axis over: a Z offset rewritten by the
            # Z-probe wizard (or by hand) leaves the stored contrast describing
            # a nozzle position that is no longer current. This is what makes
            # the intended workflow self-correcting - probing all tools marks
            # every Z baseline stale, and capturing fresh ones clears it.
            _mark_stale('tool_eddy_z_synced')

        if not updates:
            return None

        path, create_missing = self._offsets_write_target()
        return self._write_customize_updates(
            updates, insert_missing=True, path=path,
            create_missing=create_missing)

    def BT_SAVE_TOOL_OFFSET(self, gcmd):
        """
        Saves X/Y (and optionally Z) offset for a physical tool slot.
        Usage: BT_SAVE_TOOL_OFFSET TOOL=1 X=0.640 Y=-0.740
               BT_SAVE_TOOL_OFFSET TOOL=1 X=0.640 Y=-0.740 Z=0.043
        If Z is omitted, the existing Z offset for that tool is preserved.

        Optional EDDY_X/EDDY_Y additionally record that tool's eddy baseline in
        the same write — used by the camera+eddy hybrid's accept step, where the
        offset and its baseline must never be written apart (see
        _save_offset_and_baseline). EDDY_Z/EDDY_ZSTANDOFF/EDDY_ZFAR/EDDY_ZREL do
        the same for the Z baseline, and for the same reason: the Z correction is
        derived as (saved Z − baseline contrast), so writing one without the other
        lets it decay a little on every recalibration.
        """
        tool = gcmd.get_int('TOOL', minval=0)
        x = gcmd.get_float('X')
        y = gcmd.get_float('Y')
        offsets = list(self.get_var('tool_offsets', []))
        existing_z = 0.0
        if tool < len(offsets) and len(offsets[tool]) > 2:
            existing_z = offsets[tool][2]
        z = gcmd.get_float('Z', existing_z)

        eddy_x = gcmd.get_float('EDDY_X', None)
        eddy_y = gcmd.get_float('EDDY_Y', None)
        if (eddy_x is None) != (eddy_y is None):
            raise gcmd.error(
                "BT_SAVE_TOOL_OFFSET: EDDY_X and EDDY_Y must be given together.")
        eddy = None if eddy_x is None else [eddy_x, eddy_y]

        eddy_z = self._eddy_z_args(gcmd, 'EDDY_Z')

        self._save_offset_and_baseline(tool, offset=[x, y, z], eddy=eddy,
                                       eddy_z=eddy_z)
        parts = [f'Saved offset for T{tool}: X={x} Y={y} Z={z}']
        if eddy is not None:
            parts.append(f'(eddy baseline {eddy_x:.4f}, {eddy_y:.4f})')
        if eddy_z is not None:
            parts.append(f'(eddy Z baseline {eddy_z[0]:.1f}Hz @ {eddy_z[1]:.3f}mm, '
                         f'rel {eddy_z[3]:+.1f}Hz)')
        gcmd.respond_info(' '.join(parts))

        # If saving Z for the currently active tool, sync the live gcode Z offset
        # by the same delta. Without this, the baby-step formula in BT_CHANGE_TOOL
        # would see (old homing_origin.z - new tool_offsets Z) and mistake the
        # calibration change for a user baby-step on the next toolchange.
        z_delta = round(z, 4) - existing_z
        if tool == self.get_var('current_tool', -1) and abs(z_delta) > 1e-6:
            self.gcode.run_script_from_command(
                f'SET_GCODE_OFFSET Z_ADJUST={z_delta:.4f} MOVE=0'
            )

    @staticmethod
    def _eddy_z_args(gcmd, prefix):
        """Parse a Z-baseline quad (contrast, standoff, far gap, rel) from gcmd,
        or None if it wasn't given.

        All four or none: a contrast without the geometry it was measured at is
        not a weaker baseline, it is an unusable one - two nozzles at the same
        height read different contrast, so the only thing that makes a stored
        reading comparable to a later one is knowing they share a standoff and a
        far reference. Refusing a partial quad is cheaper than storing a
        number that will silently mis-propose a Z offset months from now.

        REL is the drift-corrected figure: this tool's contrast minus T0's,
        interpolated to this tool's own measurement time in the same round. It
        is what the proposal arithmetic uses; the raw contrast is kept beside it
        for diagnostics. It is mandatory rather than optional because a baseline
        without it is a baseline from before bracketing, and those carry the
        per-round common-mode error bracketing exists to remove.
        REL is legitimately 0.0 for T0."""
        names = (prefix, prefix + 'STANDOFF', prefix + 'FAR', prefix + 'REL')
        vals = [gcmd.get_float(n, None) for n in names]
        given = [n for n, v in zip(names, vals) if v is not None]
        if not given:
            return None
        if len(given) != 4:
            raise gcmd.error(
                "%s: %s must be given together - a contrast is meaningless "
                "without the standoff and far-reference gap it was taken at, "
                "and without %sREL it predates T0 bracketing and would carry a "
                "per-round drift bias. Got only %s."
                % (gcmd.get_command(), '/'.join(names), prefix,
                   ', '.join(given)))
        if vals[2] <= vals[1]:
            raise gcmd.error(
                "%s: %s (%.3f) must be above %s (%.3f) - the far reference is "
                "the one taken clear of the coil."
                % (gcmd.get_command(), names[2], vals[2], names[1], vals[1]))
        return vals

    def BT_SAVE_TOOL_EDDY_BASELINE(self, gcmd):
        """
        Records a physical tool's eddy-current offset vs T0 as its hybrid
        baseline, pairing it with whatever tool_offset_N currently holds.
        Usage: BT_SAVE_TOOL_EDDY_BASELINE TOOL=1 X=0.5385 Y=0.5089 [DATE=...]
               BT_SAVE_TOOL_EDDY_BASELINE TOOL=1 Z=4012.4 ZSTANDOFF=2.5 ZFAR=15.0 ZREL=+98.6
               [Z=<contrast_hz> ZSTANDOFF=<mm> ZFAR=<mm>]

        X/Y and the Z triple are independent halves: give either, or both. A
        Z-only call leaves the XY baseline and its sync date untouched.

        This is the "capture delta" half of the camera+eddy hybrid: the
        correction delta_N = tool_offset_N[0:2] - tool_eddy_N is never stored,
        only derived, so a baseline is only meaningful when tool_offset_N was
        set by a camera pass in the same session and homing epoch.

        Z is the eddy CONTRAST in Hz at ZSTANDOFF above the coil, referenced to
        a far reading ZFAR above it - a raw sensor reading, not a distance, and
        all three are required together. It pairs with tool_offset_N's Z the way
        X/Y pair with the offset's X/Y, except that the Z half is only ever used
        differentially (this tool against its own past reading, T0-referenced),
        because nozzle coupling varies too much between tools to invert a single
        contrast into a height.

        DATE overrides the recorded sync date (ISO yyyy-mm-dd); it defaults to
        today and exists so a caller can stamp a whole sweep identically.
        """
        tool = gcmd.get_int('TOOL', minval=0)
        # X/Y are optional so a Z-only capture can leave the XY baseline and its
        # date untouched (BT_EDDY_CALIBRATE BASELINE=1 ZONLY=1). Rewriting XY
        # with the same numbers would re-date it, silently vouching for a
        # camera pairing nobody refreshed - which is the whole reason the two
        # halves carry separate sync dates.
        x = gcmd.get_float('X', None)
        y = gcmd.get_float('Y', None)
        if (x is None) != (y is None):
            raise gcmd.error(
                "BT_SAVE_TOOL_EDDY_BASELINE: X and Y must be given together - "
                "half an XY baseline is not a weaker one, it is unusable.")
        date = gcmd.get('DATE', None)
        eddy_z = self._eddy_z_args(gcmd, 'Z')
        if x is None and eddy_z is None:
            raise gcmd.error(
                "BT_SAVE_TOOL_EDDY_BASELINE: nothing to save - give X and Y, "
                "or Z/ZSTANDOFF/ZFAR/ZREL, or both.")
        eddy = None if x is None else [x, y]
        self._save_offset_and_baseline(tool, eddy=eddy, eddy_z=eddy_z,
                                       synced_date=date)

        offsets = list(self.get_var('tool_offsets', []))
        cur = offsets[tool] if tool < len(offsets) else [0.0, 0.0, 0.0]
        if eddy is not None:
            msg = (f'Saved eddy baseline for T{tool}: X={x} Y={y}  '
                   f'(paired with offset X={cur[0]:.4f} Y={cur[1]:.4f}; '
                   f'delta X={cur[0] - x:+.4f} Y={cur[1] - y:+.4f})')
        else:
            msg = (f'Saved eddy Z baseline for T{tool} '
                   f'(XY baseline left untouched)')
        if eddy_z is not None:
            cur_z = cur[2] if len(cur) > 2 else 0.0
            msg += (f'\n  Z baseline {eddy_z[0]:.1f}Hz at standoff '
                    f'{eddy_z[1]:.3f}mm (far {eddy_z[2]:.3f}mm), T0-referenced '
                    f'{eddy_z[3]:+.1f}Hz, paired with offset Z={cur_z:.4f}')
        gcmd.respond_info(msg)

    # --- Z SWITCH MODES ---
    #
    # A toolhead switch that the bed rises into, usable only with no tool mounted
    # (with one on, the bed meets the nozzle first). Opt-in by defining [probe] and
    # setting z_switch_mode 'max_refine':
    #   max_refine: Z homes to a max endstop; BT_REFINE_Z then probes the
    #               switch and shifts the Z frame by the difference.
    #   plain:      everything else (no [probe], the setting 'off', or a [stepper_z]
    #               that homes on the probe itself); all of this is inert.
    # S = [probe] z_offset = the T0-frame Z at which the switch triggers, calibrated
    # at the single bed spot z_switch_x/y (BT_CALIBRATE_Z_SWITCH). It is negative:
    # the nozzle hangs below the switch, so the bed must rise past "nozzle touches"
    # before the switch trips. All moves here are toolhead (config-frame) moves via
    # manual_move, so gcode offsets and the bed mesh never enter the arithmetic.

    @staticmethod
    def _bt_z_switch_value(value):
        """A z_switch_mode value, normalized: 'off' or 'max_refine'. The one place the
        old name 'auto' is turned into 'max_refine'. 'off' is the default (variable
        absent, passed in as 'off'). Any other value is 'max_refine', deliberately: an
        unrecognized value (a typo) fails toward the guards being on, and is reported
        by _z_switch_config_problems rather than acted on."""
        v = str(value).strip().lower()
        return 'off' if v == 'off' else BT_Z_SWITCH_ON

    def _z_switch_setting(self):
        """The z_switch_mode variable, normalized ('off' or 'max_refine')."""
        return self._bt_z_switch_value(self.get_var('z_switch_mode', 'off'))

    def z_mode(self):
        """Mode from the config as written. Keyed on a literal [probe] section, not on
        a 'probe' object: other probe types (BLTouch, eddy probes) register that too,
        and can probe through a mounted tool, so the guards must not touch them.
        z_switch_mode 'off' forces plain: this is the single point every Z switch path
        reads, so an ordinary probe is left alone."""
        if self._z_switch_setting() == 'off':
            return BT_Z_MODE_PLAIN
        return self._z_mode_if_on(self._raw_config())

    def _z_mode_if_on(self, raw):
        """The mode this config gives when z_switch_mode is on, whatever the setting is
        now. The Z Switch page uses it to say what turning the switch on would do.
        A [stepper_z] that homes on the probe itself is plain: BBox has no
        mode for it (BT_CHECK_CONFIG warns about it instead)."""
        if 'probe' not in raw:
            return BT_Z_MODE_PLAIN
        if _bt_is_probe_pin(raw.get('stepper_z', {}).get('endstop_pin', '')):
            return BT_Z_MODE_PLAIN
        return BT_Z_MODE_REFINE

    def z_guarded_commands(self):
        """Probing commands the proxy wraps at klippy:connect. None in plain mode."""
        if self.z_mode() == BT_Z_MODE_PLAIN:
            return []
        return list(_BT_Z_GUARD_UNLOADS) + list(_BT_Z_GUARD_ERRORS)

    def z_guard_probe_command(self, name, gcmd):
        """Runs before a wrapped probing command. Returns to let it proceed."""
        self._z_tool_guard(gcmd, name, z_homed=self._axes_homed('z'),
                           may_unload=(name in _BT_Z_GUARD_UNLOADS))

    def handle_home_rails_end(self, homing_state, rails):
        """Any Z home invalidates a previous refinement, whoever issued the G28."""
        if any(s.is_active_axis('z') for r in rails for s in r.get_steppers()):
            self._set_var_direct('z_refined', 0)

    def _set_var_direct(self, name, value):
        """set_var without running gcode, for use inside event handlers (mid-G28).
        Mirrors what SET_GCODE_VARIABLE does; only updates a predeclared variable."""
        if name not in self.var_macro.variables:
            return
        v = dict(self.var_macro.variables)
        v[name] = value
        self.var_macro.variables = v

    def _axes_homed(self, axes):
        toolhead = self.printer.lookup_object('toolhead')
        eventtime = self.printer.get_reactor().monotonic()
        homed = toolhead.get_status(eventtime)['homed_axes']
        return all(a in homed for a in axes)

    # -- Tool-presence rules --

    def _z_tool_problem(self, context, z_homed, may_unload):
        """None if the switch may be used now, or if a known tool may be unloaded
        first ('unload'); otherwise the error text. The sensor and current_tool each
        catch the other's failure: neither alone may wave a probe through. When tool
        detection is bypassed only current_tool is left, so the two mismatch branches
        below can't occur."""
        present = self.tool_present_or_assumed()
        current = self.get_var('current_tool', -1)
        if not present and current < 0:
            return None
        if not present:
            return ("BT: %s refused. BBox Launchpad thinks T%d is mounted, but the tool sensor "
                    "reads empty.\n"
                    "    Either the tool was removed by hand, or the sensor has failed.\n"
                    "    Check by eye. If no tool is mounted: BT_FORCE_TOOL_STATE TOOL=-1, "
                    "then retry." % (context, current))
        if current < 0:
            lines = ["BT: %s refused. A tool is mounted but BBox Launchpad doesn't know which "
                     "one." % (context,)]
            hint = self._last_tool_hint()
            if hint:
                lines.append("    " + hint)
            lines.append("    Recover: BT_FORCE_TOOL_STATE TOOL=<n>  then  BT_UNLOAD_TOOL"
                         "   (or remove it by hand)")
            return "\n".join(lines)
        if not z_homed:
            return ("BT: %s refused. T%d is mounted and Z isn't homed, so it can't be "
                    "unloaded safely.\n"
                    "    Remove it by hand, then BT_FORCE_TOOL_STATE TOOL=-1."
                    % (context, current))
        if not may_unload:
            return ("BT: %s refused. T%d is mounted, and the switch can't probe "
                    "through a tool.\n    Unload it first: BT_UNLOAD_TOOL"
                    % (context, current))
        return 'unload'

    def _z_tool_guard(self, gcmd, context, z_homed, may_unload):
        """Apply the tool-presence rules: return with no tool mounted
        (unloading a known one when allowed),
        or raise. The unload goes through BT_CHANGE_TOOL so the usual Z lift, offset
        reset and fan handling apply. A failed change raises; in a
        print it pauses instead and returns, so the state is
        verified here as well."""
        if self.tool_detect_bypassed():
            gcmd.respond_info("BT: %s: (tool sensor not monitored - trusting "
                              "current_tool)" % (context,))
        problem = self._z_tool_problem(context, z_homed, may_unload)
        if problem is None:
            return
        if problem != 'unload':
            raise gcmd.error(problem)
        current = self.get_var('current_tool', -1)
        gcmd.respond_info("BT: %s: unloading T%d first (the switch only works with no "
                          "tool mounted)" % (context, current))
        try:
            self.gcode.run_script_from_command('BT_CHANGE_TOOL TOOL=-1')
        except self.printer.command_error as e:
            raise gcmd.error("BT: %s refused. Unloading T%d failed: %s" % (context, current, e))
        if self.get_var('current_tool', -1) != -1 or self.tool_present_or_assumed():
            raise gcmd.error("BT: %s refused. Unloading T%d failed; the tool sensor "
                             "still reads a tool." % (context, current))

    # -- Saved "last known tool" hint --

    def _save_last_tool(self, state, tool, frm=None, force=False):
        """Persist bt_last_tool. It words the unknown-tool error, and with tool_detect
        'none' a restart restores current_tool from it.

        Skipped while printing unless force: each SAVE_VARIABLE is a synchronous file
        write (~0.5s pause), which is why stats are deferred during prints.
        A print gets one 'printing' write at its
        start (again at the first change after a resume, if something settled it) and
        one 'settled' write at BT_FLUSH_STATS. The restore acts only on 'settled'; a
        failure to save is logged and never breaks a toolchange."""
        if not force and self.is_printing():
            return
        if self.printer.lookup_object('save_variables', None) is None:
            return
        rec = {'tool': int(tool), 'state': state,
               'time': time.strftime('%Y-%m-%d %H:%M')}
        if frm is not None:
            rec['from'] = int(frm)
        # JSON is also a valid Python literal here (no true/false/null), which is
        # what save_variables parses. Single quotes keep it one shlex token with its
        # double quotes intact.
        value = json.dumps(rec, separators=(',', ':'))
        try:
            self.gcode.run_script_from_command(
                "SAVE_VARIABLE VARIABLE=bt_last_tool VALUE='%s'" % (value,))
        except Exception:
            logging.exception("[BBox] could not save bt_last_tool")

    def _save_last_tool_in_transit(self, frm, to):
        """Called before a tool change moves anything. During a print the change itself goes
        unrecorded, so the record only has to stop claiming a settled tool."""
        if self.is_printing():
            self._mark_last_tool_printing(frm)
        else:
            self._save_last_tool('in_transit', to, frm=frm)

    def _mark_last_tool_printing(self, tool):
        """Write 'printing' unless the record already says so. _handle_print_start does it when
        a print starts, but not after a resume: a pause leaves 'settled' behind (a change
        made while paused, BT_FLUSH_STATS in PAUSE), and with tool_detect 'none' a restart
        would trust it after the resumed print had changed tools."""
        rec = self._get_saved_vars().get('bt_last_tool')
        if isinstance(rec, dict) and rec.get('state') == 'printing':
            return
        self._save_last_tool('printing', tool, force=True)

    def _save_last_tool_settled(self):
        self._save_last_tool('settled', self.get_var('current_tool', -1))

    def _last_tool_hint(self):
        rec = self._get_saved_vars().get('bt_last_tool')
        if not isinstance(rec, dict):
            return None

        def name(t):
            try:
                t = int(t)
            except (TypeError, ValueError):
                return 'unknown'
            return 'no tool' if t < 0 else 'T%d' % (t,)

        state = rec.get('state')
        when = rec.get('time', '?')
        if state == 'settled':
            return "Last known tool: %s (saved %s)." % (name(rec.get('tool')), when)
        if state == 'in_transit':
            return ("Power was lost during a manual change (%s -> %s, %s). Check by "
                    "eye." % (name(rec.get('from')), name(rec.get('tool')), when))
        if state == 'printing':
            return ("Power was lost during a print. The last tool BBox Launchpad saved was %s (%s); "
                    "later changes in that print were not saved."
                    % (name(rec.get('tool')), when))
        return None

    # -- Shared switch helpers --

    def _z_probe_or_error(self, gcmd, cmd):
        probe = self.printer.lookup_object('probe', None)
        if probe is None:
            raise gcmd.error("%s: no [probe] section - this printer has no Z switch."
                             % (cmd,))
        return probe

    def _z_switch_xy(self, gcmd, cmd):
        """The bed spot the switch touches. A bed coordinate: the probe offsets are
        subtracted when moving there."""
        x = float(self.get_var('z_switch_x', _BT_Z_SWITCH_PLACEHOLDER))
        y = float(self.get_var('z_switch_y', _BT_Z_SWITCH_PLACEHOLDER))
        if not (self.x_min <= x <= self.x_max and self.y_min <= y <= self.y_max):
            raise gcmd.error(
                "%s: z_switch_x/y (%s, %s) is unset or outside the bed. Set "
                "variable_z_switch_x / variable_z_switch_y in bt_customize.cfg."
                % (cmd, x, y))
        return x, y

    def _z_speeds(self):
        xy = float(self.get_var('travel_spd', 9000)) / 60.
        z = float(self.get_var('z_switch_z_speed', 10))
        return xy, z

    def _move_over_spot(self, gcmd, cmd, probe, spot_xy, nozzle=False):
        """Move the switch (or, with nozzle=True, the T0 nozzle) over spot_xy at the
        current Z."""
        sx, sy = spot_xy
        if nozzle:
            tx, ty = sx, sy
        else:
            ox, oy, _ = probe.get_offsets()
            tx, ty = sx - ox, sy - oy
        toolhead = self.printer.lookup_object('toolhead')
        eventtime = self.printer.get_reactor().monotonic()
        st = toolhead.get_status(eventtime)
        amin, amax = st['axis_minimum'], st['axis_maximum']
        if not (amin.x <= tx <= amax.x and amin.y <= ty <= amax.y):
            raise gcmd.error(
                "%s: reaching z_switch_x/y (%.1f, %.1f) needs the toolhead at "
                "(%.1f, %.1f), outside its travel. Pick a spot the %s can reach."
                % (cmd, sx, sy, tx, ty, 'nozzle' if nozzle else 'switch'))
        xy_speed, _ = self._z_speeds()
        toolhead.manual_move([tx, ty, None], xy_speed)
        toolhead.wait_moves()

    def _move_z(self, z, speed):
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.manual_move([None, None, z], speed)
        toolhead.wait_moves()

    def _probe_switch(self, gcmd, probe):
        """One probe at the current XY through Klipper's probe-session API (honors
        the [probe] samples/tolerance/retries and SAMPLES= etc. on the command line).
        Returns a manual_probe.ProbeResult: test_z = toolhead Z at trigger (m),
        bed_z = test_z - z_offset (m - S). Not the PROBE command: that is guarded, and
        its last_z_result is deprecated."""
        session = probe.start_probe_session(gcmd)
        try:
            session.run_probe(gcmd)
            res = session.pull_probed_results()[0]
        finally:
            session.end_probe_session()
        if not hasattr(res, 'bed_z'):
            raise gcmd.error("Z switch: this Klipper's probe API predates ProbeResult "
                             "(needs v0.13 or newer).")
        return res

    def _suspend_mesh(self):
        """Turn mesh compensation off, returning what to restore. Uses the mesh object
        itself rather than BED_MESH_PROFILE LOAD, so an unsaved mesh survives too."""
        bm = self.printer.lookup_object('bed_mesh', None)
        if bm is None:
            return None, None
        mesh = bm.get_mesh()
        if mesh is not None:
            bm.set_mesh(None)
        return bm, mesh

    def _restore_mesh(self, gcmd, saved):
        bm, mesh = saved
        if bm is None or mesh is None:
            return
        try:
            bm.set_mesh(mesh)
        except Exception as e:
            gcmd.respond_info("BT: WARNING: could not restore the bed mesh (%s). It is "
                              "OFF - reload it with BED_MESH_PROFILE LOAD=<name>." % (e,))

    def _shift_z_frame(self, delta):
        """Shift the machine Z frame by delta (toolhead Z += delta), keeping Z homed.
        Deliberately not SET_GCODE_OFFSET: BT_CHANGE_TOOL treats homing_origin.z as
        tool offset + baby-step and rewrites it on every change. Not
        SET_KINEMATIC_POSITION either, which needs [force_move] enabled."""
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.wait_moves()
        pos = list(toolhead.get_position())
        pos[2] += delta
        try:
            toolhead.set_position(pos, homing_axes="z")
        except (TypeError, ValueError):
            toolhead.set_position(pos, homing_axes=(2,))

    # -- Commands --

    def BT_SAFE_Z_LIFT(self, gcmd):
        """Raise Z by HEIGHT mm before homing, as [safe_z_home]'s z_hop does, without
        [force_move]. Z not homed: treat Z as 0, move up, mark Z not homed again. Z homed
        below HEIGHT: lift to HEIGHT. Z homed at or above it, or HEIGHT=0: nothing.
        Everything is checked before the first move, so a refusal never moves."""
        cmd = 'BT_SAFE_Z_LIFT'
        raw = gcmd.get('HEIGHT', None)
        if raw is None:
            raise gcmd.error("%s: give HEIGHT=<mm>. Nothing moved." % cmd)
        travel = self._z_travel()
        height = self._lift_number(raw)
        if height is None or height < 0 or travel is None or height > travel:
            raise gcmd.error(
                "%s: HEIGHT must be a number from 0 to %s mm (got %s). Nothing moved."
                % (cmd, _bt_fmt_num(travel) if travel is not None else 'the Z travel',
                   str(raw)[:40]))
        raw_speed = gcmd.get('SPEED', None)
        speed = _BT_LIFT_SPEED_DEFAULT if raw_speed is None else self._lift_number(raw_speed)
        if speed is None or not (_BT_LIFT_SPEED_MIN <= speed <= _BT_LIFT_SPEED_MAX):
            raise gcmd.error(
                "%s: SPEED must be from %s to %s mm/s (got %s). Nothing moved."
                % (cmd, _bt_fmt_num(_BT_LIFT_SPEED_MIN), _bt_fmt_num(_BT_LIFT_SPEED_MAX),
                   str(raw_speed)[:40]))
        if height == 0:
            return
        toolhead = self.printer.lookup_object('toolhead')
        kin = toolhead.get_kinematics()
        if not _bt_kin_clears_by_letter(kin):
            raise gcmd.error(
                "%s: this Klipper is older than 2025-01-21 and can't mark Z as not homed "
                "in the way this command needs. Nothing moved. Update Klipper, or lift Z "
                "in your own homing override." % cmd)
        pos = toolhead.get_position()
        if self._axes_homed('z'):
            if pos[2] >= height:
                return
            toolhead.manual_move([None, None, height], speed)
            toolhead.wait_moves()
            gcmd.respond_info("%s: lifted Z to %s mm." % (cmd, _bt_fmt_num(height)))
            return
        # Z unknown: call it 0, go up, and forget it again whatever happens.
        pos[2] = 0.
        toolhead.set_position(pos, homing_axes="z")
        try:
            toolhead.manual_move([None, None, height], speed)
        finally:
            kin.clear_homing_state("z")
        toolhead.wait_moves()
        gcmd.respond_info("%s: lifted Z by %s mm. Z is still not homed."
                          % (cmd, _bt_fmt_num(height)))

    @staticmethod
    def _lift_number(raw):
        """A command parameter as a finite float, or None."""
        try:
            number = float(raw)
        except (TypeError, ValueError, OverflowError):
            return None
        return number if math.isfinite(number) else None

    def BT_HOME_Z(self, gcmd):
        """The one Z call a [homing_override] makes: G28 Z, in every mode (refinement
        stays in PRINT_START). It stays a command of its own so the overrides that
        call it keep working."""
        self.gcode.run_script_from_command('G28 Z')

    def BT_REFINE_Z(self, gcmd):
        """max_refine fine-tune: probe the switch at z_switch_x/y and shift the Z
        frame so the switch reads its calibrated height S. Call from PRINT_START after
        G28 and the bed heat-soak."""
        cmd = 'BT_REFINE_Z'
        # A Z that homes on the probe has no separate endstop frame to refine, so a
        # PRINT_START that calls BT_REFINE_Z goes on without a pointless probe.
        if self._z_homes_to() == 'probe':
            gcmd.respond_info("BT_REFINE_Z: not needed - [stepper_z] homes on the "
                              "probe.")
            return
        probe = self._z_probe_or_error(gcmd, cmd)
        if not self._axes_homed('xyz'):
            raise gcmd.error("BT_REFINE_Z: home all axes first (G28). It never homes "
                             "by itself, so the max-Z home and the refinement stay "
                             "separate, visible steps.")
        spot = self._z_switch_xy(gcmd, cmd)
        self._z_tool_guard(gcmd, cmd, z_homed=True, may_unload=True)

        s = probe.get_offsets()[2]
        retract = float(self.get_var('z_switch_retract', 5.0))
        max_corr = float(self.get_var('z_refine_max_correction', 0.5))
        _, z_speed = self._z_speeds()

        # Only the first refinement after a Z home measures the max endstop's own
        # frame; later ones re-probe a frame already corrected (z_refined is cleared
        # by every Z home, set by a refinement or calibration).
        from_home = not self.get_var('z_refined', 0)

        self.gcode.run_script_from_command('SET_GCODE_OFFSET X=0 Y=0 Z=0 MOVE=0')
        res = self._probe_at_spot(gcmd, cmd, probe, spot, s + retract, z_speed)
        m = res.test_z
        correction = -res.bed_z     # = S - m
        suggestion = self._endstop_suggestion(correction) if from_home else None
        if abs(correction) > max_corr:
            self._move_z(m + retract, z_speed)
            msg = ("BT_REFINE_Z: correction %+.3fmm exceeds z_refine_max_correction "
                   "(%.3fmm). Nothing was changed.\n"
                   "    Switch triggered at Z=%.4f, calibrated S=%.4f. A jump this size "
                   "means the switch was never calibrated (run BT_CALIBRATE_Z_SWITCH), "
                   "or it has moved, or there is debris under it."
                   % (correction, max_corr, m, s))
            if suggestion:
                msg += ("\n    If it is the same every time after G28 Z instead, the "
                        "endstop is off:\n" + suggestion)
            raise gcmd.error(msg)
        self._shift_z_frame(correction)
        self._move_z(s + retract, z_speed)
        self._set_var_direct('z_refined', 1)
        if from_home:
            self._z_refine_record(correction)
        msg = ("BT_REFINE_Z: switch triggered at Z=%.4f, calibrated S=%.4f -> Z frame "
               "corrected by %+.1fum" % (m, s, correction * 1000.))
        if suggestion:
            msg += "\n" + suggestion
        gcmd.respond_info(msg)

    # A first-after-home correction smaller than this is the max endstop's own
    # repeatability, not an offset worth editing the config for.
    _ENDSTOP_SUGGEST_MIN = 0.050

    def _endstop_suggestion(self, correction, source='first refinement since homing'):
        """For a correction measured in the max endstop's own frame, the
        position_endstop that would have needed none (Z after homing reads
        position_endstop; the true value is that plus the correction). None when
        the endstop isn't a max endstop or isn't known."""
        endstop = getattr(self, 'z_pos_endstop', None)
        if endstop is None or not getattr(self, 'z_homing_positive_dir', False):
            return None
        suggested = endstop + correction
        if abs(correction) < self._ENDSTOP_SUGGEST_MIN:
            return ("    [stepper_z] position_endstop %.3f matches within %.0fum "
                    "(%s). No change needed."
                    % (endstop, abs(correction) * 1000., source))
        return ("    From the %s: [stepper_z] position_endstop would be %.3f "
                "(now %.3f).\n"
                "    If several G28 Z + BT_REFINE_Z runs agree, set it in printer.cfg's "
                "SAVE_CONFIG block and RESTART. That makes unrefined homes match too."
                % (source, suggested, endstop))

    # The setup.z_refine list keeps this many of the latest endstop suggestions.
    _Z_REFINE_KEEP = 20

    def _z_refine_record(self, correction):
        """Remember the position_endstop a first-after-home BT_REFINE_Z says would have
        needed no correction, for the Z Switch page's "tune the max endstop" step. One value
        per G28 Z + BT_REFINE_Z run, so a few runs show the spread. A list measured against
        a different position_endstop is dropped (the new value is a new baseline). Nothing
        is recorded unless Z homes to a max endstop (the same rule as _endstop_suggestion).
        Copy-on-write through _setup_set, like every change to the setup status."""
        endstop = getattr(self, 'z_pos_endstop', None)
        if endstop is None or not getattr(self, 'z_homing_positive_dir', False):
            return
        old = (getattr(self, '_setup_status', None) or {}).get('z_refine') or {}
        values = list(old.get('values') or []) if old.get('endstop') == endstop else []
        values.append(round(endstop + correction, 4))
        self._setup_set(z_refine={'endstop': endstop,
                                  'values': values[-self._Z_REFINE_KEEP:]})

    # PAPER=1 on BT_SAVE_Z_ENDSTOP takes a value this close to the recorded one as equal
    # (the sidecar sends three decimals).
    _Z_PAPER_MATCH = 0.0006

    def _z_paper_endstop(self, correction, from_home):
        """The position_endstop a calibration's paper test says Z homes to: the frame
        shift that put T0's nozzle on the paper, applied to the endstop the frame came
        from. `{}` (nothing to offer) unless the frame came straight from a max endstop
        home, the same rule as _endstop_suggestion. `endstop` is the value it was measured
        against, so BT_SAVE_Z_ENDSTOP PAPER=1 can tell a stale record from a current one."""
        endstop = getattr(self, 'z_pos_endstop', None)
        if (not from_home or endstop is None
                or not getattr(self, 'z_homing_positive_dir', False)):
            return {}
        return {'endstop': endstop, 'value': round(endstop + correction, 3)}

    def BT_SAVE_Z_ENDSTOP(self, gcmd):
        """VALUE=<mm>: stage [stepper_z] position_endstop for SAVE_CONFIG (the Z Switch
        page's "tune the max endstop" step, which averages several G28 Z + BT_REFINE_Z
        suggestions). Only through configfile.set, so nothing is written until SAVE_CONFIG.
        Refused unless Z homes to a max endstop (a min endstop or the probe switch has no
        such tuning), during a print, for a value outside the axis travel or further from
        the current one than z_refine_max_correction (the most a single BT_REFINE_Z may
        correct, so an average of its suggestions is never further), and while another
        file than printer.cfg defines position_endstop (SAVE_CONFIG would refuse it).
        PAPER=1 (the Calibrate step's "Update Z endstop position") lifts the distance limit
        for exactly one value: the position_endstop the last calibration's paper test
        measured (setup.z_paper), and only while it was measured against the current
        position_endstop. Any other value with PAPER=1 is refused."""
        cmd = 'BT_SAVE_Z_ENDSTOP'
        value = gcmd.get_float('VALUE')
        if not math.isfinite(value):
            raise gcmd.error("%s: VALUE must be a number." % (cmd,))
        if self._print_active():
            raise gcmd.error("%s: not during a print." % (cmd,))
        homes_to = self._z_homes_to()
        if homes_to != 'max':
            raise gcmd.error(
                "%s: only for a printer whose Z homes to a max endstop (this one homes to "
                "%s)." % (cmd, {'min': 'a min endstop', 'probe': 'the probe switch'}.get(
                    homes_to, "an endstop BBox Launchpad can't identify")))
        z = self._settings_config().get('stepper_z', {}) or {}
        try:
            current = float(z['position_endstop'])
            low, high = float(z['position_min']), float(z['position_max'])
        except (KeyError, TypeError, ValueError):
            raise gcmd.error("%s: couldn't read [stepper_z] position_endstop, position_min "
                             "and position_max." % (cmd,))
        if not low <= value <= high:
            raise gcmd.error("%s: %s is outside Z travel (%s to %s)."
                             % (cmd, _bt_fmt_num(value), _bt_fmt_num(low), _bt_fmt_num(high)))
        limit = float(self.get_var('z_refine_max_correction', 0.5))
        paper = gcmd.get_int('PAPER', 0)
        if paper:
            # The calibration step's own paper test: T0's nozzle on a sheet of paper is a
            # direct measurement, so the value may be further than z_refine_max_correction
            # from the current one (a first setup is often 1mm or more off). Only the value
            # that calibration recorded against this same position_endstop is accepted.
            rec = (getattr(self, '_setup_status', None) or {}).get('z_paper') or {}
            try:
                recorded = float(rec['value'])
                measured_against = float(rec['endstop'])
            except (KeyError, TypeError, ValueError):
                raise gcmd.error(
                    "%s: PAPER=1 needs a calibration (BT_CALIBRATE_Z_SWITCH) run since Klipper "
                    "started, straight after a Z home. Nothing was changed." % (cmd,))
            if abs(measured_against - current) > 1e-6:
                raise gcmd.error(
                    "%s: the paper-test value was measured against position_endstop %s, which "
                    "is not the current one (%s). Calibrate again. Nothing was changed."
                    % (cmd, _bt_fmt_num(measured_against), _bt_fmt_num(current)))
            if abs(value - recorded) > self._Z_PAPER_MATCH:
                raise gcmd.error(
                    "%s: PAPER=1 only takes the value the paper test measured (%s), not %s. "
                    "Nothing was changed." % (cmd, _bt_fmt_num(recorded), _bt_fmt_num(value)))
        elif abs(value - current) > limit + 1e-9:
            raise gcmd.error(
                "%s: %s is %.3fmm from the current position_endstop (%s). More than "
                "z_refine_max_correction (%s) means these measurements aren't from this "
                "endstop. Nothing was changed."
                % (cmd, _bt_fmt_num(value), abs(value - current), _bt_fmt_num(current),
                   _bt_fmt_num(limit)))
        root = os.path.realpath(self.printer.get_start_args()['config_file'])
        for path in self._walk_includes():
            if os.path.realpath(path) == root:
                continue
            try:
                held = _bt_option_defs(_bt_split_lines(self._cfg_read_text(path)),
                                       'stepper_z', 'position_endstop')
            except BTConfigError:
                held = [0]
            if held:
                raise gcmd.error(
                    "%s: position_endstop is set in %s, and SAVE_CONFIG refuses an option "
                    "that an included file defines. Move it into the saved values first "
                    "(the Z Switch page does this)." % (cmd, self._cfg_rel(path)))
        configfile = self.printer.lookup_object('configfile')
        configfile.set('stepper_z', 'position_endstop', "%.3f" % (value,))
        gcmd.respond_info(
            "%s: [stepper_z] position_endstop %.3f (was %.3f). Run SAVE_CONFIG to keep it; "
            "that restarts Klipper." % (cmd, value, current))

    def _probe_at_spot(self, gcmd, cmd, probe, spot, approach_z, z_speed):
        """Raise to approach_z if lower (never lower Z before an XY move), put the
        switch over the spot, come down to approach_z, probe. Mesh off throughout."""
        toolhead = self.printer.lookup_object('toolhead')
        if toolhead.get_position()[2] < approach_z:
            self._move_z(approach_z, z_speed)
        saved = self._suspend_mesh()
        try:
            self._move_over_spot(gcmd, cmd, probe, spot)
            self._move_z(approach_z, z_speed)
            return self._probe_switch(gcmd, probe)
        finally:
            self._restore_mesh(gcmd, saved)

    def BT_CALIBRATE_Z_SWITCH(self, gcmd):
        """Measure S: probe the switch at z_switch_x/y (m), load T0, paper-test
        T0's nozzle at the same spot (z0), then S = m - z0 is set as [probe] z_offset
        for SAVE_CONFIG. Klipper's PROBE_CALIBRATE can't do this: it expects the paper
        test with the nozzle the probe is on, and this switch can't probe with T0 on.

        max_refine mode only."""
        cmd = 'BT_CALIBRATE_Z_SWITCH'
        if self.z_mode() != BT_Z_MODE_REFINE:
            raise gcmd.error(
                "%s: needs max_refine mode (a [probe], a real Z endstop and "
                "variable_z_switch_mode: 'max_refine')." % (cmd,)
                if 'probe' in self._raw_config() else
                "%s: no [probe] section - this printer has no Z switch." % (cmd,))
        if self._zcal is not None:
            raise gcmd.error("%s: a calibration is already waiting for its paper test. "
                             "Finish it with ACCEPT, or ABORT it." % (cmd,))
        probe = self._z_probe_or_error(gcmd, cmd)
        if not self._axes_homed('xyz'):
            raise gcmd.error("%s: home all axes first (G28)." % (cmd,))
        spot = self._z_switch_xy(gcmd, cmd)
        self._z_tool_guard(gcmd, cmd, z_homed=True, may_unload=True)

        old_s = probe.get_offsets()[2]
        retract = float(self.get_var('z_switch_retract', 5.0))
        _, z_speed = self._z_speeds()
        toolhead = self.printer.lookup_object('toolhead')

        # 1. Switch trigger height m, in the current frame. Approach from well above
        #    the old S: before a first calibration it means nothing.
        self.gcode.run_script_from_command('SET_GCODE_OFFSET X=0 Y=0 Z=0 MOVE=0')
        # S <= 0 for this switch, so the frame's Z=retract puts it retract mm or
        # more above the bed. Not the current Z: after a max-Z home that is the far
        # end of travel, a 100s+ descent at probe speed.
        approach = retract + max(old_s, 0.)
        res = self._probe_at_spot(gcmd, cmd, probe, spot, approach, z_speed)
        m = res.test_z
        gcmd.respond_info("%s: switch triggers at Z=%.4f. Loading T0 for the paper "
                          "test..." % (cmd, m))

        # 2. Load T0 (physical) and put its nozzle over the same spot, well clear of
        #    the bed: the nozzle hangs below the switch, so it touches at some
        #    Z0 > m. 10mm above m leaves a gap of 10mm minus the switch's height.
        self._move_z(m + retract, z_speed)
        try:
            self.gcode.run_script_from_command('BT_LOAD_TOOL TOOL=0')
        except self.printer.command_error as e:
            # Nothing to undo yet: the paper-test state (_zcal) and the mesh are set below.
            raise gcmd.error("%s: loading T0 failed; calibration abandoned. (%s)" % (cmd, e))
        if self.get_var('current_tool', -1) != 0 or not self.tool_present_or_assumed():
            raise gcmd.error("%s: loading T0 failed; calibration abandoned." % (cmd,))
        self.gcode.run_script_from_command('SET_GCODE_OFFSET X=0 Y=0 Z=0 MOVE=0')
        self._move_z(max(toolhead.get_position()[2], m + 10.), z_speed)
        saved_mesh = self._suspend_mesh()
        self._move_over_spot(gcmd, cmd, probe, spot, nozzle=True)

        # 3. Paper test through Klipper's own TESTZ/ACCEPT/ABORT. ManualProbeHelper is
        #    taken from the loaded manual_probe module rather than imported, so this
        #    works however the extras package is laid out. It reports the raw
        #    toolhead Z at ACCEPT, so the mesh is irrelevant to z0; it stays off only
        #    so the paper test feels the same as every other move here.
        self._zcal = {'m': m, 'old_s': old_s, 'mesh': saved_mesh, 'gcmd': gcmd,
                      'from_home': not self.get_var('z_refined', 0)}
        mp_obj = self.printer.load_object(self.config, 'manual_probe')
        mp_mod = sys.modules[type(mp_obj).__module__]
        try:
            mp_mod.ManualProbeHelper(self.printer, gcmd, self._zcal_finalize)
        except Exception:
            self._zcal = None
            self._restore_mesh(gcmd, saved_mesh)
            raise
        gcmd.respond_info(
            "%s: T0's nozzle is over the spot. Lower it with TESTZ Z=-1 / TESTZ Z=-0.1 "
            "... until the paper just drags, then ACCEPT (or ABORT)." % (cmd,))

    def _zcal_finalize(self, mpresult):
        cal, self._zcal = self._zcal, None
        if cal is None:
            return
        gcmd = cal['gcmd']
        self._restore_mesh(gcmd, cal['mesh'])
        _, z_speed = self._z_speeds()
        toolhead = self.printer.lookup_object('toolhead')
        if mpresult is None:
            self._move_z(toolhead.get_position()[2] + 5., z_speed)
            self.gcode.respond_info("BT_CALIBRATE_Z_SWITCH: aborted, nothing changed. "
                                    "T0 is still mounted.")
            return
        z0 = mpresult.bed_z
        s = cal['m'] - z0
        configfile = self.printer.lookup_object('configfile')
        configfile.set('probe', 'z_offset', "%.3f" % (s,))
        # A new S makes every earlier endstop suggestion stale (they were measured
        # against the old one).
        self._setup_set(z_refine={}, z_paper=self._z_paper_endstop(-z0, cal.get('from_home')))
        # Re-zero the frame on the paper test now (Z0 becomes 0), so this session
        # matches the new calibration without a re-home. Lift first: the nozzle is
        # touching the paper.
        self._move_z(toolhead.get_position()[2] + 5., z_speed)
        self._shift_z_frame(-z0)
        self._set_var_direct('z_refined', 1)
        msg = ("BT_CALIBRATE_Z_SWITCH: switch at Z=%.4f, T0 paper test at Z=%.4f\n"
               "  -> [probe] z_offset: %.3f (was %.3f). Z frame re-zeroed on T0 by %+.3fmm.\n"
               "  Run SAVE_CONFIG to keep it ([probe] z_offset must not also be set in an "
               "included file). T0 is still mounted."
               % (cal['m'], z0, s, cal['old_s'], -z0))
        # The re-zero only lasts until the next G28 Z. If the frame came straight
        # from the max endstop, the same shift tells us its true position_endstop.
        if cal.get('from_home'):
            suggestion = self._endstop_suggestion(-z0, 'paper test, measured from G28 Z')
            if suggestion:
                msg += "\n" + suggestion
        self.gcode.respond_info(msg)

    # -- Config checks --

    def _z_switch_report_lines(self):
        mode = self.z_mode()
        lines = ["Z switch: {}".format({
            BT_Z_MODE_PLAIN: "not used",
            BT_Z_MODE_REFINE: "max_refine (Z homes to max; BT_REFINE_Z refines it)",
        }[mode])]
        if self._z_switch_setting() == 'off' and 'probe' in self._raw_config():
            lines = ["Z switch: off, so [probe] is an ordinary probe. The Z Switch tab "
                     "can use it as the Z switch."]
        if self._z_switch_raw() == _BT_Z_SWITCH_OLD_ON:
            lines.append("  INFO: the Z switch setting uses its old name 'auto'. It works "
                         "as max_refine.")
        return lines

    def _z_switch_raw(self):
        """The z_switch_mode variable as written, trimmed and lower-cased."""
        return str(self.get_var('z_switch_mode', 'off')).strip().lower()

    def _z_switch_config_problems(self):
        problems = []
        raw = self._raw_config()
        # Checked before the plain-mode early return: 'off' itself yields plain mode.
        setting = self._z_switch_raw()
        if setting not in ('off', BT_Z_SWITCH_ON, _BT_Z_SWITCH_OLD_ON):
            problems.append(
                "  WARNING: The Z switch setting '{}' is not recognized, so it is treated "
                "as max_refine. Choose on the Z Switch tab."
                .format(self.get_var('z_switch_mode', 'off')))
        # A [stepper_z] homing on the [probe] switch gets no BBox guard in any mode. A
        # WARNING, not an ERROR: an ordinary probe-homed printer must still be able to run.
        if 'probe' in raw and _bt_is_probe_pin(
                raw.get('stepper_z', {}).get('endstop_pin', '')):
            park = str(self.get_var('idle_park_z', 'home')).strip().lower()
            problems.append(
                "  WARNING: [stepper_z] homes on the [probe] switch, with no BBox Launchpad tool "
                "check. If the switch only works with no tool mounted, G28 Z with a tool "
                "on drives the bed into the nozzle. Home Z on a max endstop, or confirm "
                "the probe works with a tool mounted.{}".format(
                    "" if park == 'none' else
                    " The idle time-out homes Z too: set \"Z when idle\" to \"Leave Z\" "
                    "on the Toolchanger tab."))
        mode = self.z_mode()
        if mode == BT_Z_MODE_PLAIN:
            return problems

        if self.tool_button is None and self.tool_detect_mode() != 'none':
            # With tool_detect 'none' the missing switch is deliberate; the
            # 'none' warning below already says what the guards rely on.
            problems.append(
                "  WARNING: There is no tool detection switch, so BBox Launchpad can't tell whether "
                "a tool is mounted before probing.")
        if self.tool_detect_mode() == 'none':
            problems.append(
                "  WARNING: Tool detection is off, so probing relies on BBox Launchpad's own record "
                "of the mounted tool.")

        sx = self.get_var('z_switch_x', _BT_Z_SWITCH_PLACEHOLDER)
        sy = self.get_var('z_switch_y', _BT_Z_SWITCH_PLACEHOLDER)
        spot_ok = (self.x_min <= sx <= self.x_max and self.y_min <= sy <= self.y_max)
        if not spot_ok:
            if sx >= _BT_Z_SWITCH_PLACEHOLDER or sy >= _BT_Z_SWITCH_PLACEHOLDER:
                problems.append(
                    "  WARNING: The Z switch position is not set. Set it on the Z Switch "
                    "tab.")
            else:
                problems.append(
                    "  WARNING: The Z switch position (X {}, Y {}) is outside the axis "
                    "travel.".format(_bt_fmt_num(sx), _bt_fmt_num(sy)))

        # The mesh's zero point should be the calibrated spot, or it offsets the
        # height S was calibrated to. No reference point set = absolute mesh = fine.
        zref = raw.get('bed_mesh', {}).get('zero_reference_position')
        if zref and spot_ok:
            try:
                zx, zy = [float(v) for v in zref.split(',')[:2]]
            except ValueError:
                zx = zy = None
            if zx is not None and (abs(zx - sx) > 1.0 or abs(zy - sy) > 1.0):
                problems.append(
                    "  WARNING: The bed mesh zero point ({}, {}) differs from the Z "
                    "switch position ({}, {}), so the mesh will shift the calibrated "
                    "height. The calibration on the Z Switch tab can set it."
                    .format(*[_bt_fmt_num(v) for v in (zx, zy, sx, sy)]))

        # The switch triggers below the nozzle-touch height (S < 0), so Z must be
        # allowed to go there: max_refine probes down to position_min.
        probe = self.printer.lookup_object('probe', None)
        if probe is not None:
            s = probe.get_offsets()[2]
            try:
                pmin = float(raw.get('stepper_z', {}).get('position_min', 0))
            except ValueError:
                pmin = 0.0
            if pmin > s - 1.0:
                problems.append(
                    "  WARNING: The Z minimum ({}) may be too high to reach the Z switch: "
                    "it should be {} or lower. The calibration on the Z Switch tab can "
                    "lower it.".format(_bt_fmt_num(pmin), _bt_fmt_num(round(s - 2.0, 3))))
        return problems

    # --- Z PROBE CALIBRATION ---

    def ZPROBE_TOOL_OFFSET(self, gcmd):
        """
        Probes the physical Z position of the calibration switch placed on the bed.
        The toolhead must already be positioned directly over the switch (X/Y) and
        within 2–15 mm above it (Z) before calling this command.

        Performs multiple samples with tolerance checking, averages the results,
        and stores the raw physical Z trigger position in last_zprobe.
        The toolhead is returned to its pre-probe position when complete.

        Optional parameters (override bt_zprobe.cfg defaults):
          SPEED=<mm/s>    LIFT_SPEED=<mm/s>    SAMPLES=<n>
          TOLERANCE=<mm>  RETRIES=<n>
        """
        if self.zprobe_pin is None:
            raise gcmd.error(
                "ZPROBE_TOOL_OFFSET: Z probe not configured. "
                "Ensure bt_zprobe.cfg is included in your printer config.")

        toolhead = self.printer.lookup_object('toolhead')
        phoming = self.printer.lookup_object('homing')

        # Allow per-call parameter overrides
        speed        = gcmd.get_float('SPEED',        self.zprobe_speed,        above=0.)
        lift_speed   = gcmd.get_float('LIFT_SPEED',   self.zprobe_lift_speed,   above=0.)
        samples      = gcmd.get_int(  'SAMPLES',      self.zprobe_samples,      minval=1)
        tolerance    = gcmd.get_float('TOLERANCE',    self.zprobe_tolerance,    minval=0.)
        retries      = gcmd.get_int(  'RETRIES',      self.zprobe_retries,      minval=0)
        max_descend  = gcmd.get_float('MAX_DESCEND',  self.zprobe_max_descend,  above=0.)

        # Save physical start position so we can restore it after the full sequence
        start_pos = list(toolhead.get_position())

        gcmd.respond_info(
            "[BBOX] ZPROBE_TOOL_OFFSET: starting (samples={}, tolerance={:.4f}mm, "
            "speed={:.1f}mm/s)".format(samples, tolerance, speed))

        positions   = []
        retry_count = 0

        # An error anywhere in the probing (a failed probe move, too much spread after the
        # retries) would leave the head down on or near the probe. Lift it back to the start Z
        # before the error goes on: the caller now stops at the error instead of carrying on.
        try:
            while len(positions) < samples:
                # Target Z: clamp to [0, current_z) so we stay in range but descend far enough
                cur_pos  = list(toolhead.get_position())
                target_z = max(0.0, cur_pos[2] - max_descend)
                target   = [cur_pos[0], cur_pos[1], target_z, cur_pos[3]]
                #gcmd.respond_info("  probing from Z={:.4f} toward Z={:.4f}".format(cur_pos[2], target_z))

                try:
                    epos = phoming.probing_move(self.zprobe_pin, target, speed)
                except self.printer.command_error as e:
                    raise gcmd.error("ZPROBE_TOOL_OFFSET: probe move failed: {}".format(e))

                # epos[2] is the raw physical Z at trigger (no gcode offsets applied)
                phys_z = epos[2]
                positions.append(phys_z)
                gcmd.respond_info("  sample {}/{}: Z={:.4f}mm".format(
                    len(positions), samples, phys_z))

                # Check spread tolerance after each new sample
                if len(positions) > 1:
                    spread = max(positions) - min(positions)
                    if spread > tolerance:
                        retry_count += 1
                        if retry_count > retries:
                            raise gcmd.error(
                                "ZPROBE_TOOL_OFFSET: sample spread {:.4f}mm exceeds tolerance "
                                "{:.4f}mm after {} retr{}.".format(
                                    spread, tolerance, retries,
                                    "y" if retries == 1 else "ies"))
                        gcmd.respond_info(
                            "  spread {:.4f}mm exceeds tolerance — retry {}/{}".format(
                                spread, retry_count, retries))
                        positions = []

                # Lift back to start Z before the next sample (skip after the final good sample)
                if len(positions) < samples:
                    toolhead.manual_move([None, None, start_pos[2]], lift_speed)
                    toolhead.wait_moves()
        except Exception:
            self._zprobe_lift_after_failure(toolhead, start_pos[2], lift_speed)
            raise

        avg_z = sum(positions) / len(positions)
        gcmd.respond_info(
            "[BBOX] ZPROBE_TOOL_OFFSET: {} samples averaged → physical Z = {:.4f}mm".format(
                samples, avg_z))

        # Store result in _BT_VARIABLES
        self.set_var('last_zprobe', round(avg_z, 4))

        # Restore toolhead to pre-probe physical position
        toolhead.manual_move([start_pos[0], start_pos[1], start_pos[2]], lift_speed)
        toolhead.wait_moves()
        gcmd.respond_info(
            "[BBOX] ZPROBE_TOOL_OFFSET: complete. last_zprobe={:.4f}mm. "
            "Toolhead restored.".format(avg_z))

    def _zprobe_lift_after_failure(self, toolhead, z, speed):
        """Raise the head back to Z after a failed ZPROBE_TOOL_OFFSET. X and Y never change
        while probing, so a Z move is all it takes; up is the safe direction from on or near the
        probe. Never raises: it runs while the probe's own error is on its way out, and after a
        shutdown or MCU error the move fails too."""
        try:
            toolhead.manual_move([None, None, z], speed)
            toolhead.wait_moves()
        except Exception:
            logging.exception("[BBox] ZPROBE_TOOL_OFFSET: could not lift the toolhead after the error")

    def is_printing(self):
        """Checks if Klipper is currently executing a print job."""
        print_stats = self.printer.lookup_object('print_stats', None)
        if print_stats:
            # States include: "printing", "paused", "standby", "error", "complete"
            return print_stats.state == "printing"
        return False

    def _maybe_nozzle_wipe(self, physical_tool):
        """Run BT_NOZZLE_WIPE after a pickup when bt_nozzle_wipe.cfg is included,
        _BT_WIPE_VARIABLES.enabled is set, the tool's hotend is at least min_temp,
        and no BT_TEMP_HOLD is armed (a hold is ignored during a print, matching
        _PICKUP_SETUP). Returns True if a wipe was run.

        Looked up on every call rather than cached in __init__: the include is
        optional, and BT_RELOAD must pick up a config that has since gained it."""
        if self.printer.lookup_object('gcode_macro BT_NOZZLE_WIPE', None) is None:
            return False
        wipe_macro = self.printer.lookup_object('gcode_macro _BT_WIPE_VARIABLES', None)
        if wipe_macro is None:
            return False
        wvars = wipe_macro.variables
        if not int(wvars.get('enabled', 0)):
            return False

        print_stats = self.printer.lookup_object('print_stats', None)
        in_print = (print_stats is not None
                    and print_stats.state in ('printing', 'paused'))
        if float(self.get_var('temp_hold', 0) or 0) > 0 and not in_print:
            logging.info("[BBox] nozzle wipe skipped for T%d: BT_TEMP_HOLD armed",
                         physical_tool)
            return False

        heater_name = 'extruder' if physical_tool == 0 else 'extruder%d' % physical_tool
        heater = self.printer.lookup_object('heaters').heaters.get(heater_name)
        if heater is None:
            return False
        eventtime = self.printer.get_reactor().monotonic()
        temp, _target = heater.get_temp(eventtime)
        min_temp = float(wvars.get('min_temp', 190))
        if temp < min_temp:
            logging.info("[BBox] nozzle wipe skipped for T%d: %.1fC < min_temp %.1fC",
                         physical_tool, temp, min_temp)
            return False

        self.gcode.respond_info("[BBOX] Nozzle wipe T%d" % physical_tool)
        self.gcode.run_script_from_command('BT_NOZZLE_WIPE')
        return True

    def execute_move_and_wait(self, script):
        """Runs a G-code script and blocks Python until moves finish."""
        self.gcode.run_script_from_command(script)
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.wait_moves()

    def _handle_print_start(self, eventtime):
        # This method is called when a print starts, as registered in the proxy's __init__.
        # We can use this to reset the printing streak counter so that it only counts consecutive successes during a single print job.
        # We also use this opportunity to scan the G-code file for expected tool changes that we can expose to any user and report that to the console.
        print_stats = self.printer.lookup_object('print_stats')
        if not print_stats:
            self.gcode.respond_info("[BBOX] WARNING: print_stats object not found, unable to track printing streaks or expected tool changes.")
            return
        
        stats = print_stats.get_status(eventtime)
        if not stats:
            self.gcode.respond_info("[BBOX] WARNING: No active print job detected.")
            return
        
        # Check if a file is actually being processed
        # stats['state'] will be 'printing' for a file, but often 'standby' for G28
        if stats.get('state') != 'printing' or not stats.get('filename'):
            # This was likely a G28, a heater change, or a manual move
            return
            
        filename = stats.get('filename')
        if not filename:
            self.gcode.respond_info("[BBOX] WARNING: Active print job has no filename, unable to calculate expected tool changes.")
            return

        if filename:
            # Resolve the full path via virtual_sdcard
            sdcard = self.printer.lookup_object('virtual_sdcard')
            # Typically, Klipper stores files in a 'gcodes' folder defined in config
            # but using virtual_sdcard object is safer than assuming the 'config' folder
            full_path = os.path.join(sdcard.sdcard_dirname, filename)
            self.gcode.respond_info(f"[BBOX] Examining G-code file for expected tool changes: {full_path}")
            totalChanges = self.get_total_toolchanges(full_path)
            self.set_var('expected_changes', totalChanges)
            self.set_var('success_streak_printing', 0)
            # One write per print: from here on toolchanges go unrecorded (see
            # _save_last_tool), so a power loss is reported as "during a print".
            self._save_last_tool('printing', self.get_var('current_tool', -1), force=True)

    def get_total_toolchanges(self, filepath):
        # OrcaSlicer key we are looking for
        search_key = "; total filament change ="
        # 256KB buffer to clear thumbnails and config dumps
        buffer_size = 256 * 1024

        try:
            if not os.path.exists(filepath):
                self.gcode.respond_info(f"[BBOX] File not found: {filepath}")
                return 0

            with open(filepath, 'rb') as f:
                f.seek(0, os.SEEK_END)
                file_size = f.tell()
                
                seek_pos = max(0, file_size - buffer_size)
                f.seek(seek_pos, os.SEEK_SET)
                
                chunk = f.read(buffer_size).decode('utf-8', errors='ignore')
                
                # Use regex to find the number after the key
                # \s* handles any varying whitespace
                pattern = re.escape(search_key) + r"\s*(\d+)"
                match = re.search(pattern, chunk)
                
                if match:
                    return int(match.group(1))
                    
        except Exception as e:
            self.printer.add_log(f"BBox Toolchanger Error: {str(e)}")
            
        return 0
