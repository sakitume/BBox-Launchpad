# Nozzle alignment module for 3d kinematic probes.
#
# This module has been adapted from code written by Kevin O'Connor <kevin@koconnor.net> and Martin Hierholzer <martin@hierholzer.info>
# Sourced from https://github.com/ben5459/Klipper_ToolChanger/blob/master/probe_multi_axis.py
# Directly copied from (and modified against) viesturz/klipper-toolchanger's
# tools_calibrate.py: https://github.com/viesturz/klipper-toolchanger/blob/main/klipper/extras/tools_calibrate.py
# Modified 2026-08-14 for BBox Toolchanger: dropped TOOL_CALIBRATE_SAVE_TOOL_OFFSET
# (saved to printer.cfg; BBox persists offsets to variables.cfg via
# BT_SAVE_TOOL_OFFSET instead), and added a gcode_move.reset_last_position()
# call in locate_sensor() to fix stale toolhead-position tracking.
# Renamed 2026-11 from bbox_tools_calibrate.py; upstream command names replaced
# with BT_NOZZLE_PROBE_*.

import logging

direction_types = {'x+': [0, +1], 'x-': [0, -1], 'y+': [1, +1], 'y-': [1, -1],
                   'z+': [2, +1], 'z-': [2, -1]}

HINT_TIMEOUT = """
If the probe did not move far enough to trigger, then
consider reducing/increasing the axis minimum/maximum
position so the probe can travel further (the minimum
position can be negative).
"""


# --- Describing a failed or retried sample set ------------------------------------------------
# A probe point is measured several times and the samples must agree within samples_tolerance.
# When they don't, the message says which axis and pass, what the samples were, and what pattern
# they follow, because the pattern points at the cause (a loose tool, a dirty tip, an outlier).

AXIS_LETTERS = 'XYZ'


def describe_pass(direction):
    """Which measurement a probe direction belongs to, in words."""
    letter, sign = direction[0].upper(), direction[1]
    if letter == 'Z':
        return "Z height (the center touch, probing down)"
    return "%s edge (probing toward %s%s)" % (letter, sign, letter)


def sample_pattern(values):
    """What the samples look like, from every sample taken at this point. Returns
    (kind, text). kind is one of 'few', 'groups', 'outlier', 'drift', 'scattered'."""
    n = len(values)
    if n < 3:
        return 'few', ("too few samples to tell which one is right (%s)"
                       % ", ".join("%.4f" % v for v in values))
    s = sorted(values)
    spread = s[-1] - s[0]
    if spread <= 0:
        return 'scattered', "all samples are the same"
    gaps = [s[i + 1] - s[i] for i in range(n - 1)]
    gap = max(gaps)
    cut = gaps.index(gap) + 1
    if gap >= 0.6 * spread:
        low, high = s[:cut], s[cut:]
        center = lambda g: sum(g) / len(g)
        if min(len(low), len(high)) == 1:
            lone = low[0] if len(low) == 1 else high[0]
            rest = high if len(low) == 1 else low
            return 'outlier', ("one sample (%.4f) is %.3f mm away from the other %d (around %.4f)"
                               % (lone, gap, len(rest), center(rest)))
        return 'groups', ("the samples fall into two groups, %d around %.4f and %d around %.4f, "
                          "%.3f mm apart" % (len(low), center(low), len(high), center(high), gap))
    steps = [values[i + 1] - values[i] for i in range(n - 1)]
    if all(d >= 0 for d in steps) or all(d <= 0 for d in steps):
        return 'drift', ("the samples drift one way, from %.4f to %.4f" % (values[0], values[-1]))
    return 'scattered', "the samples are scattered with no clear groups"


_PATTERN_HINT = {
    'groups': ("Two groups like this can mean something takes up two positions: a tool that "
               "is not seated firmly, a nozzle tip with ooze or a blob on it, or the nozzle "
               "sliding on the probe. Widening the tolerance would hide it, not fix it."),
    'outlier': ("One odd sample among steady ones can be a nozzle that has not settled on the "
                "first touch; a retry often clears it."),
    'drift': ("A steady drift can mean the nozzle or probe is changing while it is probed "
              "(still heating, ooze building up)."),
    'scattered': "Noise this wide can mean the contact itself is unreliable (loose probe, "
                 "dirty tip, wiring).",
    'few': "",
}


def sample_failure_message(direction, attempts, tolerance, retries, last_pos=None,
                           tool_text=''):
    """The error for samples that still disagree after the allowed retries. `attempts` is the
    samples (along the probed axis) of every attempt, in order; `retries` how many were allowed."""
    last = attempts[-1]
    spread = max(last) - min(last)
    lines = ["Probe samples exceed samples_tolerance: %s." % describe_pass(direction)]
    if retries:
        lines.append("Tolerance %.3f mm; the samples still disagreed after %d retr%s (%d attempts)."
                     % (tolerance, retries, 'y' if retries == 1 else 'ies', len(attempts)))
    else:
        lines.append("Tolerance %.3f mm; retries are set to 0, so the first disagreement fails."
                     % tolerance)
    lines.append("Last attempt: %s (spread %.3f mm)."
                 % (", ".join("%.4f" % v for v in last), spread))
    if len(attempts) > 1:
        lines.append("Spread of each attempt: %s mm."
                     % ", ".join("%.3f" % (max(a) - min(a)) for a in attempts))
        same = [(i + 1, j + 1) for i in range(len(attempts)) for j in range(i + 1, len(attempts))
                if [round(v, 4) for v in attempts[i]] == [round(v, 4) for v in attempts[j]]]
        if same:
            lines.append("Attempts %d and %d gave identical samples: the difference repeats, "
                         "it is not random noise." % same[0])
    kind, text = sample_pattern([v for a in attempts for v in a])
    lines.append("Pattern: %s." % text)
    if _PATTERN_HINT[kind]:
        lines.append(_PATTERN_HINT[kind])
    where = []
    if last_pos is not None:
        where.append("last contact at X %.3f Y %.3f Z %.3f" % tuple(last_pos[:3]))
    if tool_text:
        where.append(tool_text)
    if where:
        lines.append("(%s)" % "; ".join(where))
    return "\n".join(lines)


def sample_retry_message(direction, samples, tolerance, retry, retries):
    return ("Probe samples exceed tolerance. Retrying (%d of %d)... %s: %s, spread %.3f mm > %.3f"
            % (retry, retries, describe_pass(direction).split(' (')[0],
               ", ".join("%.4f" % v for v in samples), max(samples) - min(samples), tolerance))


class NozzleProbe:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name()
        self.gcode_move = self.printer.load_object(config, "gcode_move")
        self.probe_multi_axis = PrinterProbeMultiAxis(config,
                                                      ProbeEndstopWrapper(
                                                          config, 'x'),
                                                      ProbeEndstopWrapper(
                                                          config, 'y'),
                                                      ProbeEndstopWrapper(
                                                          config, 'z'))
        self.probe_name = config.get('probe', 'probe')
        self.travel_speed = config.getfloat('travel_speed', 10.0, above=0.)
        self.spread = config.getfloat('spread', 5.0)
        self.lower_z = config.getfloat('lower_z', 0.5)
        self.lift_z = config.getfloat('lift_z', 1.0)
        self.trigger_to_bottom_z = config.getfloat('trigger_to_bottom_z',
                                                   default=0.0)
        self.lift_speed = config.getfloat('lift_speed',
                                          self.probe_multi_axis.lift_speed)
        self.final_lift_z = config.getfloat('final_lift_z', 4.0)
        self.sensor_location = None
        self.last_result = [0., 0., 0.]
        self.last_probe_offset = 0.
        # None until BT_NOZZLE_PROBE_QUERY has run, then True = triggered, False = open.
        self.last_query = None

        # Register commands
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command('BT_NOZZLE_PROBE_LOCATE',
                                    self.cmd_BT_NOZZLE_PROBE_LOCATE,
                                    desc=self.cmd_BT_NOZZLE_PROBE_LOCATE_help)
        self.gcode.register_command('BT_NOZZLE_PROBE_MEASURE',
                                    self.cmd_BT_NOZZLE_PROBE_MEASURE,
                                    desc=self.cmd_BT_NOZZLE_PROBE_MEASURE_help)
        self.gcode.register_command('BT_NOZZLE_PROBE_CALIBRATE_PROBE_Z',
                                    self.cmd_BT_NOZZLE_PROBE_CALIBRATE_PROBE_Z,
                                    desc=self.cmd_BT_NOZZLE_PROBE_CALIBRATE_PROBE_Z_help)
        self.gcode.register_command('BT_NOZZLE_PROBE_QUERY',
                                    self.cmd_BT_NOZZLE_PROBE_QUERY,
                                    desc=self.cmd_BT_NOZZLE_PROBE_QUERY_help)

    def geometry(self, gcmd):
        """The moves around the probe, each overridable on the command line.

        The BBox macros pass the values set on Setup > Sensors (the _BT_NOZZLE_PROBE_VARIABLES
        macro) as SPREAD=, LOWER_Z=, LIFT_Z=, FINAL_LIFT_Z=, TRAVEL_SPEED= and LIFT_SPEED=;
        the [bbox_nozzle_probe] options of the same names are the defaults for a command run
        by hand. A bigger probe ball needs a bigger SPREAD: it is measured from where the
        first Z touch landed, not from the ball's center."""
        return {
            'spread': gcmd.get_float('SPREAD', self.spread, above=0.),
            'lower_z': gcmd.get_float('LOWER_Z', self.lower_z, minval=0.),
            'lift_z': gcmd.get_float('LIFT_Z', self.lift_z, above=0.),
            'final_lift_z': gcmd.get_float('FINAL_LIFT_Z', self.final_lift_z,
                                           minval=0.),
            'travel_speed': gcmd.get_float('TRAVEL_SPEED', self.travel_speed,
                                           above=0.),
            'lift_speed': gcmd.get_float('LIFT_SPEED', self.lift_speed, above=0.),
        }

    def probe_xy(self, toolhead, top_pos, direction, gcmd, samples=None, geo=None):
        geo = geo or self.geometry(gcmd)
        offset = direction_types[direction]
        start_pos = list(top_pos)
        start_pos[offset[0]] -= offset[1] * geo['spread']
        toolhead.manual_move([None, None, top_pos[2] + geo['lift_z']],
                             geo['lift_speed'])
        toolhead.manual_move([start_pos[0], start_pos[1], None],
                             geo['travel_speed'])
        toolhead.manual_move([None, None, top_pos[2] - geo['lower_z']],
                             geo['lift_speed'])
        return self.probe_multi_axis.run_probe(direction, gcmd, samples=samples,
                                               max_distance=geo['spread'] * 1.8)[
            offset[0]]

    def calibrate_xy(self, toolhead, top_pos, gcmd, samples=None, geo=None):
        geo = geo or self.geometry(gcmd)
        left_x = self.probe_xy(toolhead, top_pos, 'x+', gcmd, samples=samples, geo=geo)
        right_x = self.probe_xy(toolhead, top_pos, 'x-', gcmd, samples=samples, geo=geo)
        near_y = self.probe_xy(toolhead, top_pos, 'y+', gcmd, samples=samples, geo=geo)
        far_y = self.probe_xy(toolhead, top_pos, 'y-', gcmd, samples=samples, geo=geo)
        return [(left_x + right_x) / 2., (near_y + far_y) / 2.]

    def locate_sensor(self, gcmd):
        geo = self.geometry(gcmd)
        toolhead = self.printer.lookup_object('toolhead')
        position = toolhead.get_position()
        downPos = self.probe_multi_axis.run_probe("z-", gcmd, samples=1)
        center_x, center_y = self.calibrate_xy(toolhead, downPos, gcmd,
                                               samples=1, geo=geo)

        toolhead.manual_move([None, None, downPos[2] + geo['lift_z']],
                             geo['lift_speed'])
        toolhead.manual_move([center_x, center_y, None], geo['travel_speed'])
        center_z = self.probe_multi_axis.run_probe("z-", gcmd, speed_ratio=0.5)[
            2]
        # Now redo X and Y, since we have a more accurate center.
        center_x, center_y = self.calibrate_xy(toolhead,
                                               [center_x, center_y, center_z],
                                               gcmd, geo=geo)

        # rest above center
        position[0] = center_x
        position[1] = center_y
        position[2] = center_z + geo['final_lift_z']
        toolhead.manual_move([None, None, position[2]], geo['lift_speed'])
        toolhead.manual_move([position[0], position[1], None],
                             geo['travel_speed'])
        toolhead.set_position(position)
        # manual_move()/set_position() reposition the toolhead without telling
        # gcode_move, so its tracked "last position" goes stale here. Resync it
        # now so anything reading printer.gcode_move.gcode_position right after
        # this command (e.g. BBox's toolchange saved_x/y/z capture) sees the
        # real parked position instead of wherever the last real G1/G0 left off.
        self.gcode_move.reset_last_position()
        return [center_x, center_y, center_z]

    cmd_BT_NOZZLE_PROBE_LOCATE_help = ("Locate the nozzle probe with the current tool and "
                                       "keep the result as the baseline. Use it with T0.")

    def cmd_BT_NOZZLE_PROBE_LOCATE(self, gcmd):
        self.last_result = self.locate_sensor(gcmd)
        self.sensor_location = list(self.last_result)
        self.gcode.respond_info("Sensor location at %.6f,%.6f,%.6f"
                                % (self.last_result[0], self.last_result[1],
                                   self.last_result[2]))

    cmd_BT_NOZZLE_PROBE_MEASURE_help = ("Measure the current tool's X/Y/Z offset relative to the "
                                        "T0 baseline (does not save it)")

    def cmd_BT_NOZZLE_PROBE_MEASURE(self, gcmd):
        if not self.sensor_location:
            raise gcmd.error(
                "No recorded T0 baseline, please run BT_NOZZLE_PROBE_LOCATE "
                "(or BT_NOZZLE_PROBE_BASELINE) with T0 first")
        location = self.locate_sensor(gcmd)
        self.last_result = [location[i] - self.sensor_location[i] for i in
                            range(3)]
        self.gcode.respond_info("Tool offset is %.6f,%.6f,%.6f"
                                % (self.last_result[0], self.last_result[1],
                                   self.last_result[2]))

    cmd_BT_NOZZLE_PROBE_CALIBRATE_PROBE_Z_help = ("Calibrate the Z offset of the [probe] against "
                                                  "the nozzle tip using this nozzle probe")

    def cmd_BT_NOZZLE_PROBE_CALIBRATE_PROBE_Z(self, gcmd):
        toolhead = self.printer.lookup_object('toolhead')
        probe = self.printer.lookup_object(self.probe_name)
        start_pos = toolhead.get_position()
        nozzle_z = self.probe_multi_axis.run_probe("z-", gcmd, speed_ratio=0.5)[
            2]
        # now move down with the tool probe
        probe_session = probe.start_probe_session(gcmd)
        probe_session.run_probe(gcmd)
        probe_z = probe_session.pull_probed_results()[0][2]
        probe_session.end_probe_session()

        z_offset = probe_z - nozzle_z + self.trigger_to_bottom_z
        self.last_probe_offset = z_offset
        self.gcode.respond_info(
            "%s: z_offset: %.3f\n"
            "The SAVE_CONFIG command will update the printer config file\n"
            "with the above and restart the printer." % (
            self.probe_name, z_offset))
        config_name = gcmd.get("PROBE", default=self.probe_name)
        if config_name:
            configfile = self.printer.lookup_object('configfile')
            configfile.set(config_name, 'z_offset', "%.6f" % (z_offset,))
        # back to start pos
        toolhead.move(start_pos, gcmd.get_float('TRAVEL_SPEED', self.travel_speed,
                                                above=0.))
        toolhead.set_position(start_pos)

    def get_status(self, eventtime):
        # Fresh lists every call: Klipper sends subscribers only the fields that differ
        # from the previous result, so returning the internal list objects would make an
        # in-place change compare equal to itself and never reach the sidecar.
        return {'last_result': list(self.last_result),
                'last_probe_offset': self.last_probe_offset,
                'last_x_result': self.last_result[0],
                'last_y_result': self.last_result[1],
                'last_z_result': self.last_result[2],
                # The T0 baseline (None until located; lost on a Klipper restart).
                'baseline': (list(self.sensor_location)
                             if self.sensor_location else None),
                # Reading of the last BT_NOZZLE_PROBE_QUERY: True triggered, False open.
                'last_query': self.last_query}

    cmd_BT_NOZZLE_PROBE_QUERY_help = "Return the state of the nozzle probe (open / TRIGGERED)"

    def cmd_BT_NOZZLE_PROBE_QUERY(self, gcmd):
        toolhead = self.printer.lookup_object('toolhead')
        print_time = toolhead.get_last_move_time()
        # Check the state of each axis probe (x, y, z)
        endstop_states = [probe.query_endstop(print_time)
                          for probe in self.probe_multi_axis.mcu_probe]
        self.last_query = bool(any(endstop_states))
        gcmd.respond_info("Nozzle probe: %s" % (["open", "TRIGGERED"][self.last_query]))

class PrinterProbeMultiAxis:
    def __init__(self, config, mcu_probe_x, mcu_probe_y, mcu_probe_z):
        self.printer = config.get_printer()
        self.name = config.get_name()
        self.mcu_probe = [mcu_probe_x, mcu_probe_y, mcu_probe_z]
        self.speed = config.getfloat('speed', 5.0, above=0.)
        self.lift_speed = config.getfloat('lift_speed', self.speed, above=0.)
        self.max_travel = config.getfloat("max_travel", 4, above=0)
        self.last_state = False
        self.last_result = [0., 0., 0.]
        self.last_x_result = 0.
        self.last_y_result = 0.
        self.last_z_result = 0.
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode_move = self.printer.load_object(config, "gcode_move")

        # Multi-sample support (for improved accuracy)
        self.sample_count = config.getint('samples', 1, minval=1)
        self.sample_retract_dist = config.getfloat('sample_retract_dist', 2.,
                                                   above=0.)
        atypes = {'median': 'median', 'average': 'average'}
        self.samples_result = config.getchoice('samples_result', atypes,
                                               'average')
        self.samples_tolerance = config.getfloat('samples_tolerance', 0.100,
                                                 minval=0.)
        self.samples_retries = config.getint('samples_tolerance_retries', 0,
                                             minval=0)
        # Register xyz_virtual_endstop pin
        self.printer.lookup_object('pins').register_chip('probe_multi_axis',
                                                         self)

    def setup_pin(self, pin_type, pin_params):
        if pin_type != 'endstop' or pin_params['pin'] != 'xy_virtual_endstop':
            raise pins.error("Probe virtual endstop only useful as endstop pin")
        if pin_params['invert'] or pin_params['pullup']:
            raise pins.error("Can not pullup/invert probe virtual endstop")
        return self.mcu_probe

    def get_lift_speed(self, gcmd=None):
        if gcmd is not None:
            return gcmd.get_float("LIFT_SPEED", self.lift_speed, above=0.)
        return self.lift_speed

    def _probe(self, speed, axis, sense, max_distance):
        phoming = self.printer.lookup_object('homing')
        pos = self._get_target_position(axis, sense, max_distance)
        try:
            epos = phoming.probing_move(self.mcu_probe[axis], pos, speed)
        except self.printer.command_error as e:
            reason = str(e)
            if "Timeout during endstop homing" in reason:
                reason += HINT_TIMEOUT
            raise self.printer.command_error(reason)
        # self.gcode.respond_info("probe at %.3f,%.3f is z=%.6f"
        self.gcode.respond_info("Probe made contact at %.6f,%.6f,%.6f"
                                % (epos[0], epos[1], epos[2]))
        return epos[:3]

    def _get_target_position(self, axis, sense, max_distance):
        toolhead = self.printer.lookup_object('toolhead')
        curtime = self.printer.get_reactor().monotonic()
        if 'x' not in toolhead.get_status(curtime)['homed_axes'] or \
                'y' not in toolhead.get_status(curtime)['homed_axes'] or \
                'z' not in toolhead.get_status(curtime)['homed_axes']:
            raise self.printer.command_error("Must home before probe")
        pos = toolhead.get_position()
        kin_status = toolhead.get_kinematics().get_status(curtime)
        if 'axis_minimum' not in kin_status or 'axis_minimum' not in kin_status:
            raise self.gcode.error(
                "The nozzle probe only works with cartesian kinematics")
        if sense > 0:
            pos[axis] = min(pos[axis] + max_distance,
                            kin_status['axis_maximum'][axis])
        else:
            pos[axis] = max(pos[axis] - max_distance,
                            kin_status['axis_minimum'][axis])
        return pos

    def _move(self, coord, speed):
        self.printer.lookup_object('toolhead').manual_move(coord, speed)

    def _calc_mean(self, positions):
        count = float(len(positions))
        return [sum([pos[i] for pos in positions]) / count
                for i in range(3)]

    def _calc_median(self, positions, axis):
        axis_sorted = sorted(positions, key=(lambda p: p[axis]))
        middle = len(positions) // 2
        if (len(positions) & 1) == 1:
            # odd number of samples
            return axis_sorted[middle]
        # even number of samples
        return self._calc_mean(axis_sorted[middle - 1:middle + 1])

    def _mounted_tool_text(self):
        """Which tool BBox says is mounted, for an error message (empty if unknown)."""
        macro = self.printer.lookup_object('gcode_macro _BT_VARIABLES', None)
        tool = getattr(macro, 'variables', {}).get('current_tool') if macro else None
        if not isinstance(tool, int):
            return ''
        return "mounted tool: none" if tool == -1 else "mounted tool: T%d" % tool

    def run_probe(self, direction, gcmd, speed_ratio=1.0, samples=None,
                  max_distance=100.0):
        speed = gcmd.get_float("PROBE_SPEED", self.speed,
                               above=0.) * speed_ratio
        if direction not in direction_types:
            raise self.printer.command_error("Wrong value for DIRECTION.")

        logging.info("run_probe direction = %s" % (direction,))

        (axis, sense) = direction_types[direction]

        logging.info("run_probe axis = %d, sense = %d" % (axis, sense))

        lift_speed = self.get_lift_speed(gcmd)
        # An explicit `samples` (the quick first passes ask for 1) wins over SAMPLES=,
        # which therefore sets only the full-accuracy passes.
        sample_count = (samples if samples else
                        gcmd.get_int("SAMPLES", self.sample_count, minval=1))
        sample_retract_dist = gcmd.get_float("SAMPLE_RETRACT_DIST",
                                             self.sample_retract_dist, above=0.)
        samples_tolerance = gcmd.get_float("SAMPLES_TOLERANCE",
                                           self.samples_tolerance, minval=0.)
        samples_retries = gcmd.get_int("SAMPLES_TOLERANCE_RETRIES",
                                       self.samples_retries, minval=0)
        samples_result = gcmd.get("SAMPLES_RESULT", self.samples_result)

        probe_start = self.printer.lookup_object('toolhead').get_position()
        retries = 0
        positions = []
        attempts = []     # the samples of every attempt, for the message if it fails
        while len(positions) < sample_count:
            # Probe position
            pos = self._probe(speed, axis, sense, max_distance)
            positions.append(pos)
            # Check samples tolerance
            axis_positions = [p[axis] for p in positions]
            if max(axis_positions) - min(axis_positions) > samples_tolerance:
                attempts.append(list(axis_positions))
                if retries >= samples_retries:
                    raise gcmd.error(sample_failure_message(
                        direction, attempts, samples_tolerance, samples_retries,
                        last_pos=pos, tool_text=self._mounted_tool_text()))
                retries += 1
                gcmd.respond_info(sample_retry_message(
                    direction, axis_positions, samples_tolerance, retries, samples_retries))
                positions = []
            # Retract
            if len(positions) < sample_count:
                liftpos = probe_start
                liftpos[axis] = pos[axis] - sense * sample_retract_dist
                self._move(liftpos, lift_speed)
        # Calculate and return result
        if samples_result == 'median':
            return self._calc_median(positions, axis)
        return self._calc_mean(positions)


# Endstop wrapper that enables probe specific features
class ProbeEndstopWrapper:
    def __init__(self, config, axis):
        self.printer = config.get_printer()
        self.axis = axis
        self.idex = config.has_section('dual_carriage') or config.has_section('dual_carriage u')
        # Create an "endstop" object to handle the probe pin
        ppins = self.printer.lookup_object('pins')
        pin = config.get('pin')
        ppins.allow_multi_use_pin(pin.replace('^', '').replace('!', ''))
        pin_params = ppins.lookup_pin(pin, can_invert=True, can_pullup=True)
        mcu = pin_params['chip']
        self.mcu_endstop = mcu.setup_pin('endstop', pin_params)
        self.printer.register_event_handler('klippy:mcu_identify',
                                            self._handle_mcu_identify)
        # Wrappers
        self.get_mcu = self.mcu_endstop.get_mcu
        self.add_stepper = self.mcu_endstop.add_stepper
        self.get_steppers = self._get_steppers
        self.home_start = self.mcu_endstop.home_start
        self.home_wait = self.mcu_endstop.home_wait
        self.query_endstop = self.mcu_endstop.query_endstop

    def _get_steppers(self):
        if self.idex and self.axis == 'x':
            dual_carriage = self.printer.lookup_object('dual_carriage')
            axis = "xyz".index(self.axis)
            prime_rail = dual_carriage.get_primary_rail(axis)
            return prime_rail.get_steppers()
        else:
            return self.mcu_endstop.get_steppers()

    def _handle_mcu_identify(self):
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        for stepper in kin.get_steppers():
            if stepper.is_active_axis(self.axis):
                self.add_stepper(stepper)

    def get_position_endstop(self):
        return 0.


def load_config(config):
    return NozzleProbe(config)
