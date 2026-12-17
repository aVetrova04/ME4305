#!/usr/bin/env python3
"""Collect Lab 09 observer PI results and generate the matched comparisons."""
import argparse
from contextlib import ExitStack
import csv
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import re
from shutil import copy2
from statistics import mean, pstdev
import sys
from time import monotonic, monotonic_ns, sleep
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parent
SCRIPT = Path(__file__).name
BUILD = 'lab09-step6-10ms-observer-pi'
PORT = '/dev/cu.usbmodem205D32904E332'
BAUD = 115200
SPEEDS = (2, 12)
TICK_US = 10000
REST_MS = 500
RUN_MS = 1500
COLUMNS = ('time_s', 'setpoint_rad_s', 'feedback_rad_s', 'estimated_rad_s',
           'limited_voltage_V')
PI_CHECKS = ('accumulate', 'upper_hold', 'lower_hold', 'upper_unwind',
             'lower_unwind', 'reset', 'isolation')
SURFACE = 'lab track surface, clear straight section'
LOADING = 'Romi only; no added weight; connected USB cable with slack'


class Reader:
    # keep partial lines between reads, including a repl prompt without a newline
    def __init__(self, ser, log):
        self.ser, self.log = ser, log
        self.pending = bytearray()

    def read_line(self, timeout=10):
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            if b'\n' in self.pending:
                raw, _, rest = self.pending.partition(b'\n')
                self.pending = bytearray(rest)
                line = raw.decode('utf-8', 'replace').strip()
            elif self.pending and re.fullmatch(rb'(?:\s*>>>)+\s*', self.pending):
                self.pending.clear()
                line = '>>>'
            else:
                self.pending.extend(self.ser.read(max(1, min(self.ser.in_waiting, 1024))))
                if len(self.pending) > 8192:
                    raise ValueError('serial line too long')
                continue
            if not line:
                continue
            self.log.write(line + '\n')
            self.log.flush()
            return line
        raise TimeoutError('Romi did not send the expected response')


def wait_for(reader, prefix, timeout=10):
    end = monotonic() + timeout
    while monotonic() < end:
        line = reader.read_line(max(.01, end - monotonic()))
        if line.startswith(prefix):
            return line
        if line.startswith(('# LAB09 ERROR', 'Traceback', 'MemoryError', 'ValueError')):
            raise RuntimeError(line)
    raise TimeoutError('Expected ' + prefix)


def wait_for_repl(reader, timeout=10):
    # The old main.py may print a traceback while Ctrl-C returns to REPL.
    # It is safe to continue once MicroPython itself shows the prompt.
    end = monotonic() + timeout
    while monotonic() < end:
        line = reader.read_line(max(.01, end - monotonic()))
        if line.startswith('>>>'):
            return
    raise TimeoutError('No MicroPython REPL prompt after Ctrl-C')


def restart_and_wait_for_menu(reader, ports, port, serial_module):
    reader.ser.reset_input_buffer()
    reader.pending.clear()
    for attempt in range(2):
        if attempt:
            print('Romi is still at the REPL. Retrying the soft reboot once.')
        confirm_repl(reader)
        print('REPL confirmed. Sending Ctrl-D to start the saved firmware.')
        reader.ser.write(b'\x04')
        build = wait_for_boot(reader, ports, port, serial_module)
        if build is not None:
            return build
    raise RuntimeError('Romi stayed at the REPL after two reset attempts. '
                       'Start it in PuTTY and try --attach; see serial.log.')


def confirm_repl(reader):
    # ctrl-c clears any text typed at the prompt, including an old stop command
    for _ in range(2):
        reader.ser.write(b'\x03')
        try:
            wait_for_repl(reader, 4)
            nonce = str(monotonic_ns())
            marker = 'LAB09 REPL ' + nonce
            # the echo contains two strings; only the evaluated line is the marker
            reader.ser.write(("print('LAB09 REPL ' + '{}')\r".format(nonce)).encode('ascii'))
            end = monotonic() + 4
            while monotonic() < end:
                if reader.read_line(max(.01, end - monotonic())) == marker:
                    return
        except TimeoutError:
            pass
    raise TimeoutError('Could not confirm the MicroPython REPL; see serial.log')


def wait_for_boot(reader, ports, port, serial_module):
    end = monotonic() + 20
    last_prompt = None
    probe_at = monotonic() + 3
    probed = False
    traceback_lines = []
    while monotonic() < end:
        try:
            line = reader.read_line(.5)
        except TimeoutError:
            if last_prompt is not None and monotonic() - last_prompt >= 2:
                if traceback_lines:
                    raise RuntimeError('Firmware startup traceback:\n' + '\n'.join(traceback_lines))
                return None
            if last_prompt is None and not probed and monotonic() >= probe_at:
                # h only requests the ready marker when the Lab 09 task is idle
                reader.ser.write(b'h')
                probed = True
            continue
        except (serial_module.SerialException, OSError):
            reopen_port(reader, ports, port, serial_module)
            last_prompt = None
            probe_at = monotonic() + 1
            probed = False
            continue
        if line.startswith('# LAB09 READY '):
            return line.split()[-1]
        if line.startswith('Traceback'):
            traceback_lines = []
        if line.startswith('Traceback') or traceback_lines:
            traceback_lines.append(line)
        if re.match(r'^\w+(?:Error|Exception)(?::|$)', line):
            raise RuntimeError('Firmware startup failed: ' + line)
        if line.startswith('>>>'):
            # a delayed prompt alone does not mean the firmware exited
            last_prompt = monotonic()
            continue
        last_prompt = None
        if 'Enter command (' in line:
            raise RuntimeError('Old UI is running. Copy the final firmware .py files to Romi first.')
    detail = '\n' + '\n'.join(traceback_lines) if traceback_lines else ''
    raise TimeoutError('No Lab 09 ready marker after Ctrl-D; see serial.log.' + detail)


def reopen_port(reader, ports, port, serial_module):
    reader.ser.close()
    end = monotonic() + 10
    while True:
        try:
            reader.ser = ports.enter_context(serial_module.Serial(
                port, BAUD, timeout=.2, write_timeout=2))
            reader.pending.clear()
            return
        except (serial_module.SerialException, OSError):
            if monotonic() >= end:
                raise
            sleep(.25)


def attach_to_menu(reader):
    reader.ser.reset_input_buffer()
    print('Checking for the running Lab 09 firmware without rebooting.')
    reader.ser.write(b'h')
    try:
        return wait_for(reader, '# LAB09 READY ', 5).split()[-1]
    except TimeoutError:
        raise TimeoutError('No Lab 09 ready reply. In PuTTY, start the firmware and '
                           'wait for # LAB09 READY, then close PuTTY and rerun --attach.') from None


def set_trial(reader, config):
    # one-character commands have no ending; the multi-character value uses CR
    reader.ser.write(b'd')
    wait_for(reader, '# LAB09 CONFIGURE')
    reader.ser.write((json.dumps(config, separators=(',', ':')) + '\r').encode('ascii'))
    line = wait_for(reader, '# LAB09 CONFIG ')
    accepted = json.loads(line[len('# LAB09 CONFIG '):])
    if accepted != config:
        raise ValueError('Romi accepted different settings')


def profile_block(reader):
    lines = []
    deadline = monotonic() + 10
    while monotonic() < deadline:
        line = reader.read_line(max(.01, deadline - monotonic()))
        if line == '# LAB09 PROFILE END':
            return lines
        if line.startswith(('# LAB09 ERROR', 'Traceback')):
            raise RuntimeError(line)
        lines.append(line)
    raise TimeoutError('The scheduler profile did not end; see serial.log')


def board_checks(reader, log_path):
    def read_checks():
        lines = log_path.read_text(encoding='utf-8').splitlines()
        result = {}
        for prefix in ('# LAB09 NUMERIC PASS ', '# LAB09 NUMERIC current ',
                       '# LAB09 NUMERIC next ', '# LAB09 PI PASS '):
            values = [line[len(prefix):] for line in lines if line.startswith(prefix)]
            if values:
                result[prefix.strip()] = values[-1]
        return result

    result = read_checks()
    if len(result) != 4:
        # An already running board may have printed these before connecting.
        reader.ser.write(b'n')
        wait_for(reader, '# LAB09 PI PASS ', 15)
        result = read_checks()
    if result.get('# LAB09 NUMERIC PASS') != 'Ts_ms=10':
        raise ValueError('The board did not pass the 10 ms observer check')
    if tuple(result.get('# LAB09 PI PASS', '').split()) != PI_CHECKS:
        raise ValueError('The board did not pass all PI checks')
    vectors = []
    for label, expected in [('current', (1, .2, -.5)),
                            ('next', (1.2721924518, .2163847880, -.4165700690))]:
        actual = json.loads(result['# LAB09 NUMERIC ' + label])
        if len(actual) != 3 or any(not math.isclose(x, y, rel_tol=0, abs_tol=1e-5)
                                   for x, y in zip(actual, expected)):
            raise ValueError('Unexpected observer ' + label + ' numeric vector')
        vectors.append(actual)
    print('On-board checks passed: 10 ms observer vectors, PI integration, limits, unwind, and reset.')
    return {'observer_pass': True, 'observer_period_ms': 10,
            'observer_current': vectors[0], 'observer_next': vectors[1],
            'pi_pass': list(PI_CHECKS)}


def collect(reader, config, expected_reason='complete'):
    profile = []
    before = monotonic() + (config['rest_ms'] + config['duration_ms']) / 1000 + 15
    while monotonic() < before:
        line = reader.read_line(max(.01, before - monotonic()))
        if line == '# LAB09 PROFILE BEGIN':
            profile = profile_block(reader)
        elif line == '# LAB09 BEGIN':
            break
        elif line.startswith(('# LAB09 ERROR', 'Traceback', '>>>')):
            raise RuntimeError('Romi stopped before the dataset: ' + line)
    else:
        raise TimeoutError('Missing start-of-dataset marker; see serial.log')

    metadata, header_seen, rows = None, False, []
    deadline = monotonic() + 20
    while monotonic() < deadline:
        line = reader.read_line(max(.01, deadline - monotonic()))
        if line.startswith('# LAB09 END '):
            reason = line[len('# LAB09 END '):]
            break
        if line.startswith(('# LAB09 ERROR', 'Traceback', '>>>')):
            raise RuntimeError(line)
        if line.startswith('# {'):
            if metadata is not None or header_seen:
                raise ValueError('Duplicate or misplaced metadata')
            metadata = json.loads(line[2:])
        elif line == ','.join(COLUMNS):
            if header_seen or metadata is None:
                raise ValueError('Duplicate or misplaced data header')
            header_seen = True
        elif header_seen and not line.startswith('#'):
            values = tuple(float(x) for x in line.split(','))
            if len(values) != len(COLUMNS) or not all(math.isfinite(x) for x in values):
                raise ValueError('Malformed or nonfinite response row')
            rows.append(values)
    else:
        raise TimeoutError('Missing end-of-dataset marker; see serial.log')
    if metadata is None or not header_seen:
        raise ValueError('Missing response metadata or data header')
    if reason != expected_reason or metadata.get('stop_reason') != reason:
        raise RuntimeError('Board stopped with {}. Raw output is in serial.log.'.format(reason))
    for key, expected in config.items():
        if metadata.get(key) != expected:
            raise ValueError('Board dataset configuration differs: ' + key)
    required = {'controller': 'PI', 'controller_feedback': 'observer',
                'motor_period_ms': 10, 'observer_period_ms': 10, 'controller_period_ms': 10,
                'observer_enabled': True, 'observer_design': 'A', 'counts_per_rev': 1440,
                'velocity_window': 'one encoder update; measured dt',
                'feedback': 'encoder finite difference',
                'voltage': 'post-limit duty-equivalent volts',
                'ki_convention': 'per-sample error sum; Ki already includes Ts',
                'line_correction': False, 'heading_correction': False}
    if any(metadata.get(key) != value for key, value in required.items()):
        raise ValueError('Wrong controller, observer, signal units, or test mode')
    validate_samples(metadata, rows, COLUMNS)
    return metadata, rows, profile


def validate_samples(meta, rows, columns):
    """Validate complete runs and the intentionally shortened abort check."""
    if len(rows) != meta['samples'] or len(rows) < 10:
        raise ValueError('Missing samples')
    if not all(len(r) == len(columns) and all(math.isfinite(x) for x in r) for r in rows):
        raise ValueError('Nonfinite or malformed samples')
    if rows[0][0] < 0 or any(b[0] <= a[0] for a, b in zip(rows, rows[1:])):
        raise ValueError('Time stamps must increase')
    try:
        step = next(i for i, row in enumerate(rows) if row[1] != 0)
    except StopIteration:
        raise ValueError('The captured test never reached the motion step') from None
    if step < 2 or any(row[1] != meta['speed'] for row in rows[step:]):
        raise ValueError('Unexpected velocity step')
    if not .45 <= rows[step][0] <= .58:
        raise ValueError('Velocity step did not start after the expected half-second rest')
    if any(not meta['vmin'] - 1e-5 <= row[-1] <= meta['vmax'] + 1e-5 for row in rows):
        raise ValueError('Voltage exceeded the commanded range')
    if max(abs(row[-1]) for row in rows[:step]) > .01:
        raise ValueError('Applied voltage was nonzero during the initial rest segment')
    if max(abs(row[2]) for row in rows[:step]) > .3:
        raise ValueError('Selected wheel was moving during initial rest')
    total = (meta['rest_ms'] + meta['duration_ms']) / 1000
    if meta['stop_reason'] == 'complete' and abs(rows[-1][0] - total) > .1:
        raise ValueError('Incorrect finite test duration')
    return step


def timing_report(meta, rows):
    """Use observed gaps and work, without adding maxima from different ticks."""
    expected = round((meta['rest_ms'] + meta['duration_ms']) * 1000 / TICK_US)
    summary, labels, repeat_warnings, blockers = {}, [], [], []
    for wheel in ('left', 'right'):
        t = meta['timing_' + wheel]
        summary[wheel] = t
        print('  {}: {} samples, {:.3f} ms mean / {:.3f} ms max; {} gaps >11 ms.'.format(
            wheel.capitalize(), t['samples'], t['mean_gap_us']/1000,
            t['max_gap_us']/1000, t['gaps_over_11ms']))
        if t['gaps_over_11ms']:
            labels.append('{} wheel had {} gaps over 11 ms (max {:.3f} ms)'.format(
                wheel, t['gaps_over_11ms'], t['max_gap_us']/1000))
        if not 9000 <= t['mean_gap_us'] <= 11000 or abs(t['samples'] - expected) > 4:
            blockers.append(wheel + ' sample count or mean interval is inconsistent with 10 ms')
        if t['max_gap_us'] >= 20000:
            blockers.append(wheel + ' had an interval of at least two nominal periods (20 ms)')
        elif t['gaps_at_least_15ms'] >= 2:
            repeat_warnings.append('{} wheel had {} intervals of 15–20 ms (max {:.3f} ms)'.format(
                wheel, t['gaps_at_least_15ms'], t['max_gap_us']/1000))
        if t['max_exec_us'] >= TICK_US:
            blockers.append(wheel + ' measured motor-task work at or above 10 ms')
    selected_gaps = [round((b[0] - a[0]) * 1000000) for a, b in zip(rows, rows[1:])]
    summary['selected_csv_max_gap_us'] = max(selected_gaps)
    if max(selected_gaps) >= 20000:
        blockers.append('Selected-wheel CSV confirms a sample gap of at least 20 ms')
    elif sum(g >= 15000 for g in selected_gaps) >= 2:
        repeat_warnings.append('Selected-wheel CSV confirms repeated gaps of 15–20 ms')
    return {'timing': summary, 'jitter': labels, 'blockers': blockers,
            'repeat_warnings': repeat_warnings,
            'threshold_note': 'Collector review criteria, not a published grading threshold'}


def verify_profile(meta, profile):
    joined = '\n'.join(profile)
    wanted = ('Left_Motor', 'Right_Motor', 'User')
    warnings = []
    if not all(name in joined for name in wanted) or 'UNAVAILABLE' in joined:
        warnings.append('Course scheduler profile missing one or more task rows')
    if meta.get('profile_scope') != 'trial':
        warnings.append('Could not isolate profile to the active trial window')
    return warnings


def save_csv(path, meta, rows, conditions):
    with path.open('w', newline='', encoding='utf-8') as out:
        out.write('# ' + json.dumps({'firmware': meta, 'conditions': conditions}) + '\n')
        writer = csv.writer(out)
        writer.writerow(COLUMNS)
        writer.writerows(rows)


def read_reference(step, speed, top=None):
    if top is None:
        top = ROOT/'reference'
    names = {1: 'baseline', 4: 'step4_original_feedback', 5: 'step5_observer_feedback'}
    builds = {1: '83227f61eaa85767', 4: 'lab09-step4-10ms-gc1',
              5: 'lab09-step5-10ms-observer-p'}
    path = top / ('step' + str(step)) / '{}_left_{}rad_s.csv'.format(names[step], speed)
    with path.open(encoding='utf-8', newline='') as source:
        header = source.readline()
        if not header.startswith('# '):
            raise ValueError('Missing reference metadata: ' + path.name)
        settings = json.loads(header[2:])
        data = csv.reader(source)
        cols = COLUMNS if step != 1 else COLUMNS[:3] + COLUMNS[-1:]
        if tuple(next(data)) != cols:
            raise ValueError('Wrong reference columns: ' + path.name)
        rows = [tuple(map(float, row)) for row in data if row]
    meta, conditions = settings['firmware'], settings['conditions']
    common = {'build': builds[step], 'motor': 'left', 'speed': speed, 'mode': 'loaded',
              'stop_reason': 'complete', 'controller': 'P', 'motor_period_ms': 10,
              'controller_period_ms': 10, 'vmin': -6, 'vmax': 6, 'kp_left': 2, 'kp_right': 2,
              'battery': 7.65, 'rest_ms': REST_MS, 'duration_ms': RUN_MS,
              'line_correction': False, 'heading_correction': False, 'counts_per_rev': 1440,
              'velocity_window': 'one encoder update; measured dt', 'feedback': 'encoder finite difference'}
    if step in (4, 5):
        common.update(observer_enabled=True, observer_period_ms=10, observer_design='A',
                      controller_feedback='original' if step == 4 else 'observer')
    if any(meta.get(key) != value for key, value in common.items()):
        raise ValueError('Prior run does not match the selected condition: ' + path.name)
    if conditions.get('surface') != SURFACE or conditions.get('loading') != LOADING:
        raise ValueError('Prior run has different floor or load conditions: ' + path.name)
    validate_samples(meta, rows, cols)
    return meta, rows, path


def metrics(meta, rows):
    step = next(row[0] for row in rows if row[1] != 0)
    moving = [row for row in rows if row[0] >= step]
    late = [row for row in moving if row[0] >= rows[-1][0] - .5]
    near_rail = meta['battery'] / 100 + .00001
    return {'late_encoder_rad_s': mean(r[2] for r in late),
            'late_observer_rad_s': mean(r[3] for r in late),
            'late_voltage_V': mean(r[4] for r in late),
            'late_voltage_sd_V': pstdev(r[4] for r in late),
            'near_voltage_limit_samples': sum(
                r[4] >= meta['vmax']-near_rail or r[4] <= meta['vmin']+near_rail for r in moving),
            'moving_samples': len(moving), 'step_time_s': step}


def save_comparison(folder, speed, original, observer_p, meta, rows):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    from matplotlib.ticker import MaxNLocator, MultipleLocator

    series = [(original[0], original[1]), (observer_p[0], observer_p[1]), (meta, rows)]
    titles = ('Step 4: Encoder P (observer monitored)',
              'Step 5: Observer P',
              'Step 6: Observer PI')
    figure_font = 'DejaVu Sans'
    ink, muted = '#152637', '#4b5b6b'
    encoder_color, estimate_color, setpoint_color = '#203348', '#006b87', '#737c88'
    window_color, grid_color = '#ecf3f8', '#e3e9ef'
    voltage_colors = ('#687786', '#006b87', '#a84b20')
    voltage_styles = (':', (0, (5, 2)), '-')

    with plt.rc_context({'font.family': figure_font, 'font.size': 10.5,
                         'axes.labelcolor': ink, 'axes.axisbelow': True,
                         'axes.edgecolor': '#a6b4c1',
                         'xtick.color': muted, 'ytick.color': muted,
                         'axes.unicode_minus': True,
                         'figure.facecolor': 'white'}):
        fig, axes = plt.subplots(4, 1, sharex=True, figsize=(8.8, 9.5))
        fig.subplots_adjust(left=.114, right=.972, bottom=.134, top=.848, hspace=.50)
        volts = axes[-1]
        velocity_range = [v for _, dataset in series for row in dataset for v in row[1:4]]
        y0, y1 = min(0.0, min(velocity_range)), max(velocity_range)
        pad = max(.19, .084 * (y1 - y0))
        min_time, max_time = 0.0, 0.0
        signal_handles = []
        voltage_handles = []
        for num, (ax, (settings, dataset), title) in enumerate(zip(axes, series, titles)):
            stats = metrics(settings, dataset)
            t = [r[0] - stats['step_time_s'] for r in dataset]
            min_time, max_time = min(min_time, t[0]), max(max_time, t[-1])
            _, ref, enc, est, voltage = zip(*dataset)

            ax.axvspan(t[-1] - .5, t[-1], facecolor=window_color, lw=0, zorder=0)
            target, = ax.step(t, ref, where='post', label='Setpoint', color=setpoint_color,
                              linestyle=':', linewidth=1.4, zorder=2)
            measured, = ax.plot(t, enc, label='Encoder velocity', color=encoder_color,
                                linewidth=1.05, zorder=4)
            estimate, = ax.plot(t, est, label='Observer estimate', color=estimate_color,
                                linewidth=1.35, linestyle=(0, (5, 2)), zorder=3)
            if num == 0:
                signal_handles = [target, measured, estimate,
                                  Patch(facecolor=window_color, edgecolor='#c4d7e7',
                                        label='Final 0.5 s')]
            ax.set(ylabel='rad/s', ylim=(y0 - pad, y1 + pad))
            ax.yaxis.set_major_locator(MaxNLocator(nbins=4, min_n_ticks=3))
            ax.set_title(title, loc='left', color=ink, fontweight='bold', fontsize=12.5, pad=8)
            if speed == 2:
                peak = max(r[2] for dt, r in zip(t, dataset) if 0 <= dt < .4)
                focus = 'Launch peak: {:.2f} rad/s'.format(peak)
            else:
                focus = 'Final 0.5 s mean: {:.2f} rad/s'.format(stats['late_encoder_rad_s'])
            ax.set_title(focus, loc='right', color=muted, fontsize=10.5, pad=8)
            vline, = volts.step(t, voltage, where='post', linewidth=1.45,
                                color=voltage_colors[num], linestyle=voltage_styles[num],
                                label=titles[num].split(':', 1)[0], zorder=3+num)
            voltage_handles.append(vline)

        rail = volts.axhline(meta['vmax'], color='#9ba7b4', linestyle='--', linewidth=1,
                             label='Voltage limits', zorder=1)
        volts.axhline(meta['vmin'], color='#9ba7b4', linestyle='--', linewidth=1, zorder=1)
        volts.set_title('Voltage command (PWM equivalent)', loc='left', color=ink, fontweight='bold',
                        fontsize=12.5, pad=8)
        volts.set(ylabel='V', xlabel='Time from commanded step (s)',
                  ylim=(meta['vmin']-.60, meta['vmax']+.60))
        volts.yaxis.set_major_locator(MaxNLocator(nbins=4, min_n_ticks=3))
        volts.xaxis.set_major_locator(MultipleLocator(.25))
        for ax in axes:
            ax.grid(axis='y', color=grid_color, linewidth=.8)
            ax.axvline(0, color='#c1cbd6', linewidth=.8, zorder=1)
            for spine in ('top', 'right'):
                ax.spines[spine].set_visible(False)
            ax.tick_params(axis='both', color='#a6b4c1', length=3.5, pad=4)
        axes[-1].set_xlim(min_time - .016, max_time + .023)

        fig.text(.114, .974, '{:g} rad/s loaded step'.format(speed), color=ink,
                 fontsize=22, va='top', fontweight='bold')
        fig.text(.114, .935, 'Lab 0x09: left wheel on a straight track', va='top',
                 fontsize=11.5, color=muted)
        fig.legend(handles=signal_handles, ncol=4, frameon=False, loc='upper left',
                   bbox_to_anchor=(.109, .910), borderaxespad=0, columnspacing=1.1,
                   handlelength=2.45, handletextpad=.55, fontsize=10.3, labelcolor=ink)
        fig.legend(handles=voltage_handles + [rail], ncol=4, frameon=False,
                   loc='upper left', bbox_to_anchor=(.109, .079), borderaxespad=0,
                   handlelength=2.7, columnspacing=1.4, fontsize=10.2, labelcolor=ink)
        footer = [
            '10 ms nominal; voltage limits {:g} to {:g} V; P Kp = 2; '
            'PI Kp = {:g}, Ki = {:g} per sample.'
            .format(meta['vmin'], meta['vmax'], meta['kp_left'], meta['ki_left'])
        ]
        if meta['battery'] != 7.65:
            footer.append('Battery reference: 7.65 V (P), {:g} V (PI).'.format(meta['battery']))
        if meta.get('repeated_timing_warnings'):
            footer.append('Repeated timing gaps in the PI run are documented in the test configuration.')
        fig.text(.114, .017, '\n'.join(footer), va='bottom', fontsize=8.6, color=muted)
        path = folder / 'lab09_comparison_left_{}rad_s.png'.format(speed)
        fig.savefig(path, dpi=260)
        plt.close(fig)
        return path

def checksum(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path, obj):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(obj, indent=2) + '\n', encoding='utf-8')
    tmp.replace(path)


def save_checkpoint(folder, firmware, args):
    wanted = {'boot.py', 'main.py', 'ClosedLoop.py', 'EncoderDriver.py',
              'MotorDriver.py', 'observer.py', 'pi_check.py', 'taskbaseline.py',
              'taskmotor.py', 'lab09_build.json'}
    manifest = json.loads((firmware/'lab09_build.json').read_text(encoding='utf-8'))
    if manifest.get('build') != BUILD:
        raise ValueError('Use the firmware folder from the final Step 6 package')
    paths = {p.name:p for p in firmware.iterdir() if p.is_file() and
             (p.name in wanted or p.name in ('cotask.py', 'cotask.mpy'))}
    if not wanted <= paths.keys():
        raise ValueError('Missing from final firmware folder: ' +
                         ', '.join(sorted(wanted - paths.keys())))
    notes = (ROOT/SCRIPT, ROOT/'requirements.txt')
    with ZipFile(folder/'firmware_checkpoint.zip', 'w', ZIP_DEFLATED) as out:
        for p in paths.values():
            out.write(p, 'firmware/' + p.name)
        for p in notes:
            out.write(p, p.name)
        out.writestr('START_HERE.txt', (ROOT/'START_HERE.txt').read_text(encoding='utf-8')
                     .replace('romi_lab09_final.py', SCRIPT))
        # The collector needs these exact files to reproduce the comparisons.
        for path in sorted((ROOT/'reference').glob('step*/*')):
            if path.is_file():
                out.write(path, str(path.relative_to(ROOT)))
        command = 'python3 {} --kp {:g} --ki {:g} --battery {:g}'.format(
            SCRIPT, args.kp, args.ki, args.battery)
        if args.bench_only:
            command += ' --bench-only'
        if args.timing_review:
            command += ' --timing-review'
        out.writestr('REPEAT_THIS_RUN.txt',
                     'Use the instructions in START_HERE.txt.\n'
                     'Repeat this collection with the recorded settings:\n\n' + command + '\n')
    return {name:checksum(path) for name, path in sorted(paths.items())}


def confirm(prompt):
    return input(prompt + ' [y/n]: ').strip().lower() in ('y', 'yes')


def settings(args, motor, speed, mode, duration=RUN_MS):
    return dict(build=BUILD, motor=motor, speed=speed, mode=mode,
                kp_left=args.kp, kp_right=args.kp, ki_left=args.ki, ki_right=args.ki,
                vmin=-6, vmax=6, battery=args.battery, rest_ms=REST_MS,
                duration_ms=duration)


def start_trial(reader, config, abort=False):
    set_trial(reader, config)
    reader.ser.write(b'b')
    if abort:
        sleep(.90)
        reader.ser.write(b's')
    return collect(reader, config, 'operator_abort' if abort else 'complete')


def check_directions(rows, speed, label):
    moving = [row for row in rows if row[1] != 0]
    late = moving[len(moving)//2:]
    enc, est = [mean(row[i] for row in late) for i in (2, 3)]
    print('  Encoder / observer (late): {:.2f} / {:.2f} rad/s'.format(enc, est))
    if enc * speed <= 0 or est * speed <= 0:
        raise RuntimeError(label + ': encoder and observer signs do not confirm motion')
    return {'encoder_rad_s': enc, 'observer_rad_s': est}


def save_profile(folder, name, lines, meta):
    path = folder/(name + '_scheduler_profile.txt')
    path.write_text('Profile scope: {}\nController: {}\n'.format(
        meta.get('profile_scope', 'unspecified'), meta['controller']) +
        '\n'.join(lines) + '\n', encoding='utf-8')
    return path


def show_review(labels):
    for warning in labels:
        print('  Review:', warning)


def timing_gate(flags, run, label):
    if flags['blockers']:
        raise RuntimeError(label + ' timing blocker; data saved. ' + '; '.join(flags['blockers']))
    if not flags['repeat_warnings']:
        return
    if not run['timing_review_requested']:
        raise RuntimeError(label + ' has repeated sample gaps. Run Lab09 AutoDebug before '
                           'floor testing; see the saved timing report.')
    if not run['timing_review_acknowledged']:
        if not confirm('The 10 ms schedule did not hold on every tick. Record the timing limit '
                       'and continue collecting comparison evidence'):
            raise RuntimeError('Timing review not accepted; recorded data remain saved')
        run['timing_review_acknowledged'] = True
    run['timing_review_trials'].append(label)


def summarize(folder, run):
    report = ['ME 4305 LAB 0x09 - FINAL COLLECTION EVIDENCE',
              'Build: ' + BUILD,
              'Record: ' + ('collected' if run.get('complete') else 'incomplete or stopped for review'),
              'Mode: ' + run['mode'], '',
              'Encoder velocity is a measurement with quantization; the estimate is not ground truth.',
              '10 ms is the configured motor and observer period. The recorded gaps '
              'below describe actual execution and do not establish a hard deadline guarantee.', '']
    if run.get('error'):
        report += ['Stop reason: ' + run['error'], '']
    if any(trial['repeat_warnings'] for trial in run['timing_trials']):
        report += ['10 ms timing: periodicity was not maintained on every tick. '
                   'Use the actual timing below when reporting the results.', '']
    numeric = run.get('numeric_checks', {})
    if numeric:
        report += ['On-board observer matrix check (10 ms): PASS',
                   '  Current output: ' + str(numeric['observer_current']),
                   '  Next state: ' + str(numeric['observer_next']),
                   'On-board PI numeric checks: ' + ', '.join(numeric['pi_pass']), '']
    report += ['Startup: ' + run.get('startup_check', 'not verified'),
               'Directions explicitly verified: {} of 4'.format(len(run['raised_checks'])),
               'Operator stop: ' + run.get('operator_stop_check', 'not verified'),
               'Both-wheel automatic end: ' + run.get('bench_auto_stop', 'not verified'),
               'Scheduler dependency: ' + run.get('scheduler_dependency', 'not recorded'), '']
    for trial in run['timing_trials']:
        report.append(trial['name'] + ' | ' + trial['profile'])
        for wheel in ('left', 'right'):
            t = trial['timing'][wheel]
            report.append('  {}: {} samples, {:.3f} ms mean / {:.3f} ms max, '
                          '{} gaps >11 ms, {} gaps >=15 ms, {:.3f} ms maximum work.'.format(
                              wheel, t['samples'], t['mean_gap_us']/1000, t['max_gap_us']/1000,
                              t['gaps_over_11ms'], t['gaps_at_least_15ms'], t['max_exec_us']/1000))
        for item in trial['jitter'] + trial['repeat_warnings'] + trial['blockers'] + trial['profile_review']:
            report.append('  Review: ' + item)
        report.append('')
    for trial in run['loaded']:
        speed = trial['speed']
        report.append('Left wheel at {} rad/s:'.format(speed))
        for label, stats in trial['comparison_metrics'].items():
            report.append('  {}: last 0.5 s encoder {:.3f}, estimate {:.3f} rad/s; '
                          'voltage {:.3f} V mean / {:.3f} V spread (SD); '
                          '{} of {} motion samples within one PWM increment of the voltage limit.'.format(
                              label, stats['late_encoder_rad_s'], stats['late_observer_rad_s'],
                              stats['late_voltage_V'], stats['late_voltage_sd_V'],
                              stats['near_voltage_limit_samples'], stats['moving_samples']))
        report.append('')
    report += ['Review in the memo: what changed at each speed, the remaining physical '
               'limitation, and what the final timing check showed. Use the raw encoder traces '
               'with the observer estimates when interpreting speed.',
               'Arina: confirm the original motor-parameter source and final gain rationale/any '
               'tuning changes. Logan: retain the measured checks and trial conditions.',
               'Both: confirm access to the final checkpoint. No instrumented AutoDebug trial '
               'is required if final motion and timing are adequate.']
    (folder/'lab09_evidence_summary.txt').write_text('\n'.join(report) + '\n', encoding='utf-8')


def stage_submission(folder, firmware, refs, run):
    """Stage the requested individual files. Memo and saved MATLAB output are added later."""
    target = folder/'submission_files'
    target.mkdir()
    for step in (1, 4, 5):
        for speed in SPEEDS:
            path = refs[step, speed][2]
            copy2(path, target/path.name)
            if step == 1:
                copy2(path.with_suffix('.png'), target/path.with_suffix('.png').name)
    for trial in run['loaded']:
        for name in (trial['csv'], trial['plot']):
            copy2(folder/name, target/name)
    for p in sorted(firmware.glob('*.py')):
        if p.name in run['firmware_sha256']:
            copy2(p, target/p.name)
    copy2(ROOT/SCRIPT, target/SCRIPT)
    # Canvas accepts .txt. Include the actual older configuration, with a
    # clearly labeled JSON document for each checkpoint.
    with (target/'Lab09_Test_Configuration.txt').open('w', encoding='utf-8') as out:
        for step, name in [(1, 'baseline_config.json'), (4, 'step4_config.json'),
                           (5, 'step5_config.json')]:
            out.write('STEP {} - ARCHIVED CONFIGURATION\n'.format(step))
            out.write((ROOT/'reference'/('step'+str(step))/name).read_text(encoding='utf-8').rstrip())
            out.write('\n\n')
        out.write('STEP 6 - ACTUAL FINAL CONFIGURATION AND CHECKS\n')
        out.write(json.dumps(run, indent=2) + '\n')
    print('Individual data, plots and source:', target)


def select_port(request, list_ports):
    if request:
        return request
    detected = [p.device for p in list_ports.comports()
                if p.device.startswith('/dev/cu.') and
                ('usbmodem' in p.device.lower() or 'usbserial' in p.device.lower())]
    if PORT in detected:
        return PORT
    if len(detected) == 1:
        return detected[0]
    if not detected:
        raise RuntimeError('No Romi USB serial port found. Check USB/power or specify --port.')
    raise RuntimeError('More than one USB serial port. Use --port with the Romi port: ' +
                       ', '.join(detected))


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--port', help='USB serial port; automatic on Mac when unambiguous')
    cli.add_argument('--battery', type=float, default=7.65,
                     help='measured battery reference in volts (default: earlier 7.65 V reading)')
    cli.add_argument('--kp', type=float, default=2.0, help='Kp per wheel, default 2')
    cli.add_argument('--ki', type=float, default=.027, help='per-sample Ki per wheel, default .027')
    cli.add_argument('--bench-only', action='store_true', help='stay raised; do not drive on the track')
    cli.add_argument('--attach', action='store_true', help='use an already running Step 6 build')
    cli.add_argument('--timing-review', action='store_true',
                     help='opt in to documenting repeated 15–20 ms gaps; keep the other stop conditions')
    args = cli.parse_args(argv)
    if not 6 <= args.battery <= 12:
        cli.error('Battery reference must be 6–12 V for the ±6 V test.')
    if not (0 < args.kp <= 20 and 0 < args.ki <= .25):
        cli.error('Use 0 < Kp <= 20 and 0 < per-sample Ki <= 0.25.')
    try:
        import serial
        from serial.tools import list_ports
        if not args.bench_only:
            import matplotlib
    except ImportError:
        print('Install the requirements: python3 -m pip install -r requirements.txt', file=sys.stderr)
        return 2

    try:
        port = select_port(args.port, list_ports)
        refs = {} if args.bench_only else {
            (step, speed):read_reference(step, speed)
            for step in (1, 4, 5) for speed in SPEEDS}
        print('Lab 0x09 | observer PI | Kp {:g}, per-sample Ki {:g} | battery reference {:g} V.'
              .format(args.kp, args.ki, args.battery))
        print('Use the Step 5 track, no added load, and the same USB slack. If the battery reading '
              'has changed, restart with --battery and its measured voltage.')
        input('Raise both wheels, close PuTTY, and press Return: ')
    except (ValueError, RuntimeError, OSError, EOFError, KeyboardInterrupt) as error:
        print('Stopped before connecting:', str(error) or 'cancelled', file=sys.stderr)
        return 1

    folder = ROOT/'lab09_final_runs'/datetime.now().strftime('%Y-%m-%d_%H-%M-%S_%f')
    folder.mkdir(parents=True)
    firmware = ROOT/'firmware'
    conditions = dict(surface=SURFACE, loading=LOADING, battery_reference_V=args.battery,
                      battery_reference_source=('earlier measured reference, 7.65 V'
                          if args.battery == 7.65 else 'operator supplied updated reading'),
                      reference_battery_V=7.65,
                      controller_tuning=('trial settings selected by the operator' if
                          (args.kp, args.ki) != (2, .027) else
                          'Step 5 Kp retained; initial Ki from 2.7 V/rad times 0.010 s'),
                      team=['Logan Ribarich', 'Arina Vetrova'])
    run = dict(build=BUILD, complete=False, port=port,
               mode='bench only' if args.bench_only else 'bench and loaded comparison',
               conditions=conditions, configured_gains={'kp_each':args.kp, 'ki_each_per_sample':args.ki},
               raised_checks=[], timing_trials=[], loaded=[],
               timing_review_requested=args.timing_review, timing_review_acknowledged=False,
               timing_review_trials=[])
    config_path = folder/'step6_config.json'
    log_path = folder/'serial.log'
    reader, app_ready = None, False
    try:
        run['firmware_sha256'] = save_checkpoint(folder, firmware, args)
        run['prior_data_sha256'] = {p.name:checksum(p) for _, _, p in refs.values()}
        run['scheduler_dependency'] = next(
            (name for name in ('cotask.py', 'cotask.mpy') if name in run['firmware_sha256']),
            'Board course cotask, not present as a source file in this package')
        if 'cotask.py' not in run['firmware_sha256']:
            print('Source note: add the board’s cotask.py if it is a file; see START_HERE.txt.')
        write_json(config_path, run)
        with log_path.open('x', encoding='utf-8') as log, ExitStack() as ports:
            try:
                print('Opening', port)
                reader = Reader(ports.enter_context(serial.Serial(
                    port, BAUD, timeout=.2, write_timeout=2)), log)
                build = (attach_to_menu(reader) if args.attach else
                         restart_and_wait_for_menu(reader, ports, port, serial))
                if build != BUILD:
                    raise RuntimeError('Found {}. Copy the final firmware .py files to Romi.'
                                       .format(build))
                app_ready = True
                print('Romi ready:', build)
                run['numeric_checks'] = board_checks(reader, log_path)
                if not confirm('Did both wheels stay still at power-on and during this restart?'):
                    raise RuntimeError('Unexpected startup motion or startup not verified')
                run['startup_check'] = 'operator confirmed no uncommanded movement'
                print('\n1. Direction checks, one wheel at a time')
                for motor, speed in (('left', 5), ('left', -5), ('right', 5), ('right', -5)):
                    direction = 'forward' if speed > 0 else 'backward'
                    input('  Watch the {} wheel turn {} and stop. Press Return: '.format(
                        motor, direction))
                    config = settings(args, motor, speed, 'check', duration=700)
                    meta, rows, _ = start_trial(reader, config)
                    result = check_directions(rows, speed, motor)
                    if not confirm('  Did only the {} wheel turn {} and stop?'.format(motor, direction)):
                        raise RuntimeError('Physical direction/stop check failed: ' + motor)
                    run['raised_checks'].append(dict(motor=motor, speed=speed, **result))
                    write_json(config_path, run)

                print('\n2. Stop and timing, both wheels still raised')
                input('  Watch both wheels. Press Return to send an early stop during motion: ')
                config = settings(args, 'left', 5, 'both')
                meta, rows, profile = start_trial(reader, config, abort=True)
                save_csv(folder/'operator_stop_check.csv', meta, rows, conditions)
                save_profile(folder, 'operator_stop', profile, meta)
                if rows[-1][0] >= (config['rest_ms'] + config['duration_ms'])/1000 - .2:
                    raise RuntimeError('Stop command was not verified distinctly before automatic end')
                if not confirm('  Did both wheels move and stop promptly after the early stop?'):
                    raise RuntimeError('Physical early stop check failed')
                run['operator_stop_check'] = 'operator confirmed and MCU reported operator_abort'

                input('  Press Return for a complete raised run and active scheduler profile: ')
                meta, rows, profile = start_trial(reader, config)
                save_csv(folder/'bench_both_wheels.csv', meta, rows, conditions)
                log_profile = save_profile(folder, 'bench', profile, meta)
                flags = timing_report(meta, rows)
                profile_review = verify_profile(meta, profile)
                run['timing_trials'].append(dict(name='Raised both-wheel run', **flags,
                                                profile=log_profile.name, profile_review=profile_review))
                show_review(flags['jitter'] + flags['repeat_warnings'] + flags['blockers'] + profile_review)
                check_directions(rows, 5, 'Both-wheel raised check')
                if not confirm('  Did both wheels move forward and stop on their own without sustained surging?'):
                    raise RuntimeError('Both-wheel motion or automatic stop check failed')
                run['bench_auto_stop'] = 'operator confirmed; MCU completed without any further command'
                write_json(config_path, run)
                timing_gate(flags, run, 'Raised both-wheel run')

                if not args.bench_only:
                    print('\n3. Two loaded trials on the same straight track')
                    for speed in SPEEDS:
                        input('  Romi at rest, clear track and cable slack. Press Return for {} rad/s: '
                              .format(speed))
                        config = settings(args, 'left', speed, 'loaded')
                        meta, rows, profile = start_trial(reader, config)
                        name = 'step6_observer_pi_left_{}rad_s'.format(speed)
                        flags = timing_report(meta, rows)
                        meta['repeated_timing_warnings'] = flags['repeat_warnings']
                        meta['timing_blockers'] = flags['blockers']
                        save_csv(folder/(name + '.csv'), meta, rows, conditions)
                        log_profile = save_profile(folder, name, profile, meta)
                        profile_review = verify_profile(meta, profile)
                        run['timing_trials'].append(dict(name='Loaded {} rad/s'.format(speed),
                                                        **flags, profile=log_profile.name,
                                                        profile_review=profile_review))
                        show_review(flags['jitter'] + flags['repeat_warnings'] + flags['blockers'] + profile_review)
                        check_directions(rows, speed, 'Loaded {}'.format(speed))
                        if not confirm('  Did both wheels drive forward and stop without sustained surging?'):
                            raise RuntimeError('Loaded trial saved, but motion/stopping was not verified')
                        timing_gate(flags, run, 'Loaded {} rad/s'.format(speed))
                        old4, old5 = refs[4, speed], refs[5, speed]
                        plot = save_comparison(folder, speed, old4, old5, meta, rows)
                        run['loaded'].append(dict(speed=speed, csv=name+'.csv', plot=plot.name,
                            motor='left', forward_stop_operator_confirmed=True,
                            comparison_metrics={'Step 4 encoder P':metrics(old4[0], old4[1]),
                                                'Step 5 observer P':metrics(old5[0], old5[1]),
                                                'Step 6 observer PI':metrics(meta, rows)}))
                        write_json(config_path, run)

                reader.ser.write(b'e')
                wait_for(reader, '# LAB09 EXIT')
                app_ready = False
                run['profile_review'] = [issue for trial in run['timing_trials']
                                         for issue in trial['profile_review']]
                run['verification_status'] = (
                    'collected with documented timing limitation' if run['timing_review_trials']
                    else 'profile needs review' if run['profile_review']
                    else 'numeric, motion, stop and timing collected')
                run['complete'] = True
                if not args.bench_only:
                    try:
                        stage_submission(folder, firmware, refs, run)
                    except BaseException:
                        run['complete'] = False
                        raise
            finally:
                if reader is not None and app_ready:
                    try:
                        reader.ser.write(b's\x03')
                    except OSError:
                        pass
    except (KeyboardInterrupt, EOFError):
        run['error'] = 'Cancelled by the operator'
    except (RuntimeError, OSError, ValueError, KeyError, StopIteration) as error:
        run['error'] = str(error)
    finally:
        write_json(config_path, run)
        summarize(folder, run)
    print('Saved to:', folder)
    if not run['complete']:
        print('Stopped:', run.get('error', 'collection incomplete'), file=sys.stderr)
        print('Keep the partial results and serial.log for troubleshooting.')
        return 1
    if run.get('profile_review'):
        print('Review scheduler-profile notices before writing the memo.')
    if run['timing_review_trials']:
        print('Collected with a recorded timing limitation. Do not report that every tick met 10 ms.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
