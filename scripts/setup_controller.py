#!/usr/bin/env python3
"""Interactive controller setup for the LuemmelBot teleop input.

Run it once per new controller (needs a running joy_node publishing /joy):
    ros2 run edu_drive_ros2 setup_controller.py [--name radiomaster] [--joy-topic /joy] [--out FILE]
It asks you to move sticks / press buttons / flip switches, detects which axis or button changed, and writes a
ROS parameter file (default ~/.config/luemmelbot/controllers/<name>.yaml). edu_drive.launch.py loads the file named
by EDU_CONTROLLER_PROFILE, or controllers/radiomaster.yaml if that isn't set.
"""
import argparse
import os
import select
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy


class Setup(Node):
    def __init__(self, topic):
        super().__init__('controller_setup')
        self.joy = None
        self.lock = threading.Lock()
        self.create_subscription(Joy, topic, self.cb, 10)

    def cb(self, msg):
        with self.lock:
            self.joy = msg

    def get(self):
        with self.lock:
            return self.joy


def wait_joy(node):
    print('Waiting for joystick messages ...')
    while node.get() is None:
        time.sleep(0.1)
    j = node.get()
    print(f'Controller found: {len(j.axes)} axes, {len(j.buttons)} buttons\n')


def stdin_line():
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.readline().strip()
    return None


def snapshot(node, secs=0.4):
    """Average axes and OR buttons over a short time."""
    t_end = time.time() + secs
    axes, n = None, 0
    while time.time() < t_end:
        j = node.get()
        a = list(j.axes)
        axes = a if axes is None else [x + y for x, y in zip(axes, a)]
        n += 1
        time.sleep(0.02)
    return [x / n for x in axes], list(node.get().buttons)


def wait_release(node, base_axes, base_buttons):
    print('   ... release it')
    stable = 0
    while stable < 15:
        j = node.get()
        moved = any(abs(a - b) > 0.25 for a, b in zip(j.axes, base_axes)) or any(
            x != y for x, y in zip(j.buttons, base_buttons))
        stable = 0 if moved else stable + 1
        time.sleep(0.03)


def detect(node, prompt, allow_buttons=False, allow_skip=False, threshold=0.5, release=True):
    """Wait until the user moves one axis (or presses a button). Returns dict or None when skipped."""
    base_axes, base_buttons = snapshot(node)
    skip = ' (type s + Enter to skip)' if allow_skip else ''
    print(f'>> {prompt}{skip}')
    hold = 0
    last = None
    while True:
        line = stdin_line()
        if allow_skip and line is not None and line.lower().startswith('s'):
            print('   skipped\n')
            return None
        j = node.get()
        found = None
        if allow_buttons:
            for i, (b, b0) in enumerate(zip(j.buttons, base_buttons)):
                if b and not b0:
                    found = {'type': 'button', 'index': i}
        if found is None:
            dev = [(abs(a - a0), i, a, a0) for i, (a, a0) in enumerate(zip(j.axes, base_axes))]
            d, i, a, a0 = max(dev)
            if d > threshold:
                found = {'type': 'axis', 'index': i, 'rest': a0, 'value': a}
        if found and last and found['type'] == last['type'] and found['index'] == last['index']:
            hold += 1
        else:
            hold = 0
        last = found
        if found and hold >= 8:
            # settle: take the extreme value reached on that axis while held
            if found['type'] == 'axis':
                found['value'] = node.get().axes[found['index']]
                what = f"axis {found['index']} (rest {found['rest']:+.2f} -> {found['value']:+.2f})"
            else:
                what = f"button {found['index']}"
            print(f'   detected {what}')
            if release:
                wait_release(node, base_axes, base_buttons)
            print()
            return found
        time.sleep(0.03)


def ask(question, options):
    print(question)
    for k, v in options.items():
        print(f'   {k}) {v}')
    while True:
        a = input('> ').strip()
        if a in options:
            return a
        print('   please enter one of: ' + ', '.join(options))


def capture_position(node, axis, prompt):
    input(f'>> {prompt} then press Enter ')
    axes, _ = snapshot(node)
    print(f'   recorded {axes[axis]:+.2f}\n')
    return axes[axis]


def binding_dict(d):
    if d is None:
        return {'type': 'none', 'index': -1, 'rest': 0.0, 'active': 1.0}
    if d['type'] == 'button':
        return {'type': 'button', 'index': d['index'], 'rest': 0.0, 'active': 1.0}
    return {'type': 'axis', 'index': d['index'], 'rest': round(d['rest'], 3), 'active': round(d['value'], 3)}


def sign_of(delta):
    return 1.0 if delta > 0 else -1.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--name', default='controller')
    ap.add_argument('--joy-topic', default='/joy')
    ap.add_argument('--out', help='default: ~/.config/luemmelbot/controllers/<name>.yaml')
    args = ap.parse_args()
    args.out = args.out or os.path.expanduser(f'~/.config/luemmelbot/controllers/{args.name}.yaml')

    rclpy.init()
    node = Setup(args.joy_topic)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    print('\n=== LuemmelBot controller setup ===')
    print('Keep all sticks and switches in their normal resting position.\n')
    wait_joy(node)

    d = detect(node, 'DRIVE: push the stick/axis you want for driving FORWARD and hold it')
    drive_axis, drive_sign = d['index'], sign_of(d['value'] - d['rest'])
    if d['type'] != 'axis':
        sys.exit('A button cannot be used for driving, run the setup again.')

    t = detect(node, 'TURN: push the axis you want for turning LEFT (counter-clockwise) and hold it')
    if t['type'] != 'axis':
        sys.exit('A button cannot be used for steering, run the setup again.')
    steer_axis, steer_sign = t['index'], sign_of(t['value'] - t['rest'])

    en = detect(node, 'ENABLE: press a button OR push an axis/trigger fully to the max to toggle enable/disable '
                      'of the motors', allow_buttons=True, allow_skip=True)

    mode = ask('How do you want to switch FORWARD / BACKWARD driving mode?', {
        '1': '3-position switch (forward - neutral/stop - backward)',
        '2': '2-position switch (forward - backward)',
        '3': 'a button, or an axis pushed to the max: toggles forward <-> backward',
        '4': 'not needed (always forward)'})

    prof = {'modeType': 'none'}
    toggle, sw = None, None
    if mode in ('1', '2'):
        s = detect(node, 'MODE SWITCH: move the switch (any position change)', release=False)
        if s['type'] != 'axis':
            sys.exit('The switch must be an axis, run the setup again.')
        ax = s['index']
        fwd = capture_position(node, ax, 'Set the switch to FORWARD')
        if mode == '1':
            neu = capture_position(node, ax, 'Set the switch to NEUTRAL (robot stops, motors stay enabled)')
        rev = capture_position(node, ax, 'Set the switch to BACKWARD')
        sw = {'axis': ax, 'forward': round(fwd, 3), 'neutral': round(neu, 3) if mode == '1' else 0.0,
              'reverse': round(rev, 3), 'hasNeutral': mode == '1'}
        prof['modeType'] = 'switch'
    elif mode == '3':
        toggle = detect(node, 'MODE TOGGLE: press the button / push the axis to the max that flips forward <-> '
                              'backward', allow_buttons=True)
        prof['modeType'] = 'toggle'

    rev_steer = input('When driving BACKWARD, should the steering be inverted as well? [y/N] ').strip().lower() == 'y'

    cfg = {
        'enabled': True,
        'joyTopic': args.joy_topic,
        'deadzone': 0.05,
        'scaleLinear': 1.0,
        'scaleAngular': 1.0,
        'reverseInvertsSteer': rev_steer,
        'drive': {'axis': drive_axis, 'sign': drive_sign},
        'steer': {'axis': steer_axis, 'sign': steer_sign},
        'enable': binding_dict(en),
        'mode': {'type': prof['modeType'],
                 'toggle': binding_dict(toggle),
                 'switch': sw or {'axis': -1, 'forward': -1.0, 'neutral': 0.0, 'reverse': 1.0, 'hasNeutral': False}},
    }

    def emit(d, ind):
        out = ''
        for k, v in d.items():
            if isinstance(v, dict):
                out += ' ' * ind + f'{k}:\n' + emit(v, ind + 2)
            elif isinstance(v, bool):
                out += ' ' * ind + f'{k}: {str(v).lower()}\n'
            elif isinstance(v, str):
                out += ' ' * ind + f'{k}: "{v}"\n'
            else:
                out += ' ' * ind + f'{k}: {float(v) if isinstance(v, float) else v}\n'
        return out

    text = f'# Controller profile "{args.name}" written by setup_controller.py on {time.strftime("%Y-%m-%d %H:%M")}\n'
    text += '/**:\n  ros__parameters:\n    teleop:\n' + emit(cfg, 6)
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, 'w') as f:
        f.write(text)
    print(f'\nProfile written to {args.out}\n')
    print(text)
    print('To use it, restart the driver with:')
    print(f'  EDU_CONTROLLER_PROFILE={args.out} ros2 launch edu_drive_ros2 edu_drive.launch.py')
    print('Run this script again with another --name for another controller.')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
