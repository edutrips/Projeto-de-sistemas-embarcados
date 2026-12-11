#!/usr/bin/env python3
"""Switch Q1/Q2 only after passive checks. Does not issue vehicle commands."""
import argparse
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
COMPOSE = ['docker', 'compose', '-f', 'compose.yaml', '-f', 'compose.q2.yaml', '--profile', 'q2']


def read(args):
    return subprocess.check_output(args, text=True, cwd=ROOT, timeout=15)


def guard(container):
    if read(['docker', 'inspect', '-f', '{{.State.Running}}', container]).strip() != 'true':
        return
    processes = read(['docker', 'top', container, '-eo', 'pid,args'])
    host = read(['ps', '-eo', 'args'])
    if re.search(r'(?:px4_cli\.py|p2-drone|p2_drone\.cli)\s+(?:mission|smoke)|[q]2_mission\.py\b', processes + host):
        raise RuntimeError('Mission/smoke process active; refusing to interrupt')
    for topic, check in [('vehicle_status', r'arming_state:\s*1\b'),
                         ('vehicle_land_detected', r'landed:\s*True\b')]:
        state = read(['docker', 'exec', container, '/opt/px4-gazebo/bin/px4-listener', topic, '-n', '1'])
        age = re.search(r'\(([\d.]+) seconds ago\)', state)
        if not age or float(age[1]) > 2.5 or not re.search(check, state):
            raise RuntimeError('Fresh disarmed/landed state not confirmed; refusing to stop')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['start', 'stop', 'q1'])
    args = parser.parse_args()
    containers = read(['docker', 'ps', '-a', '--format', '{{.Names}}']).splitlines()
    # Check everything before making any changes.
    for name in ('p2-simulator', 'p2-q2-simulator'):
        if name in containers:
            guard(name)
    if args.action == 'start':
        if 'p2-simulator' in containers:
            subprocess.run(['docker', 'stop', 'p2-simulator'], check=True)
        subprocess.run(COMPOSE + ['up', '-d', '--no-deps', 'q2-simulator'], cwd=ROOT, check=True)
    else:
        if 'p2-q2-simulator' in containers:
            subprocess.run(['docker', 'stop', 'p2-q2-simulator'], check=True)
        if args.action == 'q1':
            subprocess.run(['docker', 'compose', 'up', '-d', '--no-deps', 'simulator'], cwd=ROOT, check=True)


if __name__ == '__main__':
    main()
