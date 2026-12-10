#!/usr/bin/env python3
from pathlib import Path
import argparse
import sys
root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'src'))
from p2_drone.simulation.balloon_scene import generate
parser = argparse.ArgumentParser()
parser.add_argument('--config', default=root / 'configs/balloons.yaml')
args = parser.parse_args()
generate(args.config, root / 'simulation/q2/generated', root / 'simulation/q2/upstream')
print('Q2 world and camera assets generated; no flight commands.')
