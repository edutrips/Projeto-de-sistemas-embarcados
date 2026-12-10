#!/usr/bin/env python3
"""Executar com Python/ROS do container, sem instalar o pacote nem mudar PYTHONPATH."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from p2_drone.cli import main
raise SystemExit(main())
