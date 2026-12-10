#!/usr/bin/env python3
"""Read-only visual perception evidence entry point."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from p2_drone.perception.ros_detector import main
raise SystemExit(main())
