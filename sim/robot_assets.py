"""Calibration and model locations shared without importing a task catalogue."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / 'assets' / 'piper_x'
OUT = ROOT / 'mjcf'
MODEL = OUT / 'dual.xml'
ARMS = ('left', 'right')
