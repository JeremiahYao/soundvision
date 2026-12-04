#!/usr/bin/env python3
"""Start the SoundVision simulator app:  python simulator.py  [code folder]"""
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
os.chdir(HERE)
sys.path.insert(0, str(HERE))

try:
    from soundvision.simapp import main
except ImportError as exc:
    if "tkinter" in str(exc):
        print("This Python has no Tkinter (the window library).\n"
              "Windows/Mac: install Python from python.org, which includes it.\n"
              "Linux: sudo apt install python3-tk")
    else:
        print(f"Missing a library: {exc}\nRun this once, then start the simulator again:\n"
              f'  "{sys.executable}" -m pip install -r requirements-sim.txt')
    input("Press Enter to close")
    sys.exit(0)

main(sys.argv[1] if len(sys.argv) > 1 else None)
