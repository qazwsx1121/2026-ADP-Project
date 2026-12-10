"""Build the compiled MPCC solver library ahead of time (run once after install
or after changing the MPCC formulation; takes about two minutes)."""
import time
from pathlib import Path

import vehicle_model as vm
from mpcc import BUILD_DIR, MPCC, MpccConfig, Track

if __name__ == '__main__':
    root = Path(__file__).resolve().parents[3]
    start = time.time()
    MPCC(Track(root / 'stack_master/maps/berlin/global_waypoints.json'), vm.load_params(), MpccConfig())
    print(f'solver library ready in {BUILD_DIR} ({time.time() - start:.0f} s)')
