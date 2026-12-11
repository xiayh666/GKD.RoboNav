#!/usr/bin/env python3
"""Optional experimental packing kernel; no changes to official driver or LIO."""
from pathlib import Path
import subprocess
root=Path(__file__).resolve().parents[2]
out=root/'target/obstacle-verifier/features.so';out.parent.mkdir(parents=True,exist_ok=True)
subprocess.run(['c++','-O3','-std=c++17','-shared','-fPIC',str(Path(__file__).with_name('native_features.cpp')),'-o',str(out)],check=True)
print(out)
