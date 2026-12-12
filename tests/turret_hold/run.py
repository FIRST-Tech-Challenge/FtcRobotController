#!/usr/bin/env python3
"""JDK-only turret hold control and end-to-end search regressions."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCES = ROOT / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/methods'
with tempfile.TemporaryDirectory(prefix='turret-hold-') as output:
    subprocess.run(['javac', '-d', output,
                    *[str(SOURCES / (name + '.java')) for name in (
                        'CoordinateTurretControl', 'TurretHoldControl',
                        'ManualTurretPositionHold', 'TurretHoldAutoTune')],
                    str(Path(__file__).with_name('TurretHoldRegression.java'))], check=True)
    subprocess.run(['java', '-cp', output,
                    'org.firstinspires.ftc.teamcode.methods.TurretHoldRegression'], check=True)
