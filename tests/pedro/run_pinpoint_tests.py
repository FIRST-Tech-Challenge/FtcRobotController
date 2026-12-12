#!/usr/bin/env python3
"""Compile and exercise Pinpoint heading control with only a JDK."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
JAVA_BIN = Path(os.environ['JAVA_HOME']) / 'bin' if os.environ.get('JAVA_HOME') else None


def tool(name):
    return str(JAVA_BIN / name) if JAVA_BIN else name


with tempfile.TemporaryDirectory(prefix='pinpoint-tests-') as directory:
    subprocess.run([
        tool('javac'), '-d', directory,
        str(ROOT / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/PinpointHalfTurn.java'),
        str(Path(__file__).with_name('PinpointHalfTurnRegression.java')),
    ], check=True)
    subprocess.run([
        tool('java'), '-cp', directory,
        'org.firstinspires.ftc.teamcode.pedro.procedures.PinpointHalfTurnRegression',
    ], check=True)
