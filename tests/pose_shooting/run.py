#!/usr/bin/env python3
"""Pose-based shooting: SDK-free model, persistence, calibration estimator, validation and state machine."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCES = ROOT / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/methods'
MAIN = ['ShootingModel', 'ShootingModelStore', 'ScoringRangeEstimator', 'ShootingCalibrationPlan', 'BallLabels', 'ProvisionalShootingModel', 'ShootingValidation',
        'PoseShootingControl', 'ShootingWaypoints']
TESTS = ['ShootingModelRegression', 'ShootingModelStoreRegression', 'ScoringRangeEstimatorRegression',
         'ShootingCalibrationPlanRegression',         'ShootingValidationRegression', 'PoseShootingControlRegression', 'ProvisionalShootingModelRegression']
here = Path(__file__).parent
main = [SOURCES / (n + '.java') for n in MAIN if (SOURCES / (n + '.java')).exists()]
tests = [n for n in TESTS if (here / (n + '.java')).exists()]
with tempfile.TemporaryDirectory(prefix='pose-shooting-') as out:
    subprocess.run(['javac', '-d', out, *map(str, main), *[str(here / (n + '.java')) for n in tests]], check=True)
    for n in tests:
        subprocess.run(['java', '-cp', out, 'org.firstinspires.ftc.teamcode.methods.' + n], check=True)
