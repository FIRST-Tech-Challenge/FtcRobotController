package org.firstinspires.ftc.teamcode.methods;

/**
 * Compiled backup of the competition shooting model, used only when the robot's validated files are missing or
 * unusable (or older). It must be the exact text of a model-validated.properties that passed on-robot
 * validation: ShootingModelStore checks its checksum, fingerprint and VALIDATED status, and an unvalidated or
 * edited text is ignored. Empty until the first model is validated.
 *
 * To update after a successful promotion: the calibration OpMode writes the complete replacement for this file to
 * /sdcard/FIRST/shooting-model/ShootingModelBackup.java.txt. Copy that file over this one unchanged (see
 * doc/pose-shooting-operator-guide.md), rebuild, and confirm MainTeleOp INIT shows the same version and
 * fingerprint.
 */
public final class ShootingModelBackup {
    private ShootingModelBackup() { }

    public static final String TEXT = "";
}
