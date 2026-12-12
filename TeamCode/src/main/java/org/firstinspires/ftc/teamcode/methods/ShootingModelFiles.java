package org.firstinspires.ftc.teamcode.methods;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/** Robot location of the shooting model files: /sdcard/FIRST/shooting-model. */
public final class ShootingModelFiles {
    private ShootingModelFiles() { }

    public static File directory() { return new File(AppUtil.FIRST_FOLDER, "shooting-model"); }

    public static ShootingModelStore store() { return new ShootingModelStore(directory()); }

    /** Competition model: validated file, previous validated, or compiled backup; never a candidate. */
    public static ShootingModelStore.Loaded loadCompetition() {
        try {
            return store().selectForCompetition(ShootingModelBackup.TEXT);
        } catch (RuntimeException e) {
            return ShootingModelStore.parse("", "load failed: " + e);
        }
    }
}
