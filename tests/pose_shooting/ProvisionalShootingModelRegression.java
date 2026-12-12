package org.firstinspires.ftc.teamcode.methods;

import java.io.File;
import java.nio.file.Files;

public final class ProvisionalShootingModelRegression {
    static void check(boolean ok, String m) { if (!ok) throw new AssertionError(m); }
    public static void main(String[] args) throws Exception {
        ShootingModel m = ProvisionalShootingModel.build();
        check(m.fingerprint().equals(ProvisionalShootingModel.build().fingerprint()), "Deterministic");
        check(m.knotCount() == 5, "Five knots");
        ShootingModelStore.Loaded l = ProvisionalShootingModel.loaded();
        check(l.ok() && !l.validated() && "PROVISIONAL".equals(l.status()), "Loads but is never validated");
        // Every recorded waypoint gets a speed and an aim.
        for (ShootingWaypoints.Point p : ShootingWaypoints.CLOSE)
            check(m.evaluate(p.x, p.y, p.headingDeg).ok(), "WP" + p.id + " evaluates");
        double rms = ProvisionalShootingModel.rms(ProvisionalShootingModel.leaveOneOutErrors());
        check(rms < 25, "LOO RMS " + rms);
        // Never promotable, never selected for competition, even if written as a candidate with a forged pass.
        File dir = Files.createTempDirectory("prov").toFile();
        ShootingModelStore store = new ShootingModelStore(dir);
        store.atomicWrite(store.file(ShootingModelStore.CANDIDATE), ShootingModelStore.serialize(m, ProvisionalShootingModel.meta()));
        check(store.promote(m.fingerprint(), true, null).contains("provisional"), "Promotion refused");
        check(!store.file(ShootingModelStore.VALIDATED).exists() && !store.selectForCompetition(null).ok(), "Not a competition model");
        System.out.print(ProvisionalShootingModel.report());
        System.out.println("ProvisionalShootingModel build, LOO fit, unpromotable and not-competition checks passed");
    }
}
