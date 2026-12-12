package org.firstinspires.ftc.teamcode.methods;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.LinkedHashMap;
import java.util.Map;

public final class ShootingModelStoreRegression {
    static void check(boolean ok, String message) { if (!ok) throw new AssertionError(message); }

    static ShootingModel good(double firstSpeed) {
        return ShootingModel.initialGeometry().withKnots(new double[]{28, 40, 52, 64, 84},
                new double[]{firstSpeed, 1480, 1520, 1580, 1700}, new double[]{8, 8, 8, 8, 8});
    }
    static Map<String, String> meta(String k, String v) { Map<String, String> m = new LinkedHashMap<>(); m.put(k, v); return m; }
    static void write(File f, String text) throws Exception { Files.write(f.toPath(), text.getBytes(StandardCharsets.UTF_8)); }

    public static void main(String[] args) throws Exception {
        File dir = Files.createTempDirectory("shooting-model").toFile();
        ShootingModelStore store = new ShootingModelStore(new File(dir, "shooting-model"));

        // Round trip, including metadata with special characters.
        ShootingModel m = good(1450);
        String text = ShootingModelStore.serialize(m, meta("note", "a=b: #1\nline2 ü"));
        ShootingModelStore.Loaded l = ShootingModelStore.parse(text, "t");
        check(l.ok() && l.model.equals(m) && l.meta.get("note").equals("a=b: #1\nline2 ü"), "Round trip: " + l.error);
        check(l.model.fingerprint().equals(m.fingerprint()), "Fingerprint survives round trip");

        // Corruption: flipped character, truncation, missing checksum, edited value with forged checksum.
        check(!ShootingModelStore.parse(text.replace("1450.0", "1451.0"), "t").ok(), "Edited value fails checksum");
        check(!ShootingModelStore.parse(text.substring(0, text.length() / 2), "t").ok(), "Truncated file rejected");
        check(!ShootingModelStore.parse("", "t").ok(), "Empty file rejected");
        String body = text.substring(0, text.lastIndexOf("checksum=")).replace("1450.0", "1451.0");
        ShootingModelStore.Loaded forged = ShootingModelStore.parse(body + "checksum=" + ShootingModelStore.crc(body) + "\n", "t");
        check(!forged.ok() && forged.error.contains("fingerprint"), "Edited knot with valid checksum caught by fingerprint: " + forged.error);
        String schema = text.substring(0, text.lastIndexOf("checksum=")).replace("schema=1", "schema=9");
        check(!ShootingModelStore.parse(schema + "checksum=" + ShootingModelStore.crc(schema) + "\n", "t").ok(), "Unknown schema rejected");

        // Nothing on disk: no competition model, never a candidate.
        check(store.selectForCompetition(null).model == null, "No files, no backup: pose shooting unavailable");
        int v1 = store.saveCandidate(ShootingModel.initialGeometry(), meta("session", "s1"));
        check(v1 == 1 && store.load(ShootingModelStore.CANDIDATE).ok(), "Candidate saved");
        check(store.selectForCompetition(null).model == null, "A candidate is never a competition model");
        check(store.promote(ShootingModel.initialGeometry().fingerprint(), true, null).startsWith("Not promoted"),
                "Geometry without knots cannot be promoted");

        // Candidate -> validation tied to fingerprint -> promotion.
        store.saveCandidate(m, meta("session", "s1"));
        String tested = m.fingerprint();
        check(store.promote(tested, false, null).startsWith("Not promoted"), "Failed validation cannot promote");
        store.saveCandidate(m.withMargin(5), meta("session", "s1"));   // changed after validation
        String r = store.promote(tested, true, meta("validation.balls", "40"));
        check(r.contains("changed since validation"), "Modified candidate cannot use old results: " + r);
        store.saveCandidate(m, meta("session", "s1"));
        r = store.promote(tested, true, meta("validation.balls", "40"));
        check(r.startsWith("Promoted"), r);
        ShootingModelStore.Loaded sel = store.selectForCompetition(null);
        check(sel.validated() && sel.model.equals(m) && sel.meta.get("validation.balls").equals("40"), "Validated model selected");
        check(!store.file(ShootingModelStore.PREVIOUS).exists(), "First promotion has no previous");

        // Second promotion keeps the first as previous; revert swaps back.
        ShootingModel m2 = good(1440);
        store.saveCandidate(m2, null);
        check(store.promote(m2.fingerprint(), true, null).startsWith("Promoted"), "Second promotion");
        check(store.load(ShootingModelStore.PREVIOUS).validated() && store.load(ShootingModelStore.PREVIOUS).model.equals(m), "Previous kept");
        check(store.selectForCompetition(null).model.equals(m2), "Newest validated active");
        check(store.revert().startsWith("Reverted"), "Revert");
        check(store.selectForCompetition(null).model.equals(m) && store.load(ShootingModelStore.PREVIOUS).model.equals(m2), "Reverted and swappable");
        check(store.revert().startsWith("Reverted") && store.selectForCompetition(null).model.equals(m2), "Revert is reversible");

        // Corrupted / interrupted files never replace the last known-good model.
        File validated = store.file(ShootingModelStore.VALIDATED);
        String good = new String(Files.readAllBytes(validated.toPath()), StandardCharsets.UTF_8);
        write(validated, good.substring(0, good.length() - 20));
        sel = store.selectForCompetition(null);
        check(sel.validated() && sel.model.equals(m) && sel.source.startsWith(ShootingModelStore.PREVIOUS),
                "Corrupted validated falls back to previous validated: " + sel.describe());
        write(validated, good);
        write(new File(store.directory, ShootingModelStore.VALIDATED + ".tmp"), "garbage from an interrupted save");
        check(store.selectForCompetition(null).model.equals(m2), "Leftover temp file is ignored");
        store.atomicWrite(validated, good);
        check(store.load(ShootingModelStore.VALIDATED).validated(), "Atomic rewrite over an existing file");
        // A crash after writing "previous" but before "validated" leaves the old validated model intact.
        write(store.file(ShootingModelStore.PREVIOUS), good);
        check(store.selectForCompetition(null).model.equals(m2), "Half-finished promotion keeps a validated model");
        // A file whose status says VALIDATED but whose validation record is for another model is rejected.
        Map<String, String> fake = meta("status", ShootingModelStore.STATUS_VALIDATED);
        fake.put("validation.passed", "true"); fake.put("validation.fingerprint", "0000000000000000"); fake.put("model.version", "99");
        write(validated, ShootingModelStore.serialize(good(1430), fake));
        sel = store.selectForCompetition(null);
        check(sel.model != null && !sel.model.equals(good(1430)), "Validation record must match the model: " + sel.describe());

        // Compiled backup: used when the robot has nothing valid; newer version wins; external wins ties.
        ShootingModelStore empty = new ShootingModelStore(new File(dir, "empty"));
        Map<String, String> bm = meta("status", ShootingModelStore.STATUS_VALIDATED);
        bm.put("validation.passed", "true"); bm.put("validation.fingerprint", m.fingerprint()); bm.put("model.version", "7");
        String backup = ShootingModelStore.serialize(m, bm);
        check(empty.selectForCompetition(backup).source.equals("compiled backup"), "Backup used when robot has no model");
        Map<String, String> cm = new LinkedHashMap<>(bm); cm.put("status", ShootingModelStore.STATUS_CANDIDATE);
        check(empty.selectForCompetition(ShootingModelStore.serialize(m, cm)).model == null, "A compiled candidate is never used");
        write(validated, good);   // v3 external
        check(store.selectForCompetition(backup).source.equals("compiled backup"), "Newer compiled backup (v7) wins over older robot file");
        bm.put("model.version", "1");
        check(store.selectForCompetition(ShootingModelStore.serialize(m, bm)).source.equals(ShootingModelStore.VALIDATED), "Newer robot file wins");

        // Logs: header written once, lines synced.
        store.appendLine("observations.csv", "a,b", "1,2");
        store.appendLine("observations.csv", "a,b", "3,4");
        check(store.readLines("observations.csv").size() == 3, "Append-only log with one header");
        // Restart between the move-aside fallback's two renames: only ".old" holds the validated model.
        String keep = store.readText(ShootingModelStore.VALIDATED);
        check(validated.renameTo(new File(store.directory, ShootingModelStore.VALIDATED + ".old")), "simulate interrupted fallback");
        ShootingModelStore.Loaded rec = store.load(ShootingModelStore.VALIDATED);
        check(rec.validated() && store.readText(ShootingModelStore.VALIDATED).equals(keep), "Interrupted move-aside recovered from .old");
        store.appendLine("t.csv", "h", "a"); store.appendLine("t.csv", "h", "b");
        check(store.readLines("t.csv").equals(java.util.Arrays.asList("h", "a", "b")), "Log append/read with java.io only");
        // Generated compiled-backup source reproduces the validated text byte for byte.
        String validatedText = store.readText(ShootingModelStore.VALIDATED);
        File src = new File(dir, "gen/org/firstinspires/ftc/teamcode/methods/ShootingModelBackup.java");
        src.getParentFile().mkdirs();
        write(src, ShootingModelStore.javaBackupSource(validatedText));
        File classes = new File(dir, "genclasses"); classes.mkdirs();
        int rc = javax.tools.ToolProvider.getSystemJavaCompiler().run(null, null, null, "-d", classes.getPath(), src.getPath());
        check(rc == 0, "Generated backup compiles");
        try (java.net.URLClassLoader cl = new java.net.URLClassLoader(new java.net.URL[]{classes.toURI().toURL()}, null)) {
            String compiled = (String) cl.loadClass("org.firstinspires.ftc.teamcode.methods.ShootingModelBackup").getField("TEXT").get(null);
            check(compiled.equals(validatedText), "Compiled backup text identical");
            check(ShootingModelStore.parse(compiled, "compiled backup").validated(), "Compiled backup is a validated model");
        }
        System.out.println("ShootingModelStore round trip, corruption, fingerprint-bound promotion, revert, fallback order and atomic writes passed");
    }
}
