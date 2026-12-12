package org.firstinspires.ftc.teamcode.methods;

import java.io.BufferedReader;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.StringReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Properties;
import java.util.TreeMap;
import java.util.zip.CRC32;

/**
 * Pose-shooting model files. SDK-free: the OpModes pass the directory (AppUtil.FIRST_FOLDER/shooting-model).
 *
 * Files: model-candidate.properties (experimental), model-validated.properties (competition),
 * model-validated-previous.properties (the last validated model, for revert). Every write goes to a temp file
 * that is flushed and fsynced, then renamed over the target, so an interrupted save leaves either the old or the
 * new complete file. Promotion writes "previous" before "validated"; at every instant a complete validated file
 * (old or new) exists. A file only counts if its CRC32 checksum, schema, fingerprint and model checks all pass.
 */
public final class ShootingModelStore {
    public static final int SCHEMA = 1;
    public static final String CANDIDATE = "model-candidate.properties";
    public static final String VALIDATED = "model-validated.properties";
    public static final String PREVIOUS = "model-validated-previous.properties";
    public static final String STATUS_CANDIDATE = "CANDIDATE", STATUS_VALIDATED = "VALIDATED";

    public final File directory;

    public ShootingModelStore(File directory) {
        this.directory = directory;
    }

    /** A parsed file: model and metadata, or the reason it was rejected. */
    public static final class Loaded {
        public final ShootingModel model;
        public final Map<String, String> meta;
        public final String error;
        public final String source;
        Loaded(ShootingModel model, Map<String, String> meta, String error, String source) {
            this.model = model; this.meta = meta; this.error = error; this.source = source;
        }
        public boolean ok() { return model != null && error == null; }
        public String status() { return meta == null ? "" : meta.getOrDefault("status", ""); }
        public int version() {
            try { return meta == null ? -1 : Integer.parseInt(meta.getOrDefault("model.version", "-1")); }
            catch (NumberFormatException e) { return -1; }
        }
        public boolean validated() {
            return ok() && STATUS_VALIDATED.equals(status())
                    && "true".equals(meta.get("validation.passed"))
                    && model.fingerprint().equals(meta.get("validation.fingerprint"));
        }
        public String describe() {
            if (!ok()) return source + ": " + error;
            return String.format(Locale.US, "%s v%d %s %s", source, version(), status(), model.fingerprint());
        }
    }

    // ---------- Serialization ----------
    /** Model plus metadata as text. Metadata keys "fingerprint" and "checksum" are computed here. */
    public static String serialize(ShootingModel m, Map<String, String> meta) {
        Map<String, String> v = new TreeMap<>();
        if (meta != null) v.putAll(meta);
        v.put("schema", String.valueOf(SCHEMA));
        v.put("target.x", num(m.targetX)); v.put("target.y", num(m.targetY));
        v.put("pivot.forward", num(m.pivotForward)); v.put("pivot.left", num(m.pivotLeft));
        v.put("turret.correction.deg", num(m.turretCorrectionDeg));
        v.put("region.margin", num(m.marginIn)); v.put("region.extrapolation", num(m.extrapolationIn));
        StringBuilder knots = new StringBuilder();
        for (int i = 0; i < m.knotCount(); i++)
            knots.append(i == 0 ? "" : ";").append(num(m.knotDistance(i))).append(':')
                    .append(num(m.knotSpeed(i))).append(':').append(num(m.knotUncertainty(i)));
        v.put("knots", knots.toString());
        StringBuilder poly = new StringBuilder();
        for (int i = 0; i < m.regionVertexCount(); i++)
            poly.append(i == 0 ? "" : ";").append(num(m.regionX(i))).append(',').append(num(m.regionY(i)));
        v.put("region.polygon", poly.toString());
        v.put("fingerprint", m.fingerprint());
        v.remove("checksum");
        StringBuilder body = new StringBuilder("# Pose shooting model. Edit only through Shooting Model Calibration.\n");
        for (Map.Entry<String, String> e : v.entrySet())
            body.append(e.getKey()).append('=').append(escape(e.getValue())).append('\n');
        return body + "checksum=" + crc(body.toString()) + "\n";
    }

    public static Loaded parse(String text, String source) {
        if (text == null || text.isEmpty()) return new Loaded(null, null, "empty file", source);
        int at = text.lastIndexOf("checksum=");
        if (at < 0) return new Loaded(null, null, "missing checksum (incomplete or edited file)", source);
        String body = text.substring(0, at);
        String stored = text.substring(at + "checksum=".length()).trim();
        if (!stored.equals(crc(body))) return new Loaded(null, null, "checksum mismatch (corrupted or edited file)", source);
        Properties p = new Properties();
        try { p.load(new StringReader(body)); } catch (IOException e) {
            return new Loaded(null, null, "unreadable: " + e.getMessage(), source);
        }
        Map<String, String> meta = new LinkedHashMap<>();
        for (String k : p.stringPropertyNames()) meta.put(k, p.getProperty(k));
        if (!String.valueOf(SCHEMA).equals(meta.get("schema")))
            return new Loaded(null, meta, "unsupported schema " + meta.get("schema"), source);
        try {
            String knotText = meta.getOrDefault("knots", "");
            String[] knots = knotText.isEmpty() ? new String[0] : knotText.split(";");
            double[] d = new double[knots.length], s = new double[knots.length], u = new double[knots.length];
            for (int i = 0; i < knots.length; i++) {
                String[] f = knots[i].split(":");
                if (f.length != 3) throw new IllegalArgumentException("bad knot " + knots[i]);
                d[i] = Double.parseDouble(f[0]); s[i] = Double.parseDouble(f[1]); u[i] = Double.parseDouble(f[2]);
            }
            String[] verts = meta.getOrDefault("region.polygon", "").split(";");
            double[][] poly = new double[verts.length][];
            for (int i = 0; i < verts.length; i++) {
                String[] f = verts[i].split(",");
                if (f.length != 2) throw new IllegalArgumentException("bad vertex " + verts[i]);
                poly[i] = new double[]{Double.parseDouble(f[0]), Double.parseDouble(f[1])};
            }
            ShootingModel m = new ShootingModel(dbl(meta, "target.x"), dbl(meta, "target.y"),
                    dbl(meta, "pivot.forward"), dbl(meta, "pivot.left"), dbl(meta, "turret.correction.deg"),
                    d, s, u, poly, dbl(meta, "region.margin"), dbl(meta, "region.extrapolation"));
            if (!m.fingerprint().equals(meta.get("fingerprint")))
                return new Loaded(null, meta, "fingerprint does not match contents", source);
            return new Loaded(m, meta, null, source);
        } catch (RuntimeException e) {
            return new Loaded(null, meta, "invalid model: " + e.getMessage(), source);
        }
    }

    // ---------- Files ----------
    public File file(String name) { return new File(directory, name); }

    public Loaded load(String name) {
        File f = file(name);
        if (!f.isFile()) {
            // atomicWrite's move-aside fallback: a restart between its two renames leaves only ".old".
            File old = new File(directory, name + ".old");
            if (!old.isFile()) return new Loaded(null, null, "not present", name);
            f = old;
        }
        try {
            return parse(readFile(f), name);
        } catch (IOException e) {
            return new Loaded(null, null, "read failed: " + e.getMessage(), name);
        }
    }

    /** Write a CANDIDATE (never touches validated files). Returns the version written. */
    public int saveCandidate(ShootingModel m, Map<String, String> extraMeta) throws IOException {
        Map<String, String> meta = new LinkedHashMap<>();
        if (extraMeta != null) meta.putAll(extraMeta);
        int version = nextVersion();
        meta.put("model.version", String.valueOf(version));
        meta.put("status", STATUS_CANDIDATE);
        meta.keySet().removeIf(k -> k.startsWith("validation."));
        atomicWrite(file(CANDIDATE), serialize(m, meta));
        return version;
    }

    /**
     * Promote the candidate. The caller supplies the validation summary computed for this exact candidate;
     * promotion is refused if the candidate changed (fingerprint), its model checks fail, or validation did
     * not pass. On success: previous <- current validated (if valid), validated <- candidate.
     */
    public String promote(String testedFingerprint, boolean validationPassed, Map<String, String> validationMeta)
            throws IOException {
        Loaded c = load(CANDIDATE);
        if (!c.ok()) return "Not promoted: candidate " + c.error;
        if ("true".equals(c.meta.get("provisional")) || "PROVISIONAL".equals(c.status()))
            return "Not promoted: provisional (unvalidated) models can never be promoted";
        if (!c.model.fingerprint().equals(testedFingerprint))
            return "Not promoted: candidate changed since validation (" + c.model.fingerprint() + " vs tested "
                    + testedFingerprint + "); validate this version";
        List<String> problems = c.model.problems();
        if (!problems.isEmpty()) return "Not promoted: " + problems.get(0);
        if (!validationPassed) return "Not promoted: validation criteria not met";
        Map<String, String> meta = new LinkedHashMap<>(c.meta);
        meta.keySet().removeIf(k -> k.equals("fingerprint") || k.equals("checksum") || k.startsWith("validation."));
        if (validationMeta != null) meta.putAll(validationMeta);
        meta.put("status", STATUS_VALIDATED);
        meta.put("validation.fingerprint", testedFingerprint);
        meta.put("validation.passed", "true");
        String text = serialize(c.model, meta);
        if (!parse(text, "promotion").validated()) return "Not promoted: internal check failed";
        Loaded current = load(VALIDATED);
        if (current.validated()) atomicWrite(file(PREVIOUS), readText(VALIDATED));
        atomicWrite(file(VALIDATED), text);
        return "Promoted v" + c.version() + " (" + testedFingerprint + ")";
    }

    /** Swap validated and previous. Both must be valid validated models. */
    public String revert() throws IOException {
        Loaded prev = load(PREVIOUS), cur = load(VALIDATED);
        if (!prev.validated()) return "Not reverted: no valid previous validated model (" + prev.describe() + ")";
        String prevText = readText(PREVIOUS);
        if (cur.validated()) {
            String curText = readText(VALIDATED);
            atomicWrite(file(VALIDATED), prevText);   // validated stays complete at every step
            atomicWrite(file(PREVIOUS), curText);
        } else {
            atomicWrite(file(VALIDATED), prevText);
        }
        return "Reverted to v" + prev.version() + " (" + prev.model.fingerprint() + ")";
    }

    /**
     * Competition model: the newest valid VALIDATED model among the robot's validated file, the robot's previous
     * validated file (only if the current one is unusable) and the compiled backup. External files win ties.
     * Candidates are never returned. Returns a Loaded with model == null and the reasons when nothing qualifies.
     */
    public Loaded selectForCompetition(String compiledBackupText) {
        Loaded external = load(VALIDATED);
        if (!external.validated()) {
            Loaded prev = load(PREVIOUS);
            if (prev.validated()) external = new Loaded(prev.model, prev.meta, null, PREVIOUS + " (validated file unusable: "
                    + (external.error != null ? external.error : "not validated") + ")");
        }
        Loaded compiled = compiledBackupText == null || compiledBackupText.isEmpty()
                ? new Loaded(null, null, "none compiled", "compiled backup")
                : parse(compiledBackupText, "compiled backup");
        boolean e = external.validated(), c = compiled.validated();
        if (e && (!c || external.version() >= compiled.version())) return external;
        if (c) return compiled;
        return new Loaded(null, null, "no validated model (" + external.describe() + "; " + compiled.describe() + ")",
                "none");
    }

    public int nextVersion() {
        int max = 0;
        for (String n : new String[]{CANDIDATE, VALIDATED, PREVIOUS}) max = Math.max(max, load(n).version());
        return max + 1;
    }

    public String readText(String name) throws IOException {
        File f = file(name);
        if (!f.isFile() && new File(directory, name + ".old").isFile()) f = new File(directory, name + ".old");
        return readFile(f);
    }

    /** Append one line to a log, flushed and synced. */
    public void appendLine(String name, String header, String line) throws IOException {
        ensureDirectory();
        File f = file(name);
        boolean fresh = !f.exists() || f.length() == 0;
        try (FileOutputStream out = new FileOutputStream(f, true)) {
            if (fresh && header != null) out.write((header + "\n").getBytes(StandardCharsets.UTF_8));
            out.write((line + "\n").getBytes(StandardCharsets.UTF_8));
            out.flush();
            out.getFD().sync();
        }
    }

    public List<String> readLines(String name) throws IOException {
        File f = file(name);
        if (!f.isFile()) return new ArrayList<>();
        List<String> lines = new ArrayList<>();
        try (BufferedReader r = new BufferedReader(new StringReader(readFile(f)))) {
            for (String line; (line = r.readLine()) != null; ) lines.add(line);
        }
        return lines;
    }

    public void ensureDirectory() throws IOException {
        if (!directory.isDirectory() && !directory.mkdirs())
            throw new IOException("Cannot create " + directory.getAbsolutePath());
        if (!directory.canWrite()) throw new IOException("Not writable: " + directory.getAbsolutePath());
    }

    /** Temp file, flush + fsync, then rename over the target. */
    public void atomicWrite(File target, String text) throws IOException {
        ensureDirectory();
        File tmp = new File(target.getParentFile(), target.getName() + ".tmp");
        try (FileOutputStream out = new FileOutputStream(tmp, false)) {
            out.write(text.getBytes(StandardCharsets.UTF_8));
            out.flush();
            out.getFD().sync();
        }
        if (!tmp.renameTo(target)) {
            // Some filesystems refuse rename-over; never delete the target before the new file is complete.
            File old = new File(target.getParentFile(), target.getName() + ".old");
            if (old.exists() && !old.delete()) throw new IOException("Cannot clear " + old);
            if (target.exists() && !target.renameTo(old)) throw new IOException("Cannot move aside " + target);
            if (!tmp.renameTo(target)) {
                if (old.exists()) old.renameTo(target);
                throw new IOException("Cannot replace " + target);
            }
            if (old.exists()) old.delete();
        }
    }

    /**
     * Java source for methods/ShootingModelBackup.java holding exactly this model text, written next to the model
     * after a promotion so the team can copy it into the project without retyping anything.
     */
    public static String javaBackupSource(String modelText) {
        StringBuilder b = new StringBuilder();
        b.append("package org.firstinspires.ftc.teamcode.methods;\n\n");
        b.append("/** Compiled backup of a VALIDATED shooting model. Generated by Shooting | Pose Model Calibration; do not edit. */\n");
        b.append("public final class ShootingModelBackup {\n    private ShootingModelBackup() { }\n\n    public static final String TEXT = \"\"\n");
        String[] lines = modelText.split("\n", -1);
        for (int i = 0; i < lines.length; i++) {
            boolean last = i == lines.length - 1;
            if (last && lines[i].isEmpty()) break;   // text ended with a newline
            b.append("            + \"");
            for (char ch : lines[i].toCharArray()) {
                if (ch == '\\' || ch == '"') b.append('\\');
                if (ch == '\r') { b.append("\\r"); continue; }
                b.append(ch);
            }
            b.append(last ? "\"\n" : "\\n\"\n");
        }
        b.append("            ;\n}\n");
        return b.toString();
    }

    // ---------- Helpers ----------
    /** java.io only: java.nio.file needs Android API 26 and the Control Hub's minimum is API 24. */
    static String readFile(File f) throws IOException {
        try (InputStream in = new FileInputStream(f)) {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] buf = new byte[8192];
            for (int n; (n = in.read(buf)) > 0; ) out.write(buf, 0, n);
            return new String(out.toByteArray(), StandardCharsets.UTF_8);
        }
    }

    static String crc(String body) {
        CRC32 c = new CRC32();
        c.update(body.getBytes(StandardCharsets.UTF_8));
        return String.format(Locale.US, "%08x", c.getValue());
    }
    static String num(double v) { return Double.toString(v); }
    static double dbl(Map<String, String> m, String k) {
        String v = m.get(k);
        if (v == null) throw new IllegalArgumentException("missing " + k);
        return Double.parseDouble(v);
    }
    /** Properties escaping for the characters our values can contain. */
    static String escape(String v) {
        StringBuilder out = new StringBuilder();
        for (char ch : v.toCharArray()) {
            if (ch == '\\') out.append("\\\\");
            else if (ch == '\n') out.append("\\n");
            else if (ch == '\r') out.append("\\r");
            else if (ch == '=' || ch == ':' || ch == '#' || ch == '!') out.append('\\').append(ch);
            else if (ch < 0x20 || ch > 0x7e) out.append(String.format(Locale.US, "\\u%04x", (int) ch));
            else out.append(ch);
        }
        return out.toString();
    }
}
