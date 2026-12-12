package org.firstinspires.ftc.teamcode.methods;

import java.util.ArrayList;
import java.util.List;

/** Per-ball outcome entry for one 4-ball volley, with undo. SDK-free. */
public final class BallLabels {
    public enum Label {
        HIT("hit"), SHORT("short"), LONG("long"), LATERAL("lateral"), OTHER("other"), NOT_FIRED("not fired");
        public final String text;
        Label(String text) { this.text = text; }
    }

    public static final int BALLS = 4;
    private final List<Label> labels = new ArrayList<>();

    /** Returns false (and ignores the label) once all balls are labelled. */
    public boolean add(Label l) {
        if (complete()) return false;
        labels.add(l);
        return true;
    }
    public boolean undo() {
        if (labels.isEmpty()) return false;
        labels.remove(labels.size() - 1);
        return true;
    }
    public void clear() { labels.clear(); }
    public boolean complete() { return labels.size() == BALLS; }
    public int size() { return labels.size(); }
    public int count(Label l) {
        int n = 0;
        for (Label x : labels) if (x == l) n++;
        return n;
    }
    public String text() {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < BALLS; i++) {
            if (i > 0) b.append(" | ");
            b.append(i + 1).append(": ").append(i < labels.size() ? labels.get(i).text : "?");
        }
        return b.toString();
    }
}
