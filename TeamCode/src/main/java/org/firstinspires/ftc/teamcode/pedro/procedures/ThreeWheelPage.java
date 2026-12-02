package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.google.gson.JsonObject;

import java.util.List;

final class ThreeWheelPage {
    private static final String PREFIX = "team3861-three-wheel:";

    private ThreeWheelPage() {}

    static String description(String phase, ThreeWheelCapture.Step step, ThreeWheelCapture capture,
                              String instruction, ThreeWheelCapture.Reading pending, List<ThreeWheelCapture> history) {
        JsonObject view = new JsonObject();
        view.addProperty("phase", phase);
        view.addProperty("step", step.name());
        view.addProperty("instruction", instruction);
        if (capture != null) view.add("capture", ThreeWheelStore.JSON.toJsonTree(capture));
        if (pending != null) view.add("pending", ThreeWheelStore.JSON.toJsonTree(pending));
        if (history != null) view.add("history", ThreeWheelStore.JSON.toJsonTree(history));
        view.add("log", ThreeWheelStore.JSON.toJsonTree(ThreeWheelLog.recent()));
        return PREFIX + view;
    }
}
