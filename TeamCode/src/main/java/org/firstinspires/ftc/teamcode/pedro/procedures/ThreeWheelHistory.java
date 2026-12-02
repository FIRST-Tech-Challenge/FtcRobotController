package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.google.gson.JsonParseException;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;

/** Read saved sets from the Tune menu without initializing a robot OpMode. */
public final class ThreeWheelHistory extends Procedure {
    public ThreeWheelHistory() {
        super("Past measurements", "View dated Three Wheel Tuner measurements saved on this Control Hub");
    }

    @Override public void run() throws InterruptedException {
        try {
            String description = ThreeWheelPage.description("history-menu", ThreeWheelCapture.Step.SETUP,
                    null, "", null, new ThreeWheelStore().load(ThreeWheelStore.activeProfile()));
            Inputs history = inputs("Past measurements", description);
            history.s("Action").withDefault("back");
            awaitInputs(history);
        } catch (JsonParseException e) {
            abort("The Control Hub could not read the saved measurement sets.");
        }
    }
}
