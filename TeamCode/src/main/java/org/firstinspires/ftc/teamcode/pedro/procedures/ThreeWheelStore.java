package org.firstinspires.ftc.teamcode.pedro.procedures;

import android.content.Context;
import android.content.SharedPreferences;

import com.google.gson.Gson;
import com.qualcomm.ftccommon.configuration.RobotConfigFileManager;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** Commits accepted readings before advancing the operator to the next step. */
final class ThreeWheelStore {
    static final Gson JSON = new Gson();
    private final SharedPreferences preferences;

    ThreeWheelStore() {
        Context context = AppUtil.getDefContext();
        preferences = context.getSharedPreferences("team3861-three-wheel-v1", Context.MODE_PRIVATE);
    }

    static String activeProfile() {
        return new RobotConfigFileManager(AppUtil.getInstance().getRootActivity())
                .getActiveConfig().getName();
    }

    List<ThreeWheelCapture> load(String profile) {
        return decode(preferences.getString(profile, "[]"));
    }

    static List<ThreeWheelCapture> decode(String data) {
        return new ArrayList<>(Arrays.asList(JSON.fromJson(data, ThreeWheelCapture[].class)));
    }

    void save(String profile, List<ThreeWheelCapture> sets) throws IOException {
        if (!preferences.edit().putString(profile, JSON.toJson(sets)).commit()) {
            throw new IOException("Control Hub storage did not confirm the save.");
        }
    }
}
