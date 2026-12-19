package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import java.util.HashMap;
import java.util.Map;

public class FieldState {

    private final String name;

    // Два набора координат: для низкого и высокого положения тега
    private final Map<Integer, TagLocation> lowTags = new HashMap<>();
    private final Map<Integer, TagLocation> highTags = new HashMap<>();

    // Порог высоты (дюймы над полом), ниже которого тег считается "низким"
    private double heightThreshold = 18.0;

    public static class TagLocation {
        public final double x;          // X на поле (дюймы)
        public final double y;          // Y на поле (дюймы)
        public final double heading;    // Угол тега (радианы)

        public TagLocation(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }
    }

    public FieldState(String name) {
        this.name = name;
    }

    /**
     * Добавить тег с двумя наборами координат (низкое и высокое положение)
     */
    public void addTag(int id, double lowX, double lowY,
                       double highX, double highY, double heading) {
        lowTags.put(id, new TagLocation(lowX, lowY, heading));
        highTags.put(id, new TagLocation(highX, highY, heading));
    }

    /**
     * Получить координаты тега в зависимости от измеренной высоты
     */
    public TagLocation getTagByHeight(int id, double tagHeight) {
        if (tagHeight < heightThreshold) {
            return lowTags.get(id);
        } else {
            return highTags.get(id);
        }
    }

    public boolean hasTag(int id) {
        return lowTags.containsKey(id);
    }

    public void setHeightThreshold(double threshold) {
        this.heightThreshold = threshold;
    }

    public String getName() {
        return name;
    }
}