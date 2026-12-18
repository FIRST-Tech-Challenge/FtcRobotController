package org.firstinspires.ftc.teamcode.Code_on_19oe12;

/**
 * Результат расчёта подсказки для стрельбы в улей.
 */
public class ShootingHint {
    public final int hiveId;          // ID ближайшего улья (1-4)
    public final double distance;     // Расстояние до идеальной точки (дюймы)
    public final double forwardBack;  // Смещение вперёд(+)/назад(-) в локальной системе робота
    public final double leftRight;    // Смещение влево(+)/вправо(-) в локальной системе робота
    public final boolean isGood;      // Позиция хороша для стрельбы?

    public ShootingHint(int hiveId, double distance, double forwardBack,
                        double leftRight, boolean isGood) {
        this.hiveId = hiveId;
        this.distance = distance;
        this.forwardBack = forwardBack;
        this.leftRight = leftRight;
        this.isGood = isGood;
    }

    /**
     * Текстовая подсказка по движению вперёд/назад.
     */
    public String getForwardBackText() {
        if (Math.abs(forwardBack) < 2.0) return "";
        return forwardBack > 0
                ? "Вперёд " + Math.round(Math.abs(forwardBack)) + "\""
                : "Назад " + Math.round(Math.abs(forwardBack)) + "\"";
    }

    /**
     * Текстовая подсказка по движению влево/вправо.
     */
    public String getLeftRightText() {
        if (Math.abs(leftRight) < 2.0) return "";
        return leftRight > 0
                ? "Влево " + Math.round(Math.abs(leftRight)) + "\""
                : "Вправо " + Math.round(Math.abs(leftRight)) + "\"";
    }

    /**
     * Общий текст для телеметрии: "Вперёд 5", Влево 3"" или "Почти готово!".
     */
    public String getMovementText() {
        String fb = getForwardBackText();
        String lr = getLeftRightText();
        if (fb.isEmpty() && lr.isEmpty()) return "Почти готово!";
        if (fb.isEmpty()) return lr;
        if (lr.isEmpty()) return fb;
        return fb + ", " + lr;
    }

    /**
     * Статус для телеметрии.
     */
    public String getStatusText() {
        return isGood ? "✓ ОТЛИЧНО! Можно стрелять" : "Расстояние: " + String.format("%.1f\"", distance);
    }
}