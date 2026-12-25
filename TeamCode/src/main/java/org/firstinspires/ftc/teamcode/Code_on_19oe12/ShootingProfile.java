package org.firstinspires.ftc.teamcode.Code_on_19oe12;

/**
 * Профиль стрельбы: таблицы зависимости мощности мотора и угла сервы
 * от расстояния до улья.
 *
 * Формат таблиц: {{расстояние_в_дюймах, значение}, ...}
 * Строки должны идти по возрастанию расстояния.
 * Значения между точками интерполируются линейно.
 */
public class ShootingProfile {

    // === ТАБЛИЦА МОЩНОСТИ МОТОРА ПУШКИ ===
    // Формат: {расстояние до улья (дюймы), мощность мотора (0.0 - 1.0)}
    // ЗАГЛУШКИ — заменить на реальные значения после экспериментов
    private static final double[][] POWER_TABLE = {
            {10.0, 1.00},   // очень близко — максимальная мощность (быстрый выстрел)
            {20.0, 0.85},
            {30.0, 0.70},
            {40.0, 0.60},
            {50.0, 0.55},
            {60.0, 0.50},   // далеко — меньшая мощность
            {100.0, 0.50}   // за пределами — последнее значение
    };

    // === ТАБЛИЦА УГЛА СЕРВЫ ПУШКИ ===
    // Формат: {расстояние до улья (дюймы), позиция сервы (0.0 - 1.0)}
    // ЗАГЛУШКИ — заменить после подбора оптимального угла
    private static final double[][] SERVO_TABLE = {
            {10.0, 0.75},   // близко — серва выше
            {20.0, 0.65},
            {30.0, 0.55},
            {40.0, 0.50},
            {50.0, 0.45},
            {60.0, 0.40},   // далеко — серва ниже
            {100.0, 0.40}
    };

    // Ограничения
    private static final double MIN_POWER = 0.3;   // минимальная мощность (иначе мотор не крутится)
    private static final double MAX_POWER = 1.0;
    private static final double MIN_SERVO = 0.0;
    private static final double MAX_SERVO = 1.0;

    /**
     * Получить мощность мотора по расстоянию до улья.
     * @param distanceToHive расстояние в дюймах
     * @return мощность от 0.0 до 1.0
     */
    public double getPower(double distanceToHive) {
        double value = interpolate(POWER_TABLE, distanceToHive);
        return clamp(value, MIN_POWER, MAX_POWER);
    }

    /**
     * Получить позицию сервы по расстоянию до улья.
     * @param distanceToHive расстояние в дюймах
     * @return позиция сервы от 0.0 до 1.0
     */
    public double getServoPosition(double distanceToHive) {
        double value = interpolate(SERVO_TABLE, distanceToHive);
        return clamp(value, MIN_SERVO, MAX_SERVO);
    }

    /**
     * Линейная интерполяция по таблице.
     */
    private double interpolate(double[][] table, double x) {
        if (table.length == 0) return 0.0;
        if (x <= table[0][0]) return table[0][1];
        if (x >= table[table.length - 1][0]) return table[table.length - 1][1];

        for (int i = 0; i < table.length - 1; i++) {
            double x0 = table[i][0];
            double x1 = table[i + 1][0];
            if (x >= x0 && x <= x1) {
                double y0 = table[i][1];
                double y1 = table[i + 1][1];
                double t = (x - x0) / (x1 - x0);
                return y0 + t * (y1 - y0);
            }
        }
        return table[table.length - 1][1];
    }

    private double clamp(double value, double min, double max) {
        if (value < min) return min;
        if (value > max) return max;
        return value;
    }
}