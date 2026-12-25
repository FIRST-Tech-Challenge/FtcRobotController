package org.firstinspires.ftc.teamcode.Code_on_19oe12;

import com.acmerobotics.roadrunner.Pose2d;

/**
 * Калькулятор подсказок для стрельбы в улей.
 * Находит ближайший улей и говорит, куда сдвинуться, чтобы встать в идеальную позицию.
 */
public class ShootingHintCalculator {

    // Координаты центров 4 ульев (X, Y) в дюймах
    // ЗАМЕНИТЕ на реальные из регламента (раздел 9.6 "Модуль УЛЕЙ")
    private static final double[][] DEFAULT_HIVE_POSITIONS = {
            {-18.36, 12.75},  // Улей 1: красный альянс, левый
            {18.36,  12.75},  // Улей 2: красный альянс, правый
            {-18.36, -24.0},  // Улей 3: синий альянс, левый
            {18.36,  -24.0}   // Улей 4: синий альянс, правый
    };

    // Оптимальное расстояние для стрельбы от улья (дюймы)
    private static final double DEFAULT_SHOOT_DISTANCE = 57.5;

    // Порог "хорошей позиции" (дюймы)
    private static final double DEFAULT_GOOD_THRESHOLD = 15;

    private final double[][] hivePositions;
    private final double shootDistance;
    private final double goodThreshold;

    /**
     * Конструктор с настройками по умолчанию.
     */
    public ShootingHintCalculator() {
        this(DEFAULT_HIVE_POSITIONS, DEFAULT_SHOOT_DISTANCE, DEFAULT_GOOD_THRESHOLD);
    }

    /**
     * Конструктор с кастомными параметрами.
     */
    public ShootingHintCalculator(double[][] hivePositions, double shootDistance, double goodThreshold) {
        this.hivePositions = hivePositions;
        this.shootDistance = shootDistance;
        this.goodThreshold = goodThreshold;
    }

    /**
     * Рассчитать подсказку для текущей позы робота.
     *
     * @param currentPose текущая поза робота (из одометрии)
     * @return объект ShootingHint с подсказкой
     */
    public ShootingHint calculate(Pose2d currentPose) {
        double bestDistance = Double.MAX_VALUE;
        double bestForwardBack = 0;
        double bestLeftRight = 0;
        int bestHiveId = 1;
        double bestDistanceToHive = 0;

        for (int i = 0; i < hivePositions.length; i++) {
            double hiveX = hivePositions[i][0];
            double hiveY = hivePositions[i][1];

            // Идеальная позиция: на расстоянии shootDistance от улья, перпендикулярно стене
            // Ульи расположены вдоль стен X = ±48, поэтому идеальная точка на той же Y,
            // но X смещён на shootDistance в сторону центра поля
            double idealX = hiveX + (hiveX > 0 ? -shootDistance : shootDistance);
            double idealY = hiveY;

            // Вектор от текущей позиции к идеальной (в глобальной системе)
            double dx = idealX - currentPose.position.x;
            double dy = idealY - currentPose.position.y;
            double distance = Math.sqrt(dx * dx + dy * dy);

            if (distance < bestDistance) {
                bestDistance = distance;
                bestHiveId = i + 1;
                // Расстояние до центра улья (не до идеальной точки)
                double dxHive = hiveX - currentPose.position.x;
                double dyHive = hiveY - currentPose.position.y;
                bestDistanceToHive = Math.sqrt(dxHive * dxHive + dyHive * dyHive);
                // Преобразуем в локальную систему координат робота
            }
        }

        return new ShootingHint(
                bestHiveId,
                bestDistance,
                bestDistanceToHive,
                bestForwardBack,
                bestLeftRight,
                bestDistance < goodThreshold
        );
    }
}