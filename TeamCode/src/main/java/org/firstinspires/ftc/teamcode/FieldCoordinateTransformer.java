package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;

import java.util.HashMap;
import java.util.Map;

/**
 * Класс для преобразования данных AprilTag (из системы координат камеры)
 * в глобальные координаты поля (Field Coordinates).
 *
 * Система координат поля (Сезон 2026-2027):
 * - Начало (0,0) в центре поля.
 * - Ось X: Вдоль длинной стороны поля.
 * - Ось Y: От Красного альянса к Синему альянсу.
 * - Угол (Heading): 0 градусов смотрит в сторону Синего альянса (вдоль +Y).
 */
public class FieldCoordinateTransformer {

    // --------------------------------------------------------------------------
    // НАСТРОЙКИ КАМЕРЫ (ЗАПОЛНИТЬ ВАШИМИ ДАННЫМИ)
    // --------------------------------------------------------------------------

    /**
     * Смещение камеры относительно ЦЕНТРА РОБОТА.
     * Измерьте рулеткой от геометрического центра робота до объектива камеры.
     * Единицы измерения: МЕТРЫ.
     */
    private static final double CAMERA_OFFSET_X_METERS = 0.0; // ДОБАВИТЬ: Смещение влево/вправо (+ вправо, - влево)
    private static final double CAMERA_OFFSET_Y_METERS = 0.0; // ДОБАВИТЬ: Смещение вперед/назад (+ вперед, - назад)
    private static final double CAMERA_OFFSET_Z_METERS = 0.0; // ДОБАВИТЬ: Смещение вверх/вниз (обычно не влияет на XY навигацию)

    /**
     * Угол поворота камеры относительно направления движения робота.
     * Если камера смотрит строго вперед, то 0.
     * Если камера повернута вправо, угол положительный.
     * Единицы: ГРАДУСЫ.
     */
    private static final double CAMERA_MOUNTING_ANGLE_DEGREES = 0.0; // ДОБАВИТЬ: Угол установки камеры (0 если смотрит прямо)

    // --------------------------------------------------------------------------
    // КОНФИГУРАЦИЯ ПОЛЯ (ЗАПОЛНИТЬ КООРДИНАТАМИ ТЕГОВ)
    // --------------------------------------------------------------------------

    /**
     * Карта позиций AprilTags на поле.
     * Key: ID тега.
     * Value: Объект TagLocation с координатами центра тега на поле и его ориентацией.
     *
     * ВАЖНО: Координаты должны быть взяты из официальной документации FTC сезона 2026-2027.
     * Ориентация тега (tagHeadingDeg): Куда смотрит ЛИЦО тега?
     * Например, если тег висит на стене Красного альянса и смотрит в центр поля,
     * а ось Y направлена к Синему, то угол может быть 90 или -90 градусов в зависимости от стены.
     */
    private static final Map<Integer, TagLocation> FIELD_TAGS = new HashMap<>();

    static {
        // ПРИМЕРЫ ЗАПОЛНЕНИЯ (ЗАМЕНИТЕ НА РЕАЛЬНЫЕ ДАННЫЕ СЕЗОНА 2026-2027)

        // Тег ID 1: Например, на задней стене Красного альянса
        // ДОБАВИТЬ: Реальные координаты X, Y и угол ориентации тега
        FIELD_TAGS.put(31, new TagLocation(
                0,  // X
                0,  // Y
                0.05,   // Z (например, тег висит на высоте 50 см)
                90.0   // Heading
        ));

        // Тег ID 2
        FIELD_TAGS.put(2, new TagLocation(
                -1.5,  // X
                -1.0,  // Y
                0.5,   // Z (например, тег висит на высоте 50 см)
                90.0   // Heading
        ));

        // Тег ID 3
        FIELD_TAGS.put(3, new TagLocation(
                -1.5,  // X
                -1.0,  // Y
                0.5,   // Z (например, тег висит на высоте 50 см)
                90.0   // Heading
        ));

        // ... добавьте остальные теги здесь ...
    }

    // --------------------------------------------------------------------------
    // ОСНОВНОЙ МЕТОД ПРЕОБРАЗОВАНИЯ
    // --------------------------------------------------------------------------

    /**
     * Вычисляет глобальную позицию робота на основе обнаруженного AprilTag.
     *
     * @param detection Объект обнаружения AprilTag из VisionPortal
     * @return RobotPoseGlobal объект с координатами X, Y и углом Heading на поле.
     *         Возвращает null, если тег не найден в базе или данные pose отсутствуют.
     */
    /**
     * Вычисляет глобальную позицию робота на основе обнаруженного AprilTag.
     * Использует безопасную проверку типа (instanceof) для SDK 10+/12.
     */
    public static RobotPoseGlobal calculateRobotPosition(AprilTagDetection detection) {
        // 1. Базовая проверка на null
        if (detection == null) {
            return null;
        }

        // 2. КЛЮЧЕВОЕ ИЗМЕНЕНИЕ: Проверяем, является ли детекция одиночным тегом
        // Только AprilTagSingleDetection имеет поле .id и .ftcPose
        if (!(detection instanceof org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection)) {
            // Если это кластер или другой тип, возвращаем null
            return null;
        }

        // 3. Приводим тип к одиночной детекции
        org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection singleDetection =
                (org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection) detection;

        // 4. Теперь безопасно получаем ID и Pose
        int tagId = singleDetection.id;

        // Проверка на наличие данных позы (ftcPose может быть null, если тег не в библиотеке процессора)
        if (singleDetection.ftcPose == null) {
            return null;
        }

        // 5. Проверяем, знаем ли мы положение этого тега на поле
        TagLocation tagOnField = FIELD_TAGS.get(tagId);
        if (tagOnField == null) {
            return null; // Тег неизвестен
        }

        // 6. Получаем данные позы
        AprilTagPoseFtc ftcPose = singleDetection.ftcPose;

        double tagX_cam = ftcPose.x;
        double tagY_cam = ftcPose.y;
        double tagZ_cam = ftcPose.z;

        double yaw = ftcPose.yaw;
        double pitch = ftcPose.pitch;
        double roll = ftcPose.roll;

        // 7. Вычисляем позицию КАМЕРЫ относительно ТЕГА (инверсия)
        double[] camPosRelToTag = invertPose(tagX_cam, tagY_cam, tagZ_cam, yaw, pitch, roll);

        double camX_tag = camPosRelToTag[0];
        double camY_tag = camPosRelToTag[1];
        double camHeadingRelToTag = camPosRelToTag[3];

        // 8. Переходим от Камеры к Центру Робота
        double robotX_relToTag = camX_tag - transformOffsetX(CAMERA_OFFSET_X_METERS, CAMERA_OFFSET_Y_METERS, Math.toRadians(camHeadingRelToTag));
        double robotY_relToTag = camY_tag - transformOffsetY(CAMERA_OFFSET_X_METERS, CAMERA_OFFSET_Y_METERS, Math.toRadians(camHeadingRelToTag));

        double robotHeadingRelToTag = camHeadingRelToTag - CAMERA_MOUNTING_ANGLE_DEGREES;

        // 9. Переходим к Глоба  льным координатам Поля
        double tagHeadingRad = Math.toRadians(tagOnField.headingDeg);
        double cosT = Math.cos(tagHeadingRad);
        double sinT = Math.sin(tagHeadingRad);

        double globalX = tagOnField.x + (robotX_relToTag * cosT - robotY_relToTag * sinT);
        double globalY = tagOnField.y + (robotX_relToTag * sinT + robotY_relToTag * cosT);

        double globalHeading = tagOnField.headingDeg + robotHeadingRelToTag;
        globalHeading = normalizeAngle(globalHeading);

        return new RobotPoseGlobal(globalX, globalY, globalHeading);
    }
    private static double[] invertPose(double tx, double ty, double tz, double yaw, double pitch, double roll) {
        // Создаем матрицу вращения R из углов Euler (порядок ZYX обычно для FTC SDK)
        double[][] R = createRotationMatrix(yaw, pitch, roll);

        // Инверсия вращения - это транспонирование матрицы (для ортогональных матриц)
        double[][] R_inv = transpose(R);

        // Вектор позиции тега
        double[] tVec = {tx, ty, tz};

        // Новая позиция = -R_inv * tVec
        double[] newPos = multiplyMatrixVector(R_inv, tVec);

        double camX = -newPos[0];
        double camY = -newPos[1];
        double camZ = -newPos[2];

        // Инверсия углов (упрощенная, работает хорошо для малых углов наклона,
        // но для точности лучше использовать кватернионы, однако для FTC навигации часто достаточно этого)
        // Более строгий способ: получить углы из R_inv
        double[] angles = getEulerAnglesFromMatrix(R_inv);

        return new double[]{camX, camY, camZ, angles[0]}; // Возвращаем X, Y, Z и Yaw
    }

    private static double[][] createRotationMatrix(double yawDeg, double pitchDeg, double rollDeg) {
        double y = Math.toRadians(yawDeg);
        double p = Math.toRadians(pitchDeg);
        double r = Math.toRadians(rollDeg);

        double cy = Math.cos(y), sy = Math.sin(y);
        double cp = Math.cos(p), sp = Math.sin(p);
        double cr = Math.cos(r), sr = Math.sin(r);

        // Матрица вращения R = Rz(yaw) * Ry(pitch) * Rx(roll)
        double[][] R = new double[3][3];

        R[0][0] = cy * cp;
        R[0][1] = cy * sp * sr - sy * cr;
        R[0][2] = cy * sp * cr + sy * sr;

        R[1][0] = sy * cp;
        R[1][1] = sy * sp * sr + cy * cr;
        R[1][2] = sy * sp * cr - cy * sr;

        R[2][0] = -sp;
        R[2][1] = cp * sr;
        R[2][2] = cp * cr;

        return R;
    }

    private static double[][] transpose(double[][] matrix) {
        double[][] result = new double[3][3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                result[i][j] = matrix[j][i];
            }
        }
        return result;
    }

    private static double[] multiplyMatrixVector(double[][] m, double[] v) {
        double[] res = new double[3];
        for (int i = 0; i < 3; i++) {
            res[i] = m[i][0]*v[0] + m[i][1]*v[1] + m[i][2]*v[2];
        }
        return res;
    }

    // Извлечение Yaw из матрицы вращения (предполагаем порядок ZYX)
    private static double[] getEulerAnglesFromMatrix(double[][] R) {
        double yaw = Math.atan2(R[1][0], R[0][0]);
        double pitch = Math.atan2(-R[2][0], Math.sqrt(R[2][1]*R[2][1] + R[2][2]*R[2][2]));
        double roll = Math.atan2(R[2][1], R[2][2]);

        return new double[]{Math.toDegrees(yaw), Math.toDegrees(pitch), Math.toDegrees(roll)};
    }

    /**
     * Преобразует смещение камеры в систему координат текущего угла обзора
     */
    private static double transformOffsetX(double offX, double offY, double angleRad) {
        return offX * Math.cos(angleRad) - offY * Math.sin(angleRad);
    }

    private static double transformOffsetY(double offX, double offY, double angleRad) {
        return offX * Math.sin(angleRad) + offY * Math.cos(angleRad);
    }

    private static double normalizeAngle(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    // --------------------------------------------------------------------------
    // ВСПОМОГАТЕЛЬНЫЕ КЛАССЫ ДАННЫХ
    // --------------------------------------------------------------------------

    /**
     * Хранит информацию о положении тега на поле
     */
    public static class TagLocation {
        public final double x;
        public final double y;
        public final double z;       // <--- ДОБАВИТЬ: Высота центра тега над полом (метры)
        public final double headingDeg;

        public TagLocation(double x, double y, double z, double headingDeg) {
            this.x = x;
            this.y = y;
            this.z = z;              // <--- Инициализация Z
            this.headingDeg = headingDeg;
        }
    }

    /**
     * Результат вычисления: позиция робота на поле
     */
    public static class RobotPoseGlobal {
        public final double x;       // Глобальный X (метры)
        public final double y;       // Глобальный Y (метры)
        public final double heading; // Глобальный угол (градусы)

        public RobotPoseGlobal(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }

        @Override
        public String toString() {
            return String.format("Pose: X=%.3f, Y=%.3f, H=%.2f°", x, y, heading);
        }
    }
}