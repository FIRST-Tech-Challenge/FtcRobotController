package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;

class AutoOffsets extends TuningOpMode<Vector2D> {
    enum Method {
        MANUAL,
        AUTOMATIC
    }

    public static double POWER = 0.5;
    public static double RUNTIME = 5;

    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> drivetrainFunction;
    private final ElapsedTime timer = new ElapsedTime();

    AutoOffsets(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction) {
        super("Automatic Offsets Identification",
                "Automatically identifies the offsets by spinning your robot in place for " + RUNTIME + " seconds.\n"
                        + "Make sure the robot has room to turn.",
                true);
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
    }

    @Override
    protected Vector2D runTuningOpMode() throws InterruptedException {
        Localizer localizer = localizerFunction.apply(hardwareMap);
        Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);
        localizer.setPose(Pose.zero());
        localizer.update();

        Thread.sleep(1000);
        waitForStart();
        PinpointTuner.zeroPose(localizer);

        List<Vector2D> points = new ArrayList<>();
        double totalHeading = 0;
        double prevHeading = localizer.pose().heading();
        timer.reset();
        try {
            while (!isStopRequested() && timer.seconds() < RUNTIME) {
                drivetrain.drive(new DrivePowers(0, 0, POWER), true);
                localizer.update();
                if (!isStopRequested()) {
                    Pose pose = localizer.pose();
                    points.add(pose.toVector2D());
                    totalHeading += Angle.normalizeSigned(pose.heading() - prevHeading);
                    prevHeading = pose.heading();
                }

                telemetry.addData("samples", points.size());
                telemetry.addData("turned", Math.toDegrees(totalHeading));
                telemetry.update();
            }
        } finally {
            drivetrain.stop();
        }

        return center(points, totalHeading);
    }

    static Vector2D center(List<Vector2D> points, double totalHeading) {
        if (Double.isNaN(totalHeading) || Math.abs(totalHeading) < 2 * Math.PI) {
            throw new IllegalStateException("Robot turned less than one rotation, increase POWER.");
        }
        if (points.size() < 50) {
            throw new IllegalStateException("Only " + points.size() + " samples recorded, let the robot finish spinning.");
        }
        double[] circle = fitCircle(points);
        if (circle[2] > 24) {
            throw new IllegalStateException("Offset over 24 inches, check pod directions.");
        }
        if (Double.isNaN(circle[2]) || circle[3] > 0.5) {
            throw new IllegalStateException("Robot didn't spin in place, try lower POWER.");
        }
        return Vector2D.cartesian(circle[0], circle[1]);
    }

    private static double[] fitCircle(List<Vector2D> points) {
        int n = points.size();
        double meanX = 0, meanY = 0;
        for (Vector2D p : points) {
            meanX += p.x();
            meanY += p.y();
        }
        meanX /= n;
        meanY /= n;

        double suu = 0, suv = 0, svv = 0, su = 0, sv = 0;
        for (Vector2D p : points) {
            double u = p.x() - meanX, v = p.y() - meanY, r = u * u + v * v;
            suu += u * u;
            suv += u * v;
            svv += v * v;
            su += u * r;
            sv += v * r;
        }
        double det = 2 * (suu * svv - suv * suv);
        double uc = (su * svv - sv * suv) / det;
        double vc = (sv * suu - su * suv) / det;
        double radius = Math.sqrt(uc * uc + vc * vc + (suu + svv) / n);

        double sum = 0;
        for (Vector2D p : points) {
            double residual = Math.hypot(p.x() - meanX - uc, p.y() - meanY - vc) - radius;
            sum += residual * residual;
        }
        return new double[]{meanX + uc, meanY + vc, radius, Math.sqrt(sum / n)};
    }

    static Vector2D turnOffset(Pose position) {
        double heading = Angle.normalizeSigned(position.heading());
        if (Double.isNaN(heading) || Math.abs(heading) < Math.PI / 2) {
            throw new IllegalStateException("Turn about 180 degrees, only turned " + Math.round(Math.toDegrees(heading)) + ".");
        }
        double c = Math.cos(heading);
        double s = Math.sin(heading);
        double k = (c - 1) * (c - 1) + s * s;
        return Vector2D.cartesian(((c - 1) * position.x() + s * position.y()) / k, (-s * position.x() + (c - 1) * position.y()) / k);
    }
}
