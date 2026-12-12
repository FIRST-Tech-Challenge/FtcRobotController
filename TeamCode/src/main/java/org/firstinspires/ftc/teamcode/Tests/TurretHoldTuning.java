package org.firstinspires.ftc.teamcode.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.methods.BatteryVoltage;
import org.firstinspires.ftc.teamcode.methods.BulkReads;
import org.firstinspires.ftc.teamcode.methods.CoordinateTurretControl;
import org.firstinspires.ftc.teamcode.methods.TurretHoldAutoTune;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/** Stationary turret-only hold identification. Does not command drivetrain or shooting mechanisms. */
@TeleOp(name="Turret | Hold Auto Tune", group="Diagnostics")
public final class TurretHoldTuning extends OpMode {
    private DcMotorEx motor;
    private BulkReads bulk;
    private BatteryVoltage battery;
    private TurretHoldAutoTune tune;
    private int zeroTicks;
    private boolean lastA, faulted;
    private double previousTime, lastTelemetry, nextSample, nextFlush, startedAt;
    private BufferedWriter log;
    private File report;
    private String logLocation="No run recorded", message="Release then press GP1 A to begin; GP1 B aborts";

    @Override public void init() {
        motor=hardwareMap.get(DcMotorEx.class,"TurretRot");
        motor.setPower(0);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bulk=new BulkReads(hardwareMap);
        battery=new BatteryVoltage(hardwareMap);
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Align turret ROBOT-FORWARD before START. Keep robot stationary and launcher off.");
        telemetry.addLine("After START, release then press GP1 A for automatic hold tuning (about 8 minutes).");
        telemetry.addLine("Targets within +/-6 deg; outer software limit +/-15 deg; power cap 40%.");
        telemetry.addLine("Keep clear of the turret. GP1 B aborts; Driver Station STOP removes power.");
        telemetry.addLine("No competition or calibration defaults are written.");
        telemetry.update();
    }

    @Override public void start() {
        bulk.clear();
        motor.setPower(0);
        zeroTicks=motor.getCurrentPosition();
        lastA=gamepad1.a;
        previousTime=System.nanoTime()/1e9;
    }

    @Override public void loop() {
        try { runLoop(); }
        catch(RuntimeException ex) {
            motor.setPower(0);
            if(tune!=null) tune.abort("Hardware/runtime error: "+ex.getMessage());
            throw ex;
        }
    }

    private void runLoop() {
        bulk.clear();
        double now=System.nanoTime()/1e9;
        double angle=(motor.getCurrentPosition()-(double)zeroTicks)/CoordinateTurretControl.TICKS_PER_DEGREE;
        double velocity=motor.getVelocity()/CoordinateTurretControl.TICKS_PER_DEGREE;
        boolean a=gamepad1.a && !lastA;
        lastA=gamepad1.a;
        boolean valid=Double.isFinite(angle) && Double.isFinite(velocity)
                && motor.getMode()==DcMotor.RunMode.RUN_WITHOUT_ENCODER
                && now>previousTime && now-previousTime<=.15 && Math.abs(angle)<TurretHoldAutoTune.TRAVEL_LIMIT;
        previousTime=now;
        if(!valid) {
            faulted=true;
            message="Feedback, travel or loop timing fault; restart OpMode";
            if(tune!=null && !tune.finished()) tune.abort(message);
        }
        if(gamepad1.b) {
            if(tune!=null && !tune.finished()) tune.abort("Operator B");
            message="Stopped by B; restart OpMode for a new test";
            faulted=true;
        }
        if(a && !faulted && tune==null) {
            if(Math.abs(angle)>.5 || Math.abs(velocity)>2) message="Start rejected: align forward and wait for rest";
            else if(openLog()) {
                tune=new TurretHoldAutoTune();
                startedAt=now;
                nextSample=now;
                nextFlush=now+.5;
            }
        }
        double power=0;
        if(tune!=null && !tune.finished() && !faulted) power=tune.update(now,angle,velocity);
        // Measured motor-to-encoder sign, shared with ShootingFieldCalibration.
        motor.setPower(CoordinateTurretControl.motorPower(angle,power,-1));
        if(tune!=null) {
            message=tune.status();
            if(log!=null && now>=nextSample) {
                nextSample=now+.01;
                try {
                    log.write(String.format(Locale.US,"%.4f,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.2f\n",
                            now-startedAt,tune.phaseName(),angle,tune.target(),velocity,power,motor.getPower(),
                            tune.settings().kp,tune.settings().kd,tune.settings().minimumPower,
                            tune.settings().toleranceDeg,battery.get()));
                    if(now>=nextFlush) { log.flush(); nextFlush=now+.5; }
                } catch(IOException ex) { failLog(ex); }
            }
            if(tune.finished() && log!=null) {
                motor.setPower(0);
                saveReport();
            }
        }
        if(now-lastTelemetry>=.1) {
            lastTelemetry=now;
            telemetry.addData("Status",message);
            telemetry.addData("Angle / speed / motor power","%.3f deg / %.2f deg/s / %.3f",angle,velocity,motor.getPower());
            telemetry.addData("Bounds","targets +/-6deg; outer limit +/-15deg; max power 40%");
            if(tune!=null) {
                telemetry.addData("Phase / stage",tune.phaseName()+" / "+tune.stageName());
                telemetry.addData("Target",tune.target());
                telemetry.addData("Settings",TurretHoldAutoTune.label(tune.settings()));
                telemetry.addData("Measured breakaway",tune.breakaway());
                telemetry.addData("Validated recommendation",tune.recommended());
            }
            telemetry.addData("Logs",logLocation);
            telemetry.addLine("GP1 A: begin once | GP1 B: abort | STOP: stop. Keep robot stationary.");
            telemetry.update();
        }
    }

    private boolean openLog() {
        try {
            File base=hardwareMap.appContext.getExternalFilesDir(null);
            if(base==null) throw new IOException("App storage unavailable");
            File dir=new File(base,"turret-hold-tuning");
            if(!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create log directory");
            File csv=File.createTempFile("hold-", ".csv",dir);
            report=new File(csv.getAbsolutePath()+"-report.txt");
            log=new BufferedWriter(new FileWriter(csv));
            log.write("time_s,phase,angle_deg,target_deg,velocity_deg_s,encoder_power,motor_power,kp,kd,minimum_power,tolerance_deg,battery_V\n");
            log.flush();
            logLocation=csv.getAbsolutePath();
            return true;
        } catch(IOException ex) { failLog(ex); return false; }
    }

    private void failLog(IOException ex) {
        motor.setPower(0);
        faulted=true;
        message="Log failure: "+ex.getMessage();
        if(tune!=null) tune.abort(message);
        try { if(log!=null) log.close(); } catch(IOException ignored) { }
        log=null;
        logLocation=message;
    }

    private void saveReport() {
        try {
            if(log!=null) { log.close(); log=null; }
            if(report!=null) try(BufferedWriter out=new BufferedWriter(new FileWriter(report))) {
                out.write(tune.report());
            }
        } catch(IOException ex) { failLog(ex); }
    }

    @Override public void stop() {
        if(motor!=null) { motor.setPower(0); motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); }
        if(tune!=null && !tune.finished()) tune.abort("Driver Station STOP");
        if(tune!=null && log!=null) saveReport();
    }
}
