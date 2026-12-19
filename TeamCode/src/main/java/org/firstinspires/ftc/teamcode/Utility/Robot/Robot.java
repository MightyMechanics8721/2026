package org.firstinspires.ftc.teamcode.Utility.Robot;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Mechanisms.Collector.Collector;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Drivetrain;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Geometry.Path;
import org.firstinspires.ftc.teamcode.Mechanisms.HardStop.Hardstop;
import org.firstinspires.ftc.teamcode.Utility.Actuators.MotorController.MotorController;
import org.firstinspires.ftc.teamcode.Mechanisms.Shooter.ShooterMotors;
import org.firstinspires.ftc.teamcode.Mechanisms.Transfer.Transfer;
import org.firstinspires.ftc.teamcode.Utility.Sensors.Battery;
import org.firstinspires.ftc.teamcode.Utility.Utils.Utils;

@Config
public class Robot {

    private final ShooterMotors shooterMotors;
    private final Transfer transfer;

    public final Drivetrain drivetrain;
    private final Hardstop hardstop;
    private final Collector collector;
    public final Battery battery;
    public double transferSpeed = 1;
    private boolean shoot = false;

    public static double transferSpeedShoot = 0.3;
    public final double shootTime = 2;
    public static double shootTimeBurst = 0.5;
    public static double shooterVelocity = 215;
    public final double shooterTolerance = 0.05;
    public final double spinUpTimeout = 1.5;
    public static double maxSpeed = 24;
    public static double revTime = 2;
    public static double autonTransferSpeed = 0.375;
    public Robot(HardwareMap hardwareMap) {
        Battery.initialize(hardwareMap);
        battery = Battery.getInstance();
        shooterMotors = new ShooterMotors(hardwareMap);
        transfer = new Transfer(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        hardstop = new Hardstop(hardwareMap);
        collector = new Collector(hardwareMap);
    }
    public void collectorUp(){
        collector.upCollector();
    }
    public void collectorDown(){
        collector.downCollector();
    }

    public Action collectorUpAuton(){
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                collector.upCollector();
                return false;
            }
        };
    }
    public Action collectorDownAuton(){
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                collector.downCollector();
                return false;
            }
        };
    }
    public void driveToPose(double x, double y, double heading,
                            double distanceThreshold, double angleThreshold) {
        drivetrain.goToPoseFunction(
                Utils.makePoseVector(x, y, heading),
                distanceThreshold, Math.toRadians(angleThreshold), true);
    }

    public void setShooterVelocity(double velocity) {
        shooterMotors.setVelocityShooter(velocity);
//        if(Math.abs(velocity - shooterMotors.getVelocity()) < velocity * shooterTolerance){
//            hardstop.openHardStop();
//            shoot = true;
//        } else{
//            shoot = false;
//        }
    }
    public Action setShooterVelocityAction(double velocity){
       return new Action() {
           @Override
           public boolean run(@NonNull TelemetryPacket telemetryPacket) {
               shooterMotors.setVelocityShooter(velocity);
               if(Math.abs(velocity - shooterMotors.getVelocity()) < velocity * shooterTolerance){
                   hardstop.openHardStop();
                  return false;
               } else{
                   hardstop.closeHardStop();
                   return true;
               }

           }
       };
    }
    public void openHS(){
        hardstop.openHardStop();
    }
    public void closeHS(){
        hardstop.closeHardStop();
    }
    public boolean getShoot(){
        return shoot;
    }
    public void stopShooter() {
        hardstop.closeHardStop();
        shooterMotors.stopShooter();
    }

    public void setTransferPower(double power) {
        transfer.setTransferPower(power, power);
    }
    public void setIntakePower(double power){
        transfer.setIntakePower(power);
    }
    public void setIndexerPower(double power){
        transfer.setIndexerPower(power);
    }
    public void savePose() {
        RobotStorage.getInstance().setPose(
                drivetrain.state.get(0, 0),
                drivetrain.state.get(1, 0),
                Math.toDegrees(drivetrain.state.get(2, 0)));
    }

    public Action autonLoop(Action action) {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                shooterMotors.setVelocityShooter(shooterVelocity);
                drivetrain.clearBulkCache();
                packet.put("Current Total", MotorController.getTotalCurrent());
                boolean running = action.run(packet);
                savePose();
                return running;
            }
        };
    }
    public Action autonLoopPark(Action action) {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                drivetrain.clearBulkCache();
                boolean running = action.run(packet);
                savePose();
                return running;
            }
        };
    }

    // loads the pose auton saved into the drivetrain
    public void loadPose() {
        RobotStorage storage = RobotStorage.getInstance();
        drivetrain.setInitialPose(storage.getX(), storage.getY(), storage.getHeading());
    }

    public Action setTransfer(double p1) {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                transfer.setTransferPower(p1, p1);
                return false;
            }
        };
    }
    public Action setTransfer(double p1, double p2) {
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                transfer.setTransferPower(p1, p2);
                return false;
            }
        };
    }
    public Action stopTransfer(){
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
            transfer.setTransferPower(0,0);
                return false;
            }
        };
    }
    public Action setShooterMotors( double p){
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                shooterMotors.setVelocityShooter(p);
                return false;
            }
        };
    }
    public Action stopShooterMotors(){
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                hardstop.closeHardStop();
                shooterMotors.stopShooter();
                return false;
            }
        };
    }

    public Action openHardStop(){
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                hardstop.openHardStop();
                return false;
            }
        };
    }
    public Action closeHardStop(){
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                hardstop.closeHardStop();
                return false;
            }
        };
    }


    public double getShooterSpeed(){
        return shooterMotors.getVelocity();
    }

    // TODO ------ AUTON ------

    /**
     * @param path
     * @param seconds timeout
     * @param distanceThreshold INCHES
     * @param angleThreshold DEGREES
     * @param maxSpeed ~120
     * @param useStoppingDistance
     */
    public Action followPathTimed(Path path,
                                  double seconds,
                                  double distanceThreshold,
                                  double angleThreshold,
                                  double maxSpeed, boolean useStoppingDistance){
        return new Action() {
            private ElapsedTime timer = null;
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                if(timer == null){
                    timer = new ElapsedTime();
                }
                if(timer.seconds() >= seconds){
                    drivetrain.stopMotors().run(telemetryPacket);
                    return false;
                }
                drivetrain.localize();
                drivetrain.updateTelemetry(telemetryPacket);
                return drivetrain.followPathFunction(path, maxSpeed, distanceThreshold, Math.toRadians(angleThreshold), useStoppingDistance);
            }
        };
    }

    public Action intakePathTimed(Path path,
                                  double seconds,
                                  double distanceThreshold,
                                  double angleThreshold,
                                  double maxSpeed, boolean useStoppingDistance, double intakePower){
        return new Action() {
            private ElapsedTime timer = null;
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                if(timer == null){
                    timer = new ElapsedTime();
                }
                drivetrain.updateTelemetry(telemetryPacket);
                drivetrain.localize();
                transfer.setTransferPower(intakePower, intakePower);

                boolean running = drivetrain.followPathFunction(path, maxSpeed, distanceThreshold, Math.toRadians(angleThreshold), useStoppingDistance);
                if(!running || timer.seconds() > seconds){
                    transfer.setTransferPower(0, 0);
                    drivetrain.stopMotors().run(telemetryPacket);
                    return false;
                }
                return true;
            }
        };
    }

    public Action intakePathTimedWAIT(Path path,
                                  double seconds,
                                  double distanceThreshold,
                                  double angleThreshold,
                                  double maxSpeed, boolean useStoppingDistance, double intakePower){
        return new Action() {
            private ElapsedTime timer = null;
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                if(timer == null){
                    timer = new ElapsedTime();
                }
                drivetrain.updateTelemetry(telemetryPacket);
                drivetrain.localize();
                transfer.setTransferPower(intakePower, intakePower);
                drivetrain.followPathFunction(path, maxSpeed, distanceThreshold, Math.toRadians(angleThreshold), useStoppingDistance);

                if(timer.seconds() > seconds){
                    transfer.setTransferPower(0, 0);
                    drivetrain.stopMotors().run(telemetryPacket);
                    return false;
                }
                return true;
            }
        };
    }
    public Action shooterSpeedTimed(double velocity, double tolerance, double seconds){
        return new Action() {
            private ElapsedTime timer = null;
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                if(timer == null){
                    timer = new ElapsedTime();
                }
                boolean atSpeed = Math.abs(shooterMotors.getVelocity() - velocity) <= velocity * tolerance;
                return !atSpeed && timer.seconds() < seconds;
            }
        };
    }

    public Action shootPath(Path path,
                                  double seconds,
                                  double distanceThreshold,
                                  double angleThreshold,
                                  double maxSpeed, boolean useStoppingDistance){
        Action sequence = new SequentialAction(
                closeHardStop(),
                followPathTimed(path, seconds, distanceThreshold, angleThreshold, maxSpeed, useStoppingDistance),
                shooterSpeedTimed(shooterVelocity, shooterTolerance, spinUpTimeout),
                shoot(shootTime));
        return new Action() {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                shooterMotors.setVelocityShooter(shooterVelocity);
                if(sequence.run(telemetryPacket)){
                    return true;
                }
                stopShooterMotors().run(telemetryPacket);
                return false;
            }
        };
    }
    public SequentialAction shoot(double time){
       return new SequentialAction(openHardStop(),
               new SleepAction(0.05),
               setTransfer(transferSpeed),
               new SleepAction(time),
               stopTransfer());
    }
    public SequentialAction shootAuton(){
        return new SequentialAction(
                    setTransfer(autonTransferSpeed),
                    new SleepAction(shootTime),
                    stopTransfer());
    }
    public SequentialAction shootFinal(){
        return new SequentialAction(
                openHardStop(),
                new SleepAction(0.75),
                shootAuton(),
                stopShooterMotors(),
                closeHardStop()
        );
    }
    public SequentialAction intakeInPlace(double s){
        return new SequentialAction(
                setTransfer(1),
                new SleepAction(s)
        );
    }

}
