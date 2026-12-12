package org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain;


import static org.firstinspires.ftc.teamcode.Utility.Utils.Utils.makePoseVector;

import androidx.annotation.NonNull;

import java.util.List;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import org.ejml.simple.SimpleMatrix;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Utils.Drawing;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Utils.DrivetrainMotorController;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Utils.GeometricController;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Utils.PoseController;
import org.firstinspires.ftc.teamcode.Utility.Utils.Controllers.Constants.FFConstants;
import org.firstinspires.ftc.teamcode.Utility.Utils.Controllers.Constants.PIDConstants;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Geometry.Path;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Localizers.TwoWheelOdometery;
import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Models.MecanumKinematicModel;
import org.firstinspires.ftc.teamcode.Utility.Utils.Utils;
import org.firstinspires.ftc.teamcode.Utility.Actuators.DcMotorAdvanced;


/**
 * Drivetrain class manages the robot's drive system, including motor control, odometry, and path
 * following. It provides methods for both autonomous and manual control, as well as telemetry
 * updates. This class is designed for use in FTC robots with mecanum or omni drive systems.
 * <p>
 * Inclues - Motor initialization and configuration - Odometry-based localization - Path following
 * and pose targeting - Manual control via controller inputs - Telemetry reporting for dashboard and
 * driver station
 */
@Config
public class Drivetrain {
    public static PoseConstants POSE_CONSTANTS = new PoseConstants();
    public static FollowerConstants FOLLOWER_CONSTANTS = new FollowerConstants();
    public static FFConstantsController FF_CONSTANTS = new FFConstantsController();
    public static MechanicalParameters MECHANICAL_PARAMETERS = new MechanicalParameters();
    public static ThresholdParameters THRESHOLD_PARAMETERS = new ThresholdParameters();
    public static DebuggingParameters DEBUGGING_PARAMETERS = new DebuggingParameters();
    public final TwoWheelOdometery twoWheelOdo;
    private final List<LynxModule> allHubs;
    public final DcMotorAdvanced motorLeftFront;
    public final DcMotorAdvanced motorLeftBack;
    public final DcMotorAdvanced motorRightBack;
    public final DcMotorAdvanced motorRightFront;
    private final DrivetrainMotorController motorController;
    private final GeometricController geometricController;
    private final SimpleMatrix stopMatrix = new SimpleMatrix(4, 1);
    private final PoseController poseController;
    private final PoseController followController;
    private final MecanumKinematicModel mecanumKinematicModel;
    public SimpleMatrix shootWhileMovingPose;
    public SimpleMatrix driftedPose;
    public SimpleMatrix preloadPose;
    public SimpleMatrix state;
    public double current = 0;
    private TelemetryPacket packet;


    /**
     * Initializes the Drivetrain (Wheels of the Robot)
     *
     * @param hardwareMap The hardwareMap of the Robot, describes which port of the hub is connected
     * to which name
     */
    public Drivetrain(HardwareMap hardwareMap) {
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            current = hub.getCurrent(CurrentUnit.MILLIAMPS);
        }

        this.motorController = new DrivetrainMotorController(FF_CONSTANTS);
        this.poseController = new PoseController(
                POSE_CONSTANTS.xPIDConstants,
                POSE_CONSTANTS.yPIDConstants,
                POSE_CONSTANTS.headingPIDConstants
        );
        this.geometricController = new GeometricController(
                FOLLOWER_CONSTANTS.positionLookahead,
                FOLLOWER_CONSTANTS.headingLookahead
        );
        this.followController = new PoseController(
                FOLLOWER_CONSTANTS.xPIDConstants,
                FOLLOWER_CONSTANTS.yPIDConstants,
                FOLLOWER_CONSTANTS.headingPIDConstants
        );

        this.twoWheelOdo = new TwoWheelOdometery(hardwareMap);

        this.mecanumKinematicModel = new MecanumKinematicModel(MECHANICAL_PARAMETERS);

        this.motorLeftFront = new DcMotorAdvanced(
                hardwareMap.get(DcMotorEx.class, "lfm"),
                THRESHOLD_PARAMETERS.maxVoltage,
                THRESHOLD_PARAMETERS.acceptablePowerDifference
        );
        this.motorLeftBack = new DcMotorAdvanced(
                hardwareMap.get(DcMotorEx.class, "lbm"),
                THRESHOLD_PARAMETERS.maxVoltage,
                THRESHOLD_PARAMETERS.acceptablePowerDifference
        );
        this.motorRightBack = new DcMotorAdvanced(
                hardwareMap.get(DcMotorEx.class, "rbm"),
                THRESHOLD_PARAMETERS.maxVoltage,
                THRESHOLD_PARAMETERS.acceptablePowerDifference
        );
        this.motorRightFront = new DcMotorAdvanced(
                hardwareMap.get(DcMotorEx.class, "rfm"),
                THRESHOLD_PARAMETERS.maxVoltage,
                THRESHOLD_PARAMETERS.acceptablePowerDifference
        );

        this.motorLeftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        this.motorLeftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        this.motorRightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        this.motorRightBack.setDirection(DcMotorSimple.Direction.FORWARD);

        this.motorLeftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.motorLeftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.motorRightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.motorRightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        this.motorLeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.motorLeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.motorRightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.motorRightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        this.motorLeftFront.setPower(0);
        this.motorLeftBack.setPower(0);
        this.motorRightFront.setPower(0);
        this.motorRightBack.setPower(0);

        this.state = new SimpleMatrix(6, 1);
        this.driftedPose = new SimpleMatrix(3, 1);
        this.preloadPose = new SimpleMatrix(3, 1);
        this.shootWhileMovingPose = new SimpleMatrix(3, 1);

        this.twoWheelOdo.resetPosAndRecalibrateIMU();
    }

    /**
     * Sets the Position of the bot in its start position.
     * <p>
     * NOTE: Make sure 'setTelemetry' is called before this.
     *
     * @param xPosition Initial X position (inches)
     * @param yPosition Initial Y position (inches)
     * @param heading Initial heading (degrees)
     */
    public void setInitialPose(double xPosition, double yPosition, double heading) {
        this.twoWheelOdo.odo.setPosX(xPosition, DistanceUnit.INCH);
        this.twoWheelOdo.odo.setPosY(yPosition, DistanceUnit.INCH);
        this.twoWheelOdo.odo.setHeading(heading, AngleUnit.DEGREES);

        this.localize();
    }

    public void localize() {
        this.state = this.twoWheelOdo.calculate();

        this.driftedPose =
                this.state.extractMatrix(0, 3, 0, 1).plus(this.computeStoppingDistance());
        this.preloadPose =
                this.state.extractMatrix(0, 3, 0, 1);
        this.state.get(0, 0); // x-position (in)
        this.state.get(1, 0); // y-position (in)
        this.state.get(2, 0); // heading (rad)
        this.state.get(3, 0); // long. velocity (in/s)
        this.state.get(4, 0); // lat. velocity (in/s)
        this.state.get(5, 0); // turning rate (rad/s)

        SimpleMatrix bodyFrameVelocities = state.extractMatrix(3, 6, 0, 1);
        SimpleMatrix fieldFrameVelocites = Utils.rotateBodyToGlobal(
                bodyFrameVelocities,
                this.state.get(2, 0)
        );

        SimpleMatrix shootWhileMovingPose = new SimpleMatrix(3, 1);
        shootWhileMovingPose.set(
                0,
                0,
                this.state.get(0, 0)
                        + THRESHOLD_PARAMETERS.compensationFactor * fieldFrameVelocites.get(0, 0)

        );
        shootWhileMovingPose.set(
                1,
                0,
                this.state.get(1, 0)
                        + THRESHOLD_PARAMETERS.compensationFactor * fieldFrameVelocites.get(1, 0)

        );
        shootWhileMovingPose.set(
                2,
                0,
                this.state.get(2, 0)
                        + THRESHOLD_PARAMETERS.compensationFactorTheta * fieldFrameVelocites.get(
                        2,
                        0
                )

        );
        this.shootWhileMovingPose = shootWhileMovingPose;
    }
    public void updateTelemetry(TelemetryPacket packet) {
        this.packet = packet;
        Drawing.drawRobot(state, packet.fieldOverlay(), "black");
        if (!DEBUGGING_PARAMETERS.printTelemetry) return;

        this.packet.put("x pos (in)", this.state.get(0, 0));
        this.packet.put("y pos (in)", this.state.get(1, 0));
        this.packet.put("heading (deg)", Math.toDegrees(this.state.get(2, 0)));
        this.packet.put("long. vel (in/s)", this.state.get(3, 0));
        this.packet.put("lat vel (in/s)", this.state.get(4, 0));
        this.packet.put("yaw vel (deg/s)", Math.toDegrees(this.state.get(5, 0)));
    }

    private double stoppingDistanceX(double xVelocity) {
        return 0.132 * xVelocity + 0.00132 * xVelocity * xVelocity;
    }

    private double stoppingDistanceY(double yVelocity) {
        return 0.0716 * yVelocity + 0.00213 * yVelocity * yVelocity;
    }

    private double stoppingAngle(double angularVelocity) {
        return 0.0658 * angularVelocity + 0.00522 * angularVelocity * angularVelocity;
    }
    private SimpleMatrix computeStoppingDistance() {
        SimpleMatrix stopDistance = new SimpleMatrix(
                new double[][]{
                        new double[]{
                                Math.signum(this.state.get(3, 0)) * this.stoppingDistanceX(
                                        Math.abs(this.state.get(3, 0)))
                        },
                        new double[]{
                                Math.signum(this.state.get(4, 0)) * this.stoppingDistanceY(
                                        Math.abs(this.state.get(4, 0)))
                        },
                        new double[]{
                                Math.signum(this.state.get(5, 0)) * this.stoppingAngle(
                                        Math.abs(this.state.get(5, 0))
                                )
                        }
                }
        );
        SimpleMatrix stopDistanceGlobal = Utils.rotateBodyToGlobal(
                stopDistance, this.state.get(
                        2,
                        0
                )
        );
        return stopDistanceGlobal;
    }

    public SimpleMatrix getPose(){
        return state;
    }
    /**
     * Sets the power to the wheels & records Previous Power. Only updates power if the change
     * exceeds acceptablePowerDifference to save battery.
     *
     * @param powers matrix of wheel power values (order:lfm, lbm, rbm, rfm)
     */
    public void setPower(SimpleMatrix powers) {
        double powerLeftFront = powers.get(0, 0);
        double powerLeftBack = powers.get(1, 0);
        double powerRightBack = powers.get(2, 0);
        double powerRightFront = powers.get(3, 0);

        motorLeftFront.setPower(powerLeftFront);
        motorLeftBack.setPower(powerLeftBack);
        motorRightBack.setPower(powerRightBack);
        motorRightFront.setPower(powerRightFront);

    }

    /**
     * Sets the Wheels speed and acceleration.
     *
     * @param wheelSpeeds Current Wheel Speed
     * @param wheelAccelerations Increment of Wheel Speed
     */
    public void setWheelSpeedAcceleration(
            SimpleMatrix wheelSpeeds,
            SimpleMatrix wheelAccelerations
    ) {
        // TODO: multiply by gear reduction
        setPower(motorController.calculate(wheelSpeeds, wheelAccelerations));
    }


    public boolean inPositionThreshold(
            double[] desiredPos, double distanceThreshold
    ) {
        double distanceToGoal = Utils.calculateDistance(
                this.state.get(0, 0),
                this.state.get(1, 0),
                desiredPos[0],
                desiredPos[1]
        );
        return Math.abs(distanceToGoal) <= Math.abs(distanceThreshold);
    }

    private boolean inHeadingThreshold(double heading, double angleThreshold) {
        double headingError = Utils.angleWrap(heading - this.state.get(2, 0));
        return Math.abs(headingError) <= Math.abs(angleThreshold);
    }

    public boolean inStoppingZone(
            SimpleMatrix desiredPose, double distanceThreshold,
            double angleThreshold
    ) {
        double[] desiredPosition = {desiredPose.get(0, 0), desiredPose.get(1, 0)};
        return inPositionThreshold(desiredPosition, distanceThreshold) && this.inHeadingThreshold(
                desiredPose.get(2, 0),
                angleThreshold
        );
    }

    public boolean goToPoseFunction(
            SimpleMatrix desiredPose,
            double distanceThreshold,
            double angleThreshold,
            boolean useStoppingDistance
    ) {
        boolean readyToStop = this.inStoppingZone(
                desiredPose,
                distanceThreshold,
                angleThreshold
        );
        if (readyToStop) {
            setPower(this.stopMatrix);
            return false;
        }
        Canvas canvas = this.packet.fieldOverlay();
        double[] desiredPosition = {desiredPose.get(0, 0), desiredPose.get(1, 0)};
        Drawing.drawCircle(desiredPosition, canvas, distanceThreshold, "green", false);
        SimpleMatrix pose = state.extractMatrix(0, 3, 0, 1);
        if (useStoppingDistance) {
            pose = this.driftedPose;
            Drawing.drawRobot(this.driftedPose, canvas, "blue");
        }
        SimpleMatrix targetTwist = this.poseController.calculate(pose, desiredPose);
        SimpleMatrix wheelSpeeds = this.mecanumKinematicModel.inverseKinematics(targetTwist);
        SimpleMatrix wheelAccelerations = new SimpleMatrix(4, 1);
        this.setWheelSpeedAcceleration(wheelSpeeds, wheelAccelerations);
        return true;
    }

    public Action goToPose(
            SimpleMatrix desiredPose,
            double distanceThreshold,
            double angleThreshold,
            boolean useStoppingDistance
    ) {
        Drivetrain drivetrain = this;
        return new Action() {

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                drivetrain.localize();
                drivetrain.updateTelemetry(packet);

                return drivetrain.goToPoseFunction(
                        desiredPose, distanceThreshold,
                        angleThreshold,
                        useStoppingDistance
                );
            }
        };

    }

    public boolean followPathFunction(
            Path path, double maxSpeed, double distanceThreshold, double angleThreshold
            , boolean useStoppingDistance
    ) {
        Canvas canvas = this.packet.fieldOverlay();
        Drawing.drawPath(path.getWaypoints(), canvas, "red");
        if (this.inPositionThreshold(path.getFinalPoint(), FOLLOWER_CONSTANTS.headingLookahead)) {
            SimpleMatrix desiredPose = makePoseVector(
                    path.getFinalPoint()[0], path.getFinalPoint()[1],
                    Math.toDegrees(path.finalHeading)
            );
            boolean isRunning = this.goToPoseFunction(
                    desiredPose, distanceThreshold, angleThreshold,
                    useStoppingDistance
            );
            if (!isRunning) {
                this.geometricController.resetLookAhead();
            }
            return isRunning;
        }

        double[] position = {state.get(0, 0), state.get(1, 0)};
        SimpleMatrix pose = state.extractMatrix(0, 3, 0, 1);

        Drawing.drawCircle(position, canvas, FOLLOWER_CONSTANTS.positionLookahead, "purple", false);
        Drawing.drawCircle(position, canvas, FOLLOWER_CONSTANTS.headingLookahead, "orange", false);

        if (useStoppingDistance) {
            pose = this.driftedPose;
            Drawing.drawRobot(this.driftedPose, canvas, "blue");
        }

        // TODO: try with drift pose too
        SimpleMatrix desiredPose = this.geometricController.calculate(
                state.extractMatrix(
                        0,
                        3,
                        0,
                        1
                ), path
        );
        SimpleMatrix wheelSpeeds
                = mecanumKinematicModel.inverseKinematics(followController.calculate(
                pose,
                desiredPose
        ));

        double maxScale = (maxSpeed / MECHANICAL_PARAMETERS.wheelRadius)
                / wheelSpeeds.elementMaxAbs();

        wheelSpeeds = wheelSpeeds.scale(maxScale);
        SimpleMatrix wheelAccelerations = new SimpleMatrix(4, 1);
        setWheelSpeedAcceleration(wheelSpeeds, wheelAccelerations);
        double[] desiredPosition = {desiredPose.get(0, 0), desiredPose.get(1, 0)};
        Drawing.drawPoint(desiredPosition, canvas, "green");

        return true;
    }


    /**
     * Stops the Motors of the drivetrain immediately.
     *
     * @return An InstantAction that sets all wheel powers to zero.
     */
    public InstantAction stopMotors() {
        return new InstantAction(() -> setPower(stopMatrix));
    }


    /**
     * Allows for manual control of Robot using controller joystick.
     *
     * @param ly Left stick Y axis (forward/backward)
     * @param lx Left stick X axis (strafe left/right)
     * @param rX Right stick X axis (rotation)
     *
     * @return An Action that applies the joystick values to the drivetrain for manual driving.
     */
    public void manualControl(double lx, double ly, double rX) {
        double x = -lx;
        double y = -ly;
        double rx = -rX;

        SimpleMatrix compensatedTwist = new SimpleMatrix(
                new double[][]{
                        new double[]{MECHANICAL_PARAMETERS.wheelRadius * x},
                        new double[]{MECHANICAL_PARAMETERS.wheelRadius * y},
                        new double[]{
                                (MECHANICAL_PARAMETERS.wheelRadius / (
                                        MECHANICAL_PARAMETERS.longDistToAxles
                                                + MECHANICAL_PARAMETERS.latDistToAxles))
                                        * rx
                        }
                }
        );
        double denominator = Math.max(Math.abs(x) + Math.abs(y) + Math.abs(rx), 1.0);
        setPower(mecanumKinematicModel.inverseKinematics(compensatedTwist).scale(1 / denominator));
    }


    /**
     * Bulk caching is MANUAL, so this has to be called once at the start of every loop,
     * otherwise motor encoder/velocity reads stay stale.
     */
    public void clearBulkCache() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }


    public static class PoseConstants {
        public PIDConstants xPIDConstants = new PIDConstants(1.5, 0, 0);
        public PIDConstants yPIDConstants = new PIDConstants(1.5, 0, 0);
        public PIDConstants headingPIDConstants = new PIDConstants(0.7, 0, 0);
    }

    public static class FollowerConstants {
        public PIDConstants xPIDConstants = new PIDConstants(1.5, 0, 0);
        public PIDConstants yPIDConstants = new PIDConstants(1.5, 0, 0);
        public PIDConstants headingPIDConstants = new PIDConstants( 0.7, 0, 0);
        public double positionLookahead = 10;
        public double headingLookahead = 30.0;
    }

    public static class FFConstantsController {
        public static double kA = 0.0105;
        public static double kV = 0.124;
        public static double kS = 0.05;
        public FFConstants lf = new FFConstants(kA, kV, kS);
        public FFConstants lb = new FFConstants(kA, kV, kS);
        public FFConstants rb = new FFConstants(kA, kV, kS);
        public FFConstants rf = new FFConstants(kA, kV, kS);
    }

    public static class MechanicalParameters {
        public double wheelRadius = 2.16535; // (in)
        public double longDistToAxles = 5.7; // (in) Longitudinal distance from center to axles
        public double latDistToAxles = 5.31496; // (in) Lateral distance from center to axles

        public double gearRatioMotorToWheel = 1.0;
    }

    /**
     * Debugging parameters for the Drivetrain. Can turn telemetry printouts on/off globally.
     */
    public static class DebuggingParameters {
        /**
         * Set to true to enable telemetry printouts, false to disable
         */
        public boolean printTelemetry = false;
    }


    public static class ThresholdParameters {
        public double maxVoltage = 12.5; // (V)
        public double acceptablePowerDifference = 0.0001;

        public double compensationFactor = 0;
        public double compensationFactorTheta = 0.12;
    }
}
