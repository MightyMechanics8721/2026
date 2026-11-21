package org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Models;

public class MecanumStoppingPrediction {

    private final double massKg;
    private final double lengthMeters;
    private final double widthMeters;
    private final double wheelRadiusDist; // bot center to wheel center m

    // Tunable FTC foam tile & motor BRAKE mode constants
    // Start with these defaults and tune on your field
    public double muForward = 0.45;       // Friction coeff driving forward/back (Y)
    public double muStrafe  = 0.32;       // Friction coeff strafing left/right (X)
    public double muTurn    = 0.40;       // Rotational friction coeff (Theta)

    public double brakeDampingLinear = 22.0; // Motor back-EMF braking drag (N*s/m)
    public double brakeDampingTurn   = 2.5;  // Motor rotational braking drag (N*m*s/rad)

    private final double G = 9.81;

    /**
     * @param weightLbs Robot weight in pounds
     * @param lengthInches Robot chassis length in inches
     * @param widthInches Robot chassis width in inches
     */
    public MecanumStoppingPrediction(double weightLbs, double lengthInches, double widthInches) {
        this.massKg = weightLbs * 0.453592;
        this.lengthMeters = lengthInches * 0.0254;
        this.widthMeters = widthInches * 0.0254;
        this.wheelRadiusDist = Math.hypot(lengthMeters / 2.0, widthMeters / 2.0);
    }

    /**
     * Calculates robot-relative stopping distances [deltaX, deltaY, deltaTheta]
     *
     * @param vx     Current strafe velocity (m/s, +right)
     * @param vy     Current forward velocity (m/s, +forward)
     * @param omega  Current angular velocity (rad/s, +CCW)
     * @return double array: [deltaX (m), deltaY (m), deltaTheta (rad)]
     */
    public double[] predictRobotFrameStop(double vx, double vy, double omega) {
        double dx = calcLinearStop(vx, muStrafe, brakeDampingLinear);
        double dy = calcLinearStop(vy, muForward, brakeDampingLinear);
        double dTheta = calcAngularStop(omega);

        return new double[]{dx, dy, dTheta};
    }

    /**
     * Calculates final predicted field pose [finalX, finalY, finalHeading]
     *
     * @param currentX       Current field X (m)
     * @param currentY       Current field Y (m)
     * @param currentHeading Current heading in radians
     * @param vx             Robot-relative strafe velocity (m/s)
     * @param vy             Robot-relative forward velocity (m/s)
     * @param omega          Angular velocity (rad/s)
     * @return double array: [finalX (m), finalY (m), finalHeading (rad)]
     */
    public double[] predictFieldStopPose(
            double currentX, double currentY, double currentHeading,
            double vx, double vy, double omega) {

        double[] robotStop = predictRobotFrameStop(vx, vy, omega);
        double dxRobot = robotStop[0];
        double dyRobot = robotStop[1];
        double dTheta  = robotStop[2];

        // Use average heading during the slide for better accuracy if turning while stopping
        double avgHeading = currentHeading + (dTheta / 2.0);

        // Rotate robot-relative deltas into field coordinates
        double dxField = dxRobot * Math.cos(avgHeading) - dyRobot * Math.sin(avgHeading);
        double dyField = dxRobot * Math.sin(avgHeading) + dyRobot * Math.cos(avgHeading);

        return new double[]{
                currentX + dxField,
                currentY + dyField,
                currentHeading + dTheta
        };
    }

    private double calcLinearStop(double v0, double mu, double damping) {
        double speed = Math.abs(v0);
        if (speed < 1e-4) return 0.0;

        double numerator = massKg * speed * speed;
        double denominator = 2.0 * (mu * massKg * G + damping * speed);
        return Math.copySign(numerator / denominator, v0);
    }

    private double calcAngularStop(double omega0) {
        double angSpeed = Math.abs(omega0);
        if (angSpeed < 1e-4) return 0.0;

        // Approximate moment of inertia for rectangular chassis: I = (1/6) * m * (L^2 + W^2)
        double momentOfInertia = (1.0 / 6.0) * massKg *
                (lengthMeters * lengthMeters + widthMeters * widthMeters);

        double numerator = momentOfInertia * angSpeed * angSpeed;
        double denominator = 2.0 * (muTurn * massKg * G * wheelRadiusDist + brakeDampingTurn * angSpeed);
        return Math.copySign(numerator / denominator, omega0);
    }
}
