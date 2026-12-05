package org.firstinspires.ftc.teamcode.OpModes.Auton.Utils;

import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain.Geometry.Path;

public class NewPathing {
    public final Path goPark;
    public final Path intakeGarden;
    public final Path shootGarden;
    public final Path intakeFlower;
    public final Path shootFlower;
    public final Path shootFlower2;
    public final Path intakeFlower2P1;
    public final Path intakeFlower2P2;
    public final Path shootFlower2P1;
    public final Path shootFlower2P2;
    public double startX = 64;
    public double startY = -12;
    public double startZ = 180;
    public double[] shoot2 = {-68, -6};
    public NewPathing(){
        double[][] goParkD = {{-60, -12}, {-16, -45}, {-20, -60}};
        this.goPark = new Path(goParkD, 90);

        double[][] intakeGardenD = {{64, -12}, {45, -64}, {66, -68}};
        this.intakeGarden = new Path(intakeGardenD, -0, false, true);

        double[][] shootGardenD = {{64, -64}, {60, -36}, {startX, startY}};
        this.shootGarden = new Path(shootGardenD, 180, true, false);

        double[][] intakeFlowerD = {{64, -12}, {22, -55}, {20, -62}};
        this.intakeFlower = new Path(intakeFlowerD, -90, false, true);

        double[][] intakeFlowerToShoot = {{24, -60}, {-48, -40}};
        this.shootFlower = new Path(intakeFlowerToShoot, 0, false, true);

        double[][] intakeFlowerToShoot2 = {{-48, -40}, {-55, -6}, shoot2};
        this.shootFlower2 = new Path(intakeFlowerToShoot2, 0, false, true);

        double[][] intakeFlowerD2P1 = {shoot2, {-45, -24}};
        double[][] intakeFlowerD2P2 = {{-45, -24}, {-65, -24}};
        this.intakeFlower2P1 = new Path(intakeFlowerD2P1, 180, false, false);
        this.intakeFlower2P2 = new Path(intakeFlowerD2P2, 180, false, false);

        double[][] shootFlowerD2P1 = {{-63, -24},{-45, -24}};
        double[][] shootFlowerD2P2 = {{-45, -24}, shoot2};
        this.shootFlower2P1 = new Path(shootFlowerD2P1, 0, false, true);
        this.shootFlower2P2 = new Path(shootFlowerD2P2,0 , false, true);



    }


}
