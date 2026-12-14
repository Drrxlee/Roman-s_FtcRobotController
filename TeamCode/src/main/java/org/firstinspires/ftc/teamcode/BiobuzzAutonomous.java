package org.firstinspires.ftc.teamcode;




import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.teamPedroPathing.Constants;
import org.firstinspires.ftc.teamcode.teamPedroPathing.TeamPoses;
import org.lhssa.ftc.teamcode.pedroPathing.AllianceColor;
import org.lhssa.ftc.teamcode.pedroPathing.HeadingInterpolationType;
import org.lhssa.ftc.teamcode.pedroPathing.PedroMotion;
import org.lhssa.ftc.teamcode.pedroPathing.PedroPathData;
import org.lhssa.ftc.teamcode.pedroPathing.PedroPathTelemetry;
import org.lhssa.ftc.teamcode.pedroPathing.PedroPather;
import org.lhssa.ftc.teamcode.pedroPathing.PedroTeleopData;


@Autonomous
public class BiobuzzAutonomous extends OpMode{

    private StartingSide startingSide = StartingSide.HIVEUP;
    private AllianceColor allianceColor = AllianceColor.RED;

    private RobotHardware robotHardware;
    private PedroPather pedroPather;
    private PedroMotion pedroMotion;
    private Follower follower;
    private LimeLightHardware limeLightHardware;
    private PedroPathTelemetry pedroPathTelemetry;


    private Timer parkTimer;
    private Actions actions;


    @Override
    public void init() {
        robotHardware = new RobotHardware(this);
        follower = Constants.create(hardwareMap);
        pedroMotion = new PedroMotion(follower);
        parkTimer = new Timer();
    }

    @Override
    public void init_loop() {
        menu();
    }

    public void start() {
        pedroPathTelemetry = new PedroPathTelemetry(telemetry, follower, allianceColor);
        pedroPather = new PedroPather(TeamPoses.canonicalColor,allianceColor, PedroPather::FlipRoutineAlliancesOnOppositeSides);
        limeLightHardware = new LimeLightHardware(this, allianceColor == AllianceColor.BLUE ? 1 : 2);

// TURRET DRAFT ONLY: the active line above currently maps BLUE=1, RED=2.
// Replace it with this line when enabling the requested RED=1, BLUE=2 mapping:
// limeLightHardware = new LimeLightHardware(this, allianceColor == AllianceColor.RED ? 1 : 2);
        actions = startingSide == StartingSide.HIVEDOWN ? new HiveDownActions(robotHardware, pedroMotion, pedroPather, limeLightHardware)
                : new HiveUpAction(robotHardware, pedroMotion, pedroPather, limeLightHardware);

        parkTimer.reset();
        Pose startPose = pedroPather.normalizePose(actions.getStartPose());
        follower.setPose(startPose);
    }

    @Override
    public void loop() {
        limeLightHardware.getLimelightResult();

// TURRET DRAFT ONLY: replace the discarded result read above with these two lines.
// LLResult turretResult = limeLightHardware.getLimelightResult();
// robotHardware.updateTurretAim(turretResult);
        follower.update();
        pedroPathTelemetry.pathTelemetry(actions.GetMessage());
        if(timeToPark()){
            pedroMotion.goPath(pedroPather.pathBetween(follower.pose(), TeamPoses.parkPose, HeadingInterpolationType.LINEAR));
            if(pedroMotion.isPathComplete()){
                requestOpModeStop();
            }
        }
        actions.update();
        if(actions.isComplete()){
            requestOpModeStop();
        }
    }

    public void stop() {
// TURRET DRAFT ONLY: stop the turret when Autonomous ends.
// robotHardware.stopTurret();
        PedroTeleopData.startingPose = follower.pose();
        PedroTeleopData.allianceColor = allianceColor;
    }

    private void menu() {
        telemetry.addData("what alliance?", "UpDpad to toggle alliance");
        telemetry.addData("this is the currently selected alliance", allianceColor.toString());
        telemetry.addData("what side are you on", "DownDpad to toggle Side");
        telemetry.addData("this is the currently selected side ", startingSide.toString());

        telemetry.update();

        allianceColor = AllianceColor.INSTANCE.toggleColor(gamepad1.dpadUpWasPressed(), allianceColor);
        startingSide = StartingSide.INSTANCE.toggleSide(gamepad1.dpadDownWasPressed(), startingSide);
    }


    private boolean timeToPark(){
        boolean isTime;
        isTime = parkTimer.seconds() > 25;
        return isTime;
    }
}