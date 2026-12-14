package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.teamPedroPathing.Constants;
import org.firstinspires.ftc.teamcode.teamPedroPathing.TeamPoses;
import org.lhssa.ftc.teamcode.pedroPathing.PedroPather;
import org.lhssa.ftc.teamcode.pedroPathing.PedroTeleopData;

// TURRET DRAFT ONLY: uncomment with the teleop Limelight setup below.
// import org.lhssa.ftc.teamcode.pedroPathing.AllianceColor;

import com.pedropathing.paths.Path;

import com.pedropathing.api.Paths;

@TeleOp
public class BiobuzzTeleOp extends OpMode {
    private RobotHardware robotHardware;
    private boolean shooterState = false;
    private Follower follower;
    private PedroPather pedroPather;
    private Timer timer;
    private final double TICKS_PER_REV = 28.0;

// TURRET DRAFT ONLY
// private LimeLightHardware turretLimelight;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        robotHardware = new RobotHardware(this);

// TURRET DRAFT ONLY: requested Limelight pipelines are RED = 1 and BLUE = 2.
// int turretPipeline = PedroTeleopData.allianceColor == AllianceColor.RED ? 1 : 2;
// turretLimelight = new LimeLightHardware(this, turretPipeline);
        timer = new Timer();
        pedroPather = new PedroPather(TeamPoses.canonicalColor, PedroTeleopData.allianceColor,
                PedroPather::FlipRoutineAlliancesOnOppositeSides);
    }

    @Override
    public void loop() {
        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.right_stick_x,
                -gamepad1.left_stick_x
        );
        follower.update();

// TURRET DRAFT ONLY: use the turret-mounted Limelight to keep the hive tag centered.
// robotHardware.updateTurretAim(turretLimelight.getLimelightResult());

        if (gamepad1.yWasPressed()) {
            shooterState = !shooterState;
            if (shooterState) {
                timer.reset();
            }
        }

        if (shooterState) {
            robotHardware.shooterON();
        } else {
            robotHardware.shooterOFF();
        }


        // Priority order: Outtake (B) / Intake (A) / Auto-Transfer (Y/Shooter) / Off // Probably Outdated
        if (gamepad1.b) {
            robotHardware.outtakeOn();
        } else if (gamepad1.a) {
            robotHardware.intakeOn();
        /*} else if (shooterState && timer.seconds() >= 3.5) {
            robotHardware.transferUpOn();
            timer.reset();
        }else if (timer.seconds() >= 1.5) {
            robotHardware.intakeOff();
            robotHardware.transferUpOff();
        */}
        if (gamepad1.dpadUpWasPressed()){
            toggleFollowPath(fromHeretoShoot());
        } else if(gamepad1.dpadDownWasPressed()){
            toggleFollowPath(fromHeretoPark());
        }else {
        robotHardware.intakeOff();
        }
        if (gamepad1.x){
            robotHardware.transferUpOn();
        } else {
            robotHardware.transferUpOff();
        }
            double currentTicksPerSec = robotHardware.shooterMotor.getVelocity();
            double currentRpm = (currentTicksPerSec / TICKS_PER_REV) * 60.0;
            telemetry.addData("Intake Velocity", robotHardware.power);
            telemetry.addData("Controls", "A = Intake | B = Reverse | Y = Toggle Shooter | X = Toggle TransferUp Motor");
            telemetry.addData("Target Velocity (ticks/s)", currentTicksPerSec);
            telemetry.addData("Calculated Speed (RPM)", "%.1f RPM", currentRpm);
            telemetry.update();
        }
        private void toggleFollowPath(Path path){
            if(!follower.isBusy()){
                follower.follow(path);
            }else {
                follower.hold(follower.pose());
            }
        }
        private Path fromHeretoShoot() {
            Pose startPose = follower.pose();
            Pose endPose = pedroPather.normalizePose(TeamPoses.startHiveUpPose);
            return Paths.line(startPose, endPose).linear(startPose, endPose);
    }
// TURRET DRAFT ONLY: stop the turret when TeleOp ends.
// @Override
// public void stop() {
//     if (robotHardware != null) {
//         robotHardware.stopTurret();
//     }
// }
    private Path fromHeretoPark(){
        return Paths.line(follower.pose(),pedroPather.normalizePose(TeamPoses.parkPose));

    }
    }
