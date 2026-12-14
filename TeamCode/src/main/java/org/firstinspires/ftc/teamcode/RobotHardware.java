
package org.firstinspires.ftc.teamcode;


import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// TURRET DRAFT ONLY: these imports stay disabled until the draft is ready to enable.
// import com.qualcomm.hardware.limelightvision.LLResult;
// import com.qualcomm.robotcore.util.Range;

public class RobotHardware {
   // public Limelight3A limelight;
    public DcMotorEx shooterMotor;
   // public DcMotor shooterIntakeMotor;

    public OpMode myOpMode;

    public double power = 200 ;
   private DcMotorEx intakeMotor;
    private DcMotor transferIn = null;
    private DcMotor transferUp = null;
    private Timer shooterTimer;
    private boolean isShooterStarted = false;

// TURRET DRAFT ONLY: uses the Limelight mounted on the rotating turret.
// private DcMotorEx turretMotor;
//
// Starting values for a slow scan and gentle correction; tune on the robot.
// private static final double TURRET_SCAN_POWER = 0.15;
// private static final double TURRET_MAX_AIM_POWER = 0.30;
// private static final double TURRET_KP = 0.025; // motor power per degree of Limelight tx
// private static final double TURRET_TX_TOLERANCE = 1.0; // degrees


    // ---- INITS ----



    public RobotHardware(OpMode opmode) {
        myOpMode = opmode;
        init();
    }

    private void init() {
        initMotors();
        //initLimelight();
        myOpMode.telemetry.addData(">", "Hardware Initialized");
        myOpMode.telemetry.update();
        shooterTimer = new Timer();
    }



    // ---------------- MOTORS ----------------
    private void initMotors() {
        intakeMotor   = myOpMode.hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        shooterMotor = myOpMode.hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        transferIn = myOpMode.hardwareMap.get(DcMotor.class, "transferIn");
        transferIn.setDirection(DcMotorSimple.Direction.FORWARD);
        transferUp = myOpMode.hardwareMap.get(DcMotor.class, "transferUp");
        transferUp.setDirection(DcMotor.Direction.FORWARD);

// TURRET DRAFT ONLY: add this after the turret motor is added to the robot configuration.
// turretMotor = myOpMode.hardwareMap.get(DcMotorEx.class, "turretMotor");
// turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
// Check the motor direction safely before using automatic aiming.

        // shooterIntakeMotor = myOpMode.hardwareMap.get(DcMotor.class, "shooterIntakeMotor");
       // shooterIntakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

    }

    public void transferUpOn(){
        transferUp.setPower(1);
    }

    public void transferUpOff(){
        transferUp.setPower(0);
    }

    public void intakeOn() {
        intakeMotor.setVelocity(200, AngleUnit.DEGREES);
        transferIn.setPower(1);
    }
    public void intakeOff() {
        intakeMotor.setPower(0);
        transferIn.setPower(0);
    }
    public void outtakeOn(){
        intakeMotor.setPower(-0.3);
        transferIn.setPower(-0.5);
        transferUp.setPower(-1);

    }
    public void shooterON(){shooterMotor.setVelocity(1700);}
    public void shooterOFF(){shooterMotor.setVelocity(0);}

    // Shooter motor Tuner
    public void reportShooterPIDF() {
        PIDFCoefficients pidf = shooterMotor.getPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

    }


    // ---------------- LIMELIGHT ----------------
/*    private void initLimelight() {
        limelight = myOpMode.hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
    }

    public LLResult getLimelightResult(){
        LLResult llResult = limelight.getLatestResult();
        return llResult;

    } */




    // ---------------- Timers ----------------

    public boolean shootUntilComplete() {
        boolean isComplete;
        boolean isShootTime;
        shooterON();
        if(!isShooterStarted){
            shooterTimer.reset();
            isShooterStarted = true;
        }
        isShootTime = shooterTimer.milliseconds() > 1500;
        isComplete = shooterTimer.milliseconds() > 4000;

        if (isShootTime){
            transferUpOn();
        }
        if(isComplete){
            shooterOFF();
            isShooterStarted = false;
        }
        return isComplete;

    }



    // ---------------- SHOOTER ----------------

    // ---------------- Turret ------------------

// TURRET DRAFT ONLY: call once each OpMode loop with the latest AprilTag result.
// public void updateTurretAim(LLResult result) {
//     if (result == null || !result.isValid()) {
//         // No tag is visible: keep rotating slowly until the turret camera finds one.
//         turretMotor.setPower(TURRET_SCAN_POWER);
//         return;
//     }
//
//     // tx is the tag's left/right angle from the Limelight crosshair, in degrees.
//     double tx = result.getTx();
//
//     if (Math.abs(tx) <= TURRET_TX_TOLERANCE) {
//         turretMotor.setPower(0);
//         return;
//     }
//
//     // The minus sign may need to be flipped after checking which way the motor turns.
//     double correction = Range.clip(
//             -TURRET_KP * tx,
//             -TURRET_MAX_AIM_POWER,
//             TURRET_MAX_AIM_POWER
//     );
//     turretMotor.setPower(correction);
// }
//
// public void stopTurret() {
//     turretMotor.setPower(0);
// }

}


