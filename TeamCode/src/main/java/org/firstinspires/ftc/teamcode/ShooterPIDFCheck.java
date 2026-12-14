package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.teamPedroPathing.Constants;
import org.lhssa.ftc.teamcode.pedroPathing.AllianceColor;
import org.lhssa.ftc.teamcode.pedroPathing.PedroTeleopData;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

@TeleOp(name = "Shooter PIDF Check", group = "Test")
public class ShooterPIDFCheck extends OpMode {
    private static final double CAMERA_HEIGHT_IN = 15.7;
    private static final double TARGET_POINT_HEIGHT_IN = 37.2;
    private static final double CAMERA_MOUNT_ANGLE_DEG = 35.0;

    // Distance calibration points, nearest to farthest.
    // The 32-inch speed is a starting test value.
    private static final double[] CALIBRATION_DISTANCE_IN = {20.0, 32.0};
    private static final double[] CALIBRATION_VELOCITY_TPS = {1600.0, 1700.0};

    // Matches the active pipeline mapping in BiobuzzAutonomous.
    private static final int BLUE_PIPELINE = 1;
    private static final int RED_PIPELINE = 2;

    private DcMotorEx shooterMotor;
    private DcMotorEx intakeMotor;
    private DcMotor transferIn;
    private DcMotor transferUp;
    private Limelight3A limelight;
    private Follower follower;

    private AllianceColor allianceColor = AllianceColor.RED;
    private int selectedPipeline = RED_PIPELINE;

    private boolean shooterOn = false;
    private boolean leftBumperWasDown = false;
    private double shooterTargetTicksPerSec = CALIBRATION_VELOCITY_TPS[0];
    private String saveStatus = "Log not created yet";

    private File logFile;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        transferIn = hardwareMap.get(DcMotor.class, "transferIn");
        transferIn.setDirection(DcMotorSimple.Direction.FORWARD);

        transferUp = hardwareMap.get(DcMotor.class, "transferUp");
        transferUp.setDirection(DcMotorSimple.Direction.FORWARD);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // Use the alliance selected in autonomous; default to red if unset.
        if (PedroTeleopData.allianceColor != null) {
            allianceColor = PedroTeleopData.allianceColor;
        }

        selectedPipeline =
                allianceColor == AllianceColor.BLUE
                        ? BLUE_PIPELINE
                        : RED_PIPELINE;

        limelight.pipelineSwitch(selectedPipeline);
        limelight.start();

        // Create a new timestamped log for this OpMode run.
        logFile = new File(
                AppUtil.ROBOT_DATA_DIR,
                "shooter_pidf_log_" + System.currentTimeMillis() + ".csv"
        );
        createNewLog();

        telemetry.addLine("Left stick: move | Right stick: turn");
        telemetry.addLine("Y: shooter | A: intake | B: outtake | X: transfer up");
        telemetry.addLine("Tap LEFT BUMPER once to save a CSV sample");
        telemetry.addLine("Hold RIGHT BUMPER while saving to mark shot successful");
        telemetry.addData("Alliance", allianceColor);
        telemetry.addData("Limelight pipeline", selectedPipeline);
        telemetry.addData("CSV file", logFile.getAbsolutePath());
        telemetry.addData("CSV status", saveStatus);
        telemetry.update();
    }

    @Override
    public void loop() {
        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.right_stick_x,
                -gamepad1.left_stick_x
        );
        follower.update();

        if (gamepad1.yWasPressed()) {
            shooterOn = !shooterOn;
        }

        // B = outtake; A = intake. Outtake takes priority.
        if (gamepad1.b) {
            intakeMotor.setPower(-0.3);
            transferIn.setPower(-0.5);
        } else if (gamepad1.a) {
            intakeMotor.setVelocity(200, AngleUnit.DEGREES);
            transferIn.setPower(1);
        } else {
            intakeMotor.setPower(0);
            transferIn.setPower(0);
        }

        // B = reverse transfer; X = transfer upward.
        if (gamepad1.b) {
            transferUp.setPower(-1);
        } else if (gamepad1.x) {
            transferUp.setPower(1);
        } else {
            transferUp.setPower(0);
        }

        LLResult result = limelight.getLatestResult();
        boolean targetVisible = result != null && result.isValid();

        double tx = Double.NaN;
        double ty = Double.NaN;
        double ta = Double.NaN;
        double distanceInches = Double.NaN;

        if (targetVisible) {
            tx = result.getTx();
            ty = result.getTy();
            ta = result.getTa();
            distanceInches = estimateDistanceInches(ty);

            if (Double.isFinite(distanceInches)) {
                shooterTargetTicksPerSec =
                        shooterVelocityForDistance(distanceInches);
            }
        }

        // Use the distance-selected speed while the shooter is toggled on.
        shooterMotor.setVelocity(
                shooterOn ? shooterTargetTicksPerSec : 0
        );

        PIDFCoefficients pidf = shooterMotor.getPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
        double velocity = shooterMotor.getVelocity();

        // Save once per left bumper press.
        boolean leftBumperDown = gamepad1.left_bumper;
        if (leftBumperDown && !leftBumperWasDown) {
            saveReadings(
                    targetVisible, tx, ty, ta, distanceInches,
                    pidf, velocity, gamepad1.right_bumper
            );
        }
        leftBumperWasDown = leftBumperDown;

        telemetry.addData("Alliance", allianceColor);
        telemetry.addData("Limelight pipeline", selectedPipeline);
        telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
        telemetry.addData(
                "Target velocity (ticks/s)",
                shooterOn ? shooterTargetTicksPerSec : 0
        );
        telemetry.addData("Measured velocity (ticks/s)", velocity);
        telemetry.addLine("-------------------------------");
        telemetry.addData("P", pidf.p);
        telemetry.addData("I", pidf.i);
        telemetry.addData("D", pidf.d);
        telemetry.addData("F", pidf.f);
        telemetry.addLine("-------------------------------");

        if (targetVisible) {
            telemetry.addData("Limelight", "Target found");
            telemetry.addData("tx (degrees)", tx);
            telemetry.addData("ty (degrees)", ty);
            telemetry.addData("ta (percent)", ta);

            if (Double.isFinite(distanceInches)) {
                telemetry.addData("Estimated distance (in)", distanceInches);
            } else {
                telemetry.addData("Estimated distance", "Check height settings");
            }
        } else {
            telemetry.addData("Limelight", "No valid target");
        }

        telemetry.addLine("CSV: tap LEFT BUMPER once to save a sample");
        telemetry.addLine("Hold RIGHT BUMPER during save if the shot succeeded");
        telemetry.addData("CSV file", logFile.getAbsolutePath());
        telemetry.addData("Last save", saveStatus);
        telemetry.update();
    }

    private double shooterVelocityForDistance(double distanceInches) {
        if (distanceInches <= CALIBRATION_DISTANCE_IN[0]) {
            return CALIBRATION_VELOCITY_TPS[0];
        }

        for (int i = 1; i < CALIBRATION_DISTANCE_IN.length; i++) {
            if (distanceInches <= CALIBRATION_DISTANCE_IN[i]) {
                double fraction =
                        (distanceInches - CALIBRATION_DISTANCE_IN[i - 1])
                                / (CALIBRATION_DISTANCE_IN[i]
                                - CALIBRATION_DISTANCE_IN[i - 1]);

                return CALIBRATION_VELOCITY_TPS[i - 1]
                        + fraction * (CALIBRATION_VELOCITY_TPS[i]
                        - CALIBRATION_VELOCITY_TPS[i - 1]);
            }
        }

        return CALIBRATION_VELOCITY_TPS[
                CALIBRATION_VELOCITY_TPS.length - 1
                ];
    }

    private void createNewLog() {
        File parent = logFile.getParentFile();

        try {
            if (parent != null && !parent.exists() && !parent.mkdirs()) {
                saveStatus = "Could not create log folder";
                return;
            }

            try (BufferedWriter writer =
                         new BufferedWriter(new FileWriter(logFile, false))) {
                writer.write(
                        "timeMillis,alliance,pipeline,targetVisible," +
                                "txDegrees,tyDegrees,targetAreaPercent,distanceInches," +
                                "shooterOn,targetTicksPerSecond," +
                                "measuredTicksPerSecond,P,I,D,F,shotSucceeded"
                );
                writer.newLine();
            }

            saveStatus = "New log ready: " + logFile.getName();
        } catch (IOException e) {
            saveStatus = "Log creation failed: " + e.getMessage();
        }
    }

    private double estimateDistanceInches(double tyDegrees) {
        if (CAMERA_HEIGHT_IN <= 0
                || TARGET_POINT_HEIGHT_IN <= CAMERA_HEIGHT_IN) {
            return Double.NaN;
        }

        double angleToTargetDegrees = CAMERA_MOUNT_ANGLE_DEG + tyDegrees;
        double tangent = Math.tan(Math.toRadians(angleToTargetDegrees));

        if (tangent <= 0) {
            return Double.NaN;
        }

        double distance =
                (TARGET_POINT_HEIGHT_IN - CAMERA_HEIGHT_IN) / tangent;

        return distance > 0 && Double.isFinite(distance)
                ? distance
                : Double.NaN;
    }

    private void saveReadings(
            boolean targetVisible,
            double tx,
            double ty,
            double ta,
            double distanceInches,
            PIDFCoefficients pidf,
            double velocity,
            boolean shotSucceeded
    ) {
        try (BufferedWriter writer =
                     new BufferedWriter(new FileWriter(logFile, true))) {
            writer.write(
                    System.currentTimeMillis() + "," +
                            allianceColor + "," +
                            selectedPipeline + "," +
                            targetVisible + "," +
                            tx + "," +
                            ty + "," +
                            ta + "," +
                            distanceInches + "," +
                            shooterOn + "," +
                            (shooterOn ? shooterTargetTicksPerSec : 0) + "," +
                            velocity + "," +
                            pidf.p + "," +
                            pidf.i + "," +
                            pidf.d + "," +
                            pidf.f + "," +
                            shotSucceeded
            );
            writer.newLine();

            saveStatus = "Saved sample to " + logFile.getName();
        } catch (IOException e) {
            saveStatus = "Save failed: " + e.getMessage();
        }
    }
}
