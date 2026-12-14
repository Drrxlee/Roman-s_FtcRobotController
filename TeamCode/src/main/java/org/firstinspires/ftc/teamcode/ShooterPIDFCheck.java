package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.teamPedroPathing.Constants;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

@TeleOp(name = "Shooter PIDF Check", group = "test")
public class ShooterPIDFCheck extends OpMode {
    private DcMotorEx shooterMotor;
    private Follower follower;
    private boolean shooterOn = false;
    private String saveStatus = "Press A to save a CSV row";

    private final File logFile =
            new File(AppUtil.ROBOT_DATA_DIR, "shooter_pidf_log.csv");

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addLine("Y: toggle shooter | A: save readings");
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

        shooterMotor.setVelocity(shooterOn ? 1700 : 0);

        PIDFCoefficients pidf = shooterMotor.getPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
        double velocity = shooterMotor.getVelocity();

        if (gamepad1.aWasPressed()) {
            saveReadings(pidf, velocity);
        }

        telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
        telemetry.addData("Target (ticks/s)", shooterOn ? 1700 : 0);
        telemetry.addData("Measured velocity (ticks/s)", velocity);
        telemetry.addLine("-------------------------------");
        telemetry.addData("P", pidf.p);  // speeds up or slows down the flywheel based on current RPM error
        telemetry.addData("I", pidf.i); // corrects steady-state RPM droop over time
        telemetry.addData("D", pidf.d); // dampens overshoot based on how fast RPM error is changing
        telemetry.addData("F", pidf.f); // Feedforward gain: scales directly with target velocity to hold flywheel speed
        telemetry.addData("CSV", saveStatus);
        telemetry.update();
    }

    private void saveReadings(PIDFCoefficients pidf, double velocity) {
        boolean needsHeader = !logFile.exists() || logFile.length() == 0;

        try {
            File parent = logFile.getParentFile();
            if (parent != null && !parent.exists() && !parent.mkdirs()) {
                saveStatus = "Could not create log folder";
                return;
            }

            try (BufferedWriter writer =
                         new BufferedWriter(new FileWriter(logFile, true))) {
                if (needsHeader) {
                    writer.write(
                            "timeMillis,shooterOn,targetTicksPerSecond," +
                                    "measuredTicksPerSecond,P,I,D,F"
                    );
                    writer.newLine();
                }

                writer.write(
                        System.currentTimeMillis() + "," +
                                shooterOn + "," +
                                (shooterOn ? 1700 : 0) + "," +
                                velocity + "," +
                                pidf.p + "," +
                                pidf.i + "," +
                                pidf.d + "," +
                                pidf.f
                );
                writer.newLine();
            }

            saveStatus = "Saved: " + logFile.getAbsolutePath();
        } catch (IOException e) {
            saveStatus = "Save failed: " + e.getMessage();
        }
    }
}

/*
1. Stop the OpMode and connect the Control Hub to your computer with a USB-C data cable.
2. Open the Control Hub’s internal storage in a file browser that supports Android file transfer.
3. Open FIRST → robotData and copy shooter_pidf_log.csv.
*/