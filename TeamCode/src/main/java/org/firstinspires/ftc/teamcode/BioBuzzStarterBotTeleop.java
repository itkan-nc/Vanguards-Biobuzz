
/*
 * MIT License
 * Copyright (c) [2026] [Base 10 Assets, LLC]
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "BioBuzz StarterBot Teleop", group = "StarterBot")

public class BioBuzzStarterBotTeleop extends OpMode {

    // =========================
    // HARDWARE
    // =========================

    private DcMotor leftFront = null;
    private DcMotor rightFront = null;
    private DcMotor leftRear = null;
    private DcMotor rightRear = null;

    private DcMotorEx launcher = null;
    private DcMotor intake = null;

    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;


    // =========================
    // SETTINGS
    // =========================

    public final int LAUNCHER_TARGET_VELOCITY = 1220;
    public final int LAUNCHER_MIN_VELOCITY = 1200;

    private static final double DEADZONE = 0.05;
    private static final double STRAFE_CORRECTION = 1.0;
    private static final double LAUNCHER_SPIN_UP_DELAY = 1.0;

    private double launcherStartTime = 0;
    private boolean launcherWasRunning = false;

    double leftPower = 0;
    double rightPower = 0;
    double intakePower = 0;


    // =========================
    // INIT
    // =========================

    @Override
    public void init() {

        // Map drivetrain motors
        leftFront = hardwareMap.get(DcMotor.class, "left_front");
        rightFront = hardwareMap.get(DcMotor.class, "right_front");
        leftRear = hardwareMap.get(DcMotor.class, "left_rear");
        rightRear = hardwareMap.get(DcMotor.class, "right_rear");

        // Map other motors
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");

        // Map servos
        windmillServo = hardwareMap.get(CRServo.class, "windmill");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");


        // Motor directions
        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftRear.setDirection(DcMotorSimple.Direction.FORWARD);

        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightRear.setDirection(DcMotorSimple.Direction.REVERSE);


        // Brake settings
        leftFront.setZeroPowerBehavior(BRAKE);
        leftRear.setZeroPowerBehavior(BRAKE);
        rightFront.setZeroPowerBehavior(BRAKE);
        rightRear.setZeroPowerBehavior(BRAKE);

        intake.setZeroPowerBehavior(BRAKE);


        // Launcher setup
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5)
        );


        // Initialize servos
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }


    // =========================
    // INIT LOOP
    // =========================

    @Override
    public void init_loop() {
    }


    // =========================
    // START
    // =========================

    @Override
    public void start() {
    }


    // =========================
    // MAIN LOOP
    // =========================

    @Override
    public void loop() {

        // =========================
        // MECANUM DRIVE
        // =========================

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x * STRAFE_CORRECTION;
        double rx = gamepad1.right_stick_x;

        // Deadzone
        if (Math.abs(y) < DEADZONE) y = 0;
        if (Math.abs(x) < DEADZONE) x = 0;
        if (Math.abs(rx) < DEADZONE) rx = 0;

        // Calculate motor powers
        double denominator = Math.max(
                Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0
        );

        double lf = (y + x + rx) / denominator;
        double lr = (y - x + rx) / denominator;
        double rf = (y - x - rx) / denominator;
        double rr = (y + x - rx) / denominator;

        // Apply power
        leftFront.setPower(lf);
        leftRear.setPower(lr);
        rightFront.setPower(rf);
        rightRear.setPower(rr);

        leftPower = (lf + lr) / 2.0;
        rightPower = (rf + rr) / 2.0;


        // =========================
        // INTAKE
        // =========================

        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        intake.setPower(intakePower);

        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);


        // =========================
        // LAUNCHER
        // =========================

        launch();


        // =========================
        // TELEMETRY
        // =========================

        telemetry.addData("Status", "Running");

        telemetry.addData("Left Power", "%.2f", leftPower);
        telemetry.addData("Right Power", "%.2f", rightPower);

        telemetry.addData("Intake Power", "%.2f", intakePower);

        telemetry.addData(
                "Launcher Velocity",
                "%.0f",
                launcher.getVelocity()
        );

        telemetry.update();
    }


    // =========================
    // LAUNCHER METHOD
    // =========================

    void launch() {

        boolean launcherRunning = gamepad1.right_bumper;

        // Run launcher
        if (launcherRunning) {

            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

            if (!launcherWasRunning) {
                launcherStartTime = getRuntime();
                launcherWasRunning = true;
            }

            double elapsedTime = getRuntime() - launcherStartTime;

            if (elapsedTime >= LAUNCHER_SPIN_UP_DELAY
                    && launcher.getVelocity() >= LAUNCHER_MIN_VELOCITY) {

                windmillServo.setPower(1);

            } else {

                windmillServo.setPower(0);
            }

        }

        // Reverse launcher
        else if (gamepad1.left_bumper) {

            launcher.setVelocity(-LAUNCHER_TARGET_VELOCITY);
            windmillServo.setPower(-1);

            launcherWasRunning = false;
        }

        // Stop launcher
        else {

            launcher.setVelocity(0);
            windmillServo.setPower(0);

            launcherWasRunning = false;
        }
    }


    // =========================
    // STOP
    // =========================

    @Override
    public void stop() {

        leftFront.setPower(0);
        leftRear.setPower(0);

        rightFront.setPower(0);
        rightRear.setPower(0);

        intake.setPower(0);
        launcher.setVelocity(0);

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);
    }
}
