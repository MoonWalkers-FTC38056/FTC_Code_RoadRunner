package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Config
public class BiobuzzHardware {

    // Global FTC Dashboard Tunable Constants (Shared across Auto & TeleOp)
    public static double FLYWHEEL_P = 12.0;
    public static double FLYWHEEL_I = 0.0;
    public static double FLYWHEEL_D = 0.0;
    public static double FLYWHEEL_F = 11.8;

    public static double GARDEN_SHOT_TPS = 2350.0;
    public static double FLOWER_SHOT_TPS = 2475.0;
    public static double FLYWHEEL_TOLERANCE_TPS = 120.0;

    // Hardware Devices
    public final DcMotor intake;
    public final DcMotorEx launcher;
    public final CRServo leftIntakeServo;
    public final CRServo rightIntakeServo;
    public final CRServo windmill;

    // Optional TeleOp-only drive references (null when Road Runner TankDrive owns the drive motors)
    public DcMotor leftDrive = null;
    public DcMotor rightDrive = null;

    /**
     * Constructor for Scoring & Intake Mechanisms (Used by BOTH Auto and TeleOp).
     * Road Runner TankDrive initializes left_drive and right_drive separately in Auto.
     */
    public BiobuzzHardware(HardwareMap hardwareMap, boolean initTankDriveMotors) {
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        windmill = hardwareMap.get(CRServo.class, "windmill");

        // Configure Intake & Corner Gecko Servos
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        // Configure 1:1 Flywheel Shooter with Custom Velocity PIDF
        configureFlywheelPid();

        // Initialize raw Tank Drive motors only for TeleOp
        /*if (initTankDriveMotors) {
            leftDrive = hardwareMap.get(DcMotor.class, "left_drive");
            rightDrive = hardwareMap.get(DcMotor.class, "right_drive");

            //leftDrive.setDirection(DcMotorSimple.Direction.REVERSE); // Flip to rightDrive if needed
            //leftDrive.setDirection(DcMotorSimple.Direction.FORWARD);
            //rightDrive.setDirection(DcMotorSimple.Direction.REVERSE);

            leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }*/
    }

    public void configureFlywheelPid() {
        launcher.setDirection(DcMotor.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F)
        );
    }

    public void setIntake(double power) {
        intake.setPower(power);
        leftIntakeServo.setPower(power);
        rightIntakeServo.setPower(power);
    }

    public void setFlywheelVelocity(double ticksPerSecond) {
        launcher.setVelocity(ticksPerSecond);
    }

    public double getFlywheelVelocity() {
        return Math.abs(launcher.getVelocity());
    }

    public boolean isFlywheelAtTarget(double targetTps) {
        return Math.abs(getFlywheelVelocity() - targetTps) <= FLYWHEEL_TOLERANCE_TPS;
    }

    public void setWindmill(double power) {
        windmill.setPower(power);
    }

    public void setArcadeDrive(double forward, double turn, double speedScale) {
        if (leftDrive == null || rightDrive == null) return;

        double leftPower = (forward + turn) * speedScale;
        double rightPower = (forward - turn) * speedScale;
        double maxMag = Math.max(1.0, Math.max(Math.abs(leftPower), Math.abs(rightPower)));

        leftDrive.setPower(leftPower / maxMag);
        rightDrive.setPower(rightPower / maxMag);
    }

    public void stopAllMechanisms() {
        if (leftDrive != null) leftDrive.setPower(0.0);
        if (rightDrive != null) rightDrive.setPower(0.0);
        setIntake(0.0);
        setFlywheelVelocity(0.0);
        setWindmill(0.0);
    }
}
