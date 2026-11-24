package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.fsm.FsmEngine;
import org.firstinspires.ftc.teamcode.fsm.PoseStallMonitor;
import org.firstinspires.ftc.teamcode.subsystems.BiobuzzHardware;



@Config
@TeleOp(name = "BIOBUZZ Subsystem Test (Dashboard)", group = "Diagnostics")
public class BiobuzzSubsystemTest extends LinearOpMode {
    // 1. Dropdown options that automatically appear in FTC Dashboard!
    public enum TestMode {
        IDLE_STOP,
        TEST_DRIVE_STRAIGHT,
        TEST_DRIVE_TURN,
        TEST_INTAKE_FORWARD,
        TEST_INTAKE_REVERSE,
        TEST_LAUNCH_CYCLE
    }

    // 2. Live-tunable Dashboard Variables
    public static TestMode TEST_MODE = TestMode.IDLE_STOP;
    public static double DRIVE_TEST_INCHES = 24.0;
    public static double TURN_TEST_DEGREES = 180.0;
    public static double INTAKE_TEST_POWER = 1.0;
    public static double LAUNCH_TEST_TPS = 2350.0;
    public static double LAUNCH_FEED_SECONDS = 2.0;

    private enum TestState {
        WAITING,
        RUNNING_DRIVE_STRAIGHT,
        RUNNING_DRIVE_TURN,
        RUNNING_INTAKE,
        LAUNCH_SPINUP,
        LAUNCH_FIRE,
        FAULT_STOPPED
    }

    private TankDrive drive;
    private BiobuzzHardware robot;
    private TestMode lastSelectedMode = TestMode.IDLE_STOP;

    @Override
    public void runOpMode() {
        // Initialize shared scoring hardware + Road Runner TankDrive
        robot = new BiobuzzHardware(hardwareMap, false);
        drive = new TankDrive(hardwareMap, new Pose2d(0, 0, 0));


        FsmEngine<TestState> testFsm = new FsmEngine<>(
                TestState.WAITING,
                null,
                this::stopEverything
        );

        PoseStallMonitor stallMonitor = new PoseStallMonitor(
                () -> drive.localizer.getPose(),
                0.50, 0.75, 0.40, 2.5
        );

        // --- STATE: WAITING ---
        testFsm.register(TestState.WAITING)
                .onUpdate(this::stopEverything);

        // --- TEST 1A: ROAD RUNNER DRIVE STRAIGHT ---
        testFsm.register(TestState.RUNNING_DRIVE_STRAIGHT)
                .action(() -> {
                    stallMonitor.reset();
                    Pose2d startPos = new Pose2d(0, 0, 0);
                    drive.localizer.setPose(startPos);
                    drive.updatePoseEstimate(); // Re-syncs localizer baseline ticks and IMU yaw
                    //Pose2d cur = drive.localizer.getPose();
                    double targetX = startPos.position.x + DRIVE_TEST_INCHES  * Math.cos(startPos.heading.toDouble());
                    double targetY = startPos.position.y + DRIVE_TEST_INCHES  * Math.sin(startPos.heading.toDouble());
                    return drive.actionBuilder(startPos)
                            .strafeTo(new com.acmerobotics.roadrunner.Vector2d(targetX, targetY))
                            //.lineToX(targetX)
                            .build();
                })
                .withFaultCheck(() -> stallMonitor.isStalled(testFsm.getStateSeconds()))
                .withTimeout(5.0, TestState.FAULT_STOPPED, TestState.WAITING)
                .onExit(() -> {
                    TEST_MODE = TestMode.IDLE_STOP; // Auto-reset dropdown when finished
                    lastSelectedMode = TestMode.IDLE_STOP;
                })
                .then(TestState.WAITING);


        // --- TEST 1B: ROAD RUNNER TURN IN PLACE ---
        testFsm.register(TestState.RUNNING_DRIVE_TURN)
                .action(() -> {
                    stallMonitor.reset();
                    drive.localizer.setPose(new Pose2d(0, 0, 0));
                    drive.updatePoseEstimate(); // Re-syncs localizer baseline ticks and IMU yaw
                    Pose2d cur = drive.localizer.getPose();
                    return drive.actionBuilder(cur)
                            .turn(Math.toRadians(TURN_TEST_DEGREES))
                            .build();
                })
                .withFaultCheck(() -> stallMonitor.isStalled(testFsm.getStateSeconds()))
                .withTimeout(4.0, TestState.FAULT_STOPPED, TestState.WAITING)
                .onExit(() -> {
                    TEST_MODE = TestMode.IDLE_STOP;
                    lastSelectedMode = TestMode.IDLE_STOP;
                })
                .then(TestState.WAITING);

        // --- TEST 2: INTAKE + CORNER GECKO SERVOS ---
        testFsm.register(TestState.RUNNING_INTAKE)
                .onUpdate(() -> {
                    double dir = (TEST_MODE == TestMode.TEST_INTAKE_REVERSE) ? -1.0 : 1.0;
                    robot.setIntake(Math.abs(INTAKE_TEST_POWER) * dir);
                })
                .onExit(() -> robot.setIntake(0.0))
                .until(() -> TEST_MODE != TestMode.TEST_INTAKE_FORWARD
                                && TEST_MODE != TestMode.TEST_INTAKE_REVERSE,
                        TestState.WAITING);

        // --- TEST 3: LAUNCHER SPINUP -> RPM VERIFY -> WINDMILL FEED ---
        testFsm.register(TestState.LAUNCH_SPINUP)
                .onUpdate(() -> {
                    robot.configureFlywheelPid(); // Picks up any live PIDF edits from Dashboard
                    robot.setFlywheelVelocity(LAUNCH_TEST_TPS);
                })
                .until(() -> robot.isFlywheelAtTarget(LAUNCH_TEST_TPS), TestState.LAUNCH_FIRE)
                .withTimeout(2.0, null, TestState.LAUNCH_FIRE);

        testFsm.register(TestState.LAUNCH_FIRE)
                .onUpdate(() -> {
                    robot.setFlywheelVelocity(LAUNCH_TEST_TPS);
                    robot.setWindmill(1.0);
                })
                .onExit(() -> {
                    robot.setWindmill(0.0);
                    robot.setFlywheelVelocity(0.0);
                    TEST_MODE = TestMode.IDLE_STOP;
                    lastSelectedMode = TestMode.IDLE_STOP;
                })
                .until(() -> testFsm.getStateSeconds() >= LAUNCH_FEED_SECONDS
                                || TEST_MODE != TestMode.TEST_LAUNCH_CYCLE,
                        TestState.WAITING);


        // --- FAULT / STALL SAFETY STOP ---
        testFsm.register(TestState.FAULT_STOPPED)
                .onUpdate(this::stopEverything)
                .until(() -> TEST_MODE == TestMode.IDLE_STOP, TestState.WAITING);

        telemetry.addLine("Ready! Open FTC Dashboard -> BiobuzzSubsystemTest -> TEST_MODE.");
        telemetry.update();

        waitForStart();
        testFsm.start();

        FtcDashboard dashboard = FtcDashboard.getInstance();

        while (opModeIsActive()) {
            // Keep pose & IMU Heading updated continuously every loop cycle
            drive.updatePoseEstimate();
            // Optional gamepad shortcuts in addition to FTC Dashboard dropdown
            if (gamepad1.a) TEST_MODE = TestMode.TEST_DRIVE_STRAIGHT;
            if (gamepad1.x) TEST_MODE = TestMode.TEST_INTAKE_FORWARD;
            if (gamepad1.y) TEST_MODE = TestMode.TEST_LAUNCH_CYCLE;
            if (gamepad1.b) TEST_MODE = TestMode.IDLE_STOP;

            // Detect whenever TEST_MODE changes in FTC Dashboard or via Gamepad
            if (TEST_MODE != lastSelectedMode) {
                lastSelectedMode = TEST_MODE;
                switch (TEST_MODE) {
                    case IDLE_STOP:
                        forceStateReset(testFsm, TestState.WAITING);
                        break;
                    case TEST_DRIVE_STRAIGHT:
                        forceStateReset(testFsm, TestState.RUNNING_DRIVE_STRAIGHT);
                        break;
                    case TEST_DRIVE_TURN:
                        forceStateReset(testFsm, TestState.RUNNING_DRIVE_TURN);
                        break;
                    case TEST_INTAKE_FORWARD:
                    case TEST_INTAKE_REVERSE:
                        forceStateReset(testFsm, TestState.RUNNING_INTAKE);
                        break;
                    case TEST_LAUNCH_CYCLE:
                        forceStateReset(testFsm, TestState.LAUNCH_SPINUP);
                        break;
                }
            }

            TelemetryPacket packet = new TelemetryPacket();
            testFsm.update(packet);

            // Stream live graphs & poses to FTC Dashboard
            Pose2d pose = drive.localizer.getPose();
            packet.put("SelectedTest", TEST_MODE.name());
            packet.put("FsmState", testFsm.getCurrentState() != null ? testFsm.getCurrentState().name() : "STOPPED");
            packet.put("FlywheelTPS", robot.getFlywheelVelocity());
            packet.put("TargetTPS", LAUNCH_TEST_TPS);
            packet.put("PoseX_in", pose.position.x);
            packet.put("PoseY_in", pose.position.y);
            packet.put("Heading_deg", Math.toDegrees(pose.heading.toDouble()));
            dashboard.sendTelemetryPacket(packet);

            telemetry.addData("Dashboard Mode", TEST_MODE);
            telemetry.addData("FSM State", testFsm.getCurrentState() != null ? testFsm.getCurrentState().name() : "STOPPED");
            telemetry.addData("Pose (X, Y, Deg)", "%.1f\", %.1f\", %.1f°",
                    pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
            telemetry.addData("Flywheel TPS", "%.0f / %.0f",
                    robot.getFlywheelVelocity(), LAUNCH_TEST_TPS);
            telemetry.update();
        }

        stopEverything();
    }

    /**
     * Helper to jump directly into the chosen test state from WAITING.
     */
    private void forceStateReset(FsmEngine<TestState> fsm, TestState target) {
        stopEverything();
        //fsm.register(TestState.WAITING).until(() -> true, target);
        fsm.forceState(target);
        fsm.update(new TelemetryPacket());
        //fsm.register(TestState.WAITING).until(() -> false, TestState.WAITING);
    }

    private void stopEverything() {
        drive.leftMotors.get(0).setPower(0);
        drive.rightMotors.get(0).setPower(0);
        robot.stopAllMechanisms();
    }
}