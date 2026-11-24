/*
### How It Works on the Field
1. Press **INIT** on the Driver Station.
2. Look at the Driver Station telemetry and press **`X` (Red)** or **`B` (Blue)**, and **`A` (Garden Side)** or **`Y` (Flower Side)** based on your match assignment 
and alliance partner discussion.
3. Because `TankDrive` and all `Pose2d` targets are initialized **right after** the pre-match selection loop exits, 
your robot automatically sets its starting coordinates, heading, trajectory waypoints, and flywheel RPM (`2350` vs. `2475` ticks/sec) for that exact corner.
*/

package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.fsm.FsmEngine;
import org.firstinspires.ftc.teamcode.fsm.PoseStallMonitor;
import org.firstinspires.ftc.teamcode.subsystems.BiobuzzHardware;

@Config
@Autonomous(name = "BIOBUZZ All-Sides FSM Auto", group = "Autonomous")
public class BiobuzzAuto extends LinearOpMode {

    public enum Alliance { RED, BLUE }
    public enum StartSide { GARDEN_SIDE, FLOWER_SIDE }

    // Default selections (can be toggled live on Driver Station gamepad1 before Start)
    public static Alliance selectedAlliance = Alliance.RED;
    public static StartSide selectedSide = StartSide.GARDEN_SIDE;

    public enum AutoState {
        DRIVE_TO_SHOOT,
        RECOVER_DRIVE_TO_SHOOT,
        SPINUP_AND_VERIFY,
        FIRE_PRELOADS,
        DRIVE_TO_COLLECT,
        RECOVER_DRIVE_TO_COLLECT,
        DRIVE_TO_SECOND_SHOT,
        FIRE_SECOND_VOLLEY,
        DRIVE_TO_PARK,
        RECOVER_DRIVE_TO_PARK,
        SAFE_IDLE
    }

    private TankDrive drive;
    private BiobuzzHardware robot;

    // Mirrors Red coordinates to Blue using 180-degree field rotational symmetry
    private Pose2d alliancePose(double redX, double redY, double redHeadingDeg) {
        return (selectedAlliance == Alliance.RED)
                ? new Pose2d(redX, redY, Math.toRadians(redHeadingDeg))
                : new Pose2d(-redX, -redY, Math.toRadians(redHeadingDeg + 180));
    }

    @Override
    public void runOpMode() {
        // 1. Initialize Hardware
        robot = new BiobuzzHardware(hardwareMap, false);

        // 2. PRE-MATCH SELECTOR LOOP (Runs while waiting for Start on Driver Station)
        boolean lastX = false, lastB = false, lastA = false, lastY = false;

        while (!isStarted() && !isStopRequested()) {
            // Gamepad 1: X = RED, B = BLUE
            if (gamepad1.x && !lastX) selectedAlliance = Alliance.RED;
            if (gamepad1.b && !lastB) selectedAlliance = Alliance.BLUE;
            lastX = gamepad1.x;
            lastB = gamepad1.b;

            // Gamepad 1: A = GARDEN_SIDE, Y = FLOWER_SIDE
            if (gamepad1.a && !lastA) selectedSide = StartSide.GARDEN_SIDE;
            if (gamepad1.y && !lastY) selectedSide = StartSide.FLOWER_SIDE;
            lastA = gamepad1.a;
            lastY = gamepad1.y;

            telemetry.addLine("=== BIOBUZZ AUTO CONFIGURATION ===");
            telemetry.addData("Alliance [X=Red | B=Blue]", selectedAlliance);
            telemetry.addData("Start Side [A=Garden | Y=Flower]", selectedSide);
            telemetry.addLine("----------------------------------");
            telemetry.addLine("Place robot touching perimeter wall on selected side.");
            telemetry.update();
        }

        if (isStopRequested()) return;

        // 3. Configure Field Poses & RPM dynamically based on selectedAlliance & selectedSide
        final boolean isGarden = (selectedSide == StartSide.GARDEN_SIDE);
        final double targetFlywheelTps = isGarden ? BiobuzzHardware.GARDEN_SHOT_TPS : BiobuzzHardware.FLOWER_SHOT_TPS;

        final Pose2d startPose = isGarden
                ? alliancePose(-24.0, -63.0, 90.0)
                : alliancePose(-24.0, 63.0, -90.0);

        final Pose2d shootPose = isGarden
                ? alliancePose(-24.0, -38.0, 65.0)
                : alliancePose(-42.0, -18.0, 0.0);

        final Pose2d collectApproachPose = isGarden
                ? alliancePose(-48.0, -56.0, 180.0)
                : alliancePose(-42.0, 36.0, 90.0);

        final Pose2d collectEndPose = isGarden
                ? alliancePose(-62.0, -58.0, 180.0)
                : alliancePose(-56.0, 48.0, 135.0);

        final Pose2d parkPose = isGarden
                ? alliancePose(-62.0, -18.0, 90.0)
                : alliancePose(-62.0, -12.0, 180.0);

        final Pose2d altParkPose = alliancePose(-62.0, -32.0, 90.0);

        // Initialize TankDrive AFTER startPose is locked in
        drive = new TankDrive(hardwareMap, startPose);

        // 4. Instantiate Generic FSM Engine & Stall Monitor
        FsmEngine<AutoState> fsm = new FsmEngine<>(
                AutoState.DRIVE_TO_SHOOT,
                AutoState.SAFE_IDLE,
                this::stopDriveMotors
        );

        PoseStallMonitor stallMonitor = new PoseStallMonitor(
                () -> drive.localizer.getPose(),
                0.60, 0.75, 0.50, 3.0
        );

        // 5. Register Dynamic States for whichever side was chosen
        fsm.register(AutoState.DRIVE_TO_SHOOT)
                .action(() -> {
                    stallMonitor.reset();
                    Pose2d cur = drive.localizer.getPose();
                    if (isGarden) {
                        return drive.actionBuilder(cur)
                                .lineToY(shootPose.position.y)
                                .turnTo(shootPose.heading)
                                .build();
                    } else {
                        // Flower-side safety lane around center Hive
                        double laneX = (selectedAlliance == Alliance.RED) ? -42.0 : 42.0;
                        double turnToLaneDeg = (selectedAlliance == Alliance.RED) ? 180.0 : 0.0;
                        double downLaneDeg = (selectedAlliance == Alliance.RED) ? -90.0 : 90.0;
                        return drive.actionBuilder(cur)
                                .lineToY((selectedAlliance == Alliance.RED) ? 48.0 : -48.0)
                                .turnTo(Math.toRadians(turnToLaneDeg))
                                .lineToX(laneX)
                                .turnTo(Math.toRadians(downLaneDeg))
                                .lineToY(shootPose.position.y)
                                .turnTo(shootPose.heading)
                                .build();
                    }
                })
                .onUpdate(() -> robot.setFlywheelVelocity(targetFlywheelTps))
                .withFaultCheck(() -> stallMonitor.isStalled(fsm.getStateSeconds()))
                .withTimeout(5.0, AutoState.RECOVER_DRIVE_TO_SHOOT, AutoState.SPINUP_AND_VERIFY)
                .then(AutoState.SPINUP_AND_VERIFY);

        fsm.register(AutoState.RECOVER_DRIVE_TO_SHOOT)
                .action(() -> {
                    Pose2d cur = drive.localizer.getPose();
                    return drive.actionBuilder(cur)
                            .strafeTo(new Vector2d(
                                    cur.position.x - 6.0 * Math.cos(cur.heading.toDouble()),
                                    cur.position.y - 6.0 * Math.sin(cur.heading.toDouble())))
                            .turnTo(shootPose.heading)
                            .build();
                })
                .onUpdate(() -> robot.setFlywheelVelocity(targetFlywheelTps))
                .withTimeout(3.5, null, AutoState.SPINUP_AND_VERIFY)
                .then(AutoState.SPINUP_AND_VERIFY);

        fsm.register(AutoState.SPINUP_AND_VERIFY)
                .onUpdate(() -> robot.setFlywheelVelocity(targetFlywheelTps))
                .until(() -> Math.abs(Math.abs(robot.getFlywheelVelocity()) - targetFlywheelTps) <= BiobuzzHardware.FLYWHEEL_TOLERANCE_TPS,
                        AutoState.FIRE_PRELOADS)
                .withTimeout(1.5, null, AutoState.FIRE_PRELOADS);

        fsm.register(AutoState.FIRE_PRELOADS)
                .onUpdate(() -> robot.setWindmill(1.0))
                .onExit(() -> {
                    robot.setWindmill(0.0);
                    robot.setFlywheelVelocity(0.0);
                })
                .until(() -> fsm.getStateSeconds() >= 1.5, AutoState.DRIVE_TO_COLLECT);

        fsm.register(AutoState.DRIVE_TO_COLLECT)
                .action(() -> {
                    stallMonitor.reset();
                    Pose2d cur = drive.localizer.getPose();
                    if (isGarden) {
                        double diagDeg = (selectedAlliance == Alliance.RED) ? 215.0 : 35.0;
                        return drive.actionBuilder(cur)
                                .turnTo(Math.toRadians(diagDeg))
                                .strafeTo(new Vector2d(collectApproachPose.position.x, collectApproachPose.position.y))
                                .turnTo(collectEndPose.heading)
                                .lineToX(collectEndPose.position.x)
                                .build();
                    } else {
                        return drive.actionBuilder(cur)
                                .turnTo(collectApproachPose.heading)
                                .lineToY(collectApproachPose.position.y)
                                .turnTo(collectEndPose.heading)
                                .strafeTo(new Vector2d(collectEndPose.position.x, collectEndPose.position.y))
                                .build();
                    }
                })
                .onUpdate(() -> robot.setIntake(1.0))
                .withFaultCheck(() -> stallMonitor.isStalled(fsm.getStateSeconds()))
                .withTimeout(5.0, AutoState.RECOVER_DRIVE_TO_COLLECT, AutoState.DRIVE_TO_SECOND_SHOT)
                .then(AutoState.DRIVE_TO_SECOND_SHOT);
        fsm.register(AutoState.RECOVER_DRIVE_TO_COLLECT)
                .action(() -> {
                    double safeX = (selectedAlliance == Alliance.RED) ? -46.0 : 46.0;
                    return drive.actionBuilder(drive.localizer.getPose())
                            .lineToX(safeX)
                            .build();
                })
                .onUpdate(() -> robot.setIntake(1.0))
                .withTimeout(2.5, null, AutoState.DRIVE_TO_SECOND_SHOT)
                .then(AutoState.DRIVE_TO_SECOND_SHOT);
        fsm.register(AutoState.DRIVE_TO_SECOND_SHOT)
                .action(() -> {
                    stallMonitor.reset();
                    Pose2d cur = drive.localizer.getPose();
                    if (isGarden) {
                        return drive.actionBuilder(cur)
                                .lineToX(shootPose.position.x)
                                .turnTo(shootPose.heading)
                                .lineToY(shootPose.position.y)
                                .build();
                    } else {
                        double returnDeg = (selectedAlliance == Alliance.RED) ? -45.0 : 135.0;
                        return drive.actionBuilder(cur)
                                .turnTo(Math.toRadians(returnDeg))
                                .strafeTo(new Vector2d(shootPose.position.x, shootPose.position.y))
                                .turnTo(shootPose.heading)
                                .build();
                    }
                })
                .onUpdate(() -> {
                    robot.setIntake(0.35);
                    robot.setFlywheelVelocity(targetFlywheelTps);
                })
                .onExit(() -> robot.setIntake(0.0))
                .withFaultCheck(() -> stallMonitor.isStalled(fsm.getStateSeconds()))
                .withTimeout(5.0, null, AutoState.FIRE_SECOND_VOLLEY)
                .then(AutoState.FIRE_SECOND_VOLLEY);
        fsm.register(AutoState.FIRE_SECOND_VOLLEY)
                .onUpdate(() -> robot.setWindmill(1.0))
                .onExit(() -> {
                    robot.setWindmill(0.0);
                    robot.setFlywheelVelocity(0.0);
                })
                .until(() -> fsm.getStateSeconds() >= 1.5, AutoState.DRIVE_TO_PARK);
        fsm.register(AutoState.DRIVE_TO_PARK)
                .action(() -> {
                    stallMonitor.reset();
                    Pose2d cur = drive.localizer.getPose();
                    if (isGarden) {
                        double parkTurnDeg = (selectedAlliance == Alliance.RED) ? 150.0 : -30.0;
                        return drive.actionBuilder(cur)
                                .turnTo(Math.toRadians(parkTurnDeg))
                                .strafeTo(new Vector2d(parkPose.position.x, parkPose.position.y))
                                .build();
                    } else {
                        return drive.actionBuilder(cur)
                                .turnTo(parkPose.heading)
                                .strafeTo(new Vector2d(parkPose.position.x, parkPose.position.y))
                                .build();
                    }
                })
                .withFaultCheck(() -> stallMonitor.isStalled(fsm.getStateSeconds()))
                .withTimeout(4.0, AutoState.RECOVER_DRIVE_TO_PARK, AutoState.SAFE_IDLE)
                .then(AutoState.SAFE_IDLE);
        fsm.register(AutoState.RECOVER_DRIVE_TO_PARK)
                .action(() -> drive.actionBuilder(drive.localizer.getPose())
                        .strafeTo(new Vector2d(altParkPose.position.x, altParkPose.position.y))
                        .build())
                .withTimeout(3.0, null, AutoState.SAFE_IDLE)
                .then(AutoState.SAFE_IDLE);
        fsm.register(AutoState.SAFE_IDLE)
                .onUpdate(() -> robot.stopAllMechanisms());
        // 6. Start Autonomous Execution
        fsm.start();
        FtcDashboard dashboard = FtcDashboard.getInstance();
        while (opModeIsActive() && fsm.update(new TelemetryPacket())) {
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Alliance", selectedAlliance.name());
            packet.put("Side", selectedSide.name());
            packet.put("State", fsm.getCurrentState().name());
            packet.put("FlywheelTPS", String.format("%.0f", robot.getFlywheelVelocity()));
            dashboard.sendTelemetryPacket(packet);
            telemetry.addData("Config", "%s | %s", selectedAlliance, selectedSide);
            telemetry.addData("State", fsm.getCurrentState());
            telemetry.addData("Timer", "%.2f s", fsm.getStateSeconds());
            telemetry.addData("Flywheel TPS", "%.0f / %.0f", robot.getFlywheelVelocity(), targetFlywheelTps);
            telemetry.update();
        }
        stopDriveMotors();
        robot.stopAllMechanisms();
    }

    private void stopDriveMotors() {
        drive.leftMotors.get(0).setPower(0);
        drive.rightMotors.get(0).setPower(0);
    }
}