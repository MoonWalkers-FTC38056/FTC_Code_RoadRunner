/*
 * BIOBUZZ UPDATED CONTROL MAP
 *
 * PLAYER 1: DRIVER (gamepad1)
 *
 * Left Stick         - control where you are going
 * L3 (Stick Button)  - Hold: Turbo mode (harder to controll but theoretically faster)
 * Right Trigger      - Speed Control, push harder for more speed 
 * Left Bumper        - Hold: Precision mode (45% speed multiplier)
 *
 *
 * PLAYER 2: OPERATOR (gamepad2)
 *
 * Right Trigger      - Hold: Shoot
 * Left Trigger       - Hold: Intake all (main intake + both gecko wheels, use to get balls out of flowers)
 * B/Circle Button    - Hold: Reverse / unjam all intake and shooter mechanisms
 * Y/Triangle Button  - Toggle: Flywheel pre-spin
 * D-Pad Up           - Increase target flywheel speed by 100 TPS
 * D-Pad Down         - Decrease target flywheel speed by 100 TPS (minimum 500 TPS)
 * A/Cross Button     - Close-shot preset (2350 TPS)
 * X/Square Button    - Far-shot preset (2500 TPS)
 *
 *
 * RUMBLE SYSTEMS
 *
 * Shooter Ready      - 200ms controller rumble when firing begins
 * Endgame Alert      - Both controllers rumble twice at 100 seconds
 * 
 *
 *
 * Driver(Gamepad1) handles movement and positioning.
 * Operator(Gamepad2) handles scoring, intake, and shooter configuration.
 */


package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.fsm.FsmEngine;
import org.firstinspires.ftc.teamcode.subsystems.BiobuzzHardware;

@Config
@TeleOp(name = "BIOBUZZ Two-Driver TeleOp", group = "TeleOp")
public class BiobuzzTeleOp extends LinearOpMode {

    public static double SLOW_MODE_MULTIPLIER = 0.45;

    public enum ShooterState {
        IDLE,
        SPINNING_UP,
        FIRING,
        UNJAMMING
    }

    private BiobuzzHardware robot;
    private double targetFlywheelTps = BiobuzzHardware.GARDEN_SHOT_TPS;

    private boolean preSpinEnabled = false;
    private boolean lastYPressed = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean readyRumbleTriggered = false;
    private boolean endgameRumbleTriggered = false;

    private final ElapsedTime matchTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        // 1. Initialize Hardware
        robot = new BiobuzzHardware(hardwareMap, true);

        // 2. Configure Non-Blocking Shooter State Machine
        FsmEngine<ShooterState> shooterFsm = new FsmEngine<>(
                ShooterState.IDLE,
                null,
                () -> {
                    robot.setFlywheelVelocity(0.0);
                    robot.setWindmill(0.0);
                }
        );

        shooterFsm.register(ShooterState.IDLE)
                .onUpdate(() -> {
                    robot.setWindmill(0.0);
                    robot.setFlywheelVelocity(preSpinEnabled ? TARGET_FLYWHEEL_TPS * 0.85 : 0.0);
                    readyRumbleTriggered = false;
                })
                .until(this::isUnjamPressed, ShooterState.UNJAMMING)
                .withFaultCheck(this::isFireTriggerHeld)
                .withTimeout(Double.POSITIVE_INFINITY, ShooterState.SPINNING_UP, ShooterState.SPINNING_UP);

        shooterFsm.register(ShooterState.SPINNING_UP)
                .onUpdate(() -> {
                    windmill.setPower(0.0);
                    launcher.setVelocity(TARGET_FLYWHEEL_TPS);
                })
                .withFaultCheck(() -> !isFireTriggerHeld())
                .withTimeout(1.2, ShooterState.IDLE, ShooterState.FIRING)
                .until(this::isFlywheelAtTarget, ShooterState.FIRING);

        shooterFsm.register(ShooterState.FIRING)
                .onUpdate(() -> {
                    launcher.setVelocity(TARGET_FLYWHEEL_TPS);
                    windmill.setPower(1.0);

                    // Pulse a crisp 200ms haptic rumble on both controllers the instant firing starts
                    if (!readyRumbleTriggered) {
                        gamepad2.rumble(200);
                        readyRumbleTriggered = true;
                    }
                })
                .onExit(() -> windmill.setPower(0.0))
                .until(() -> !isFireTriggerHeld(), ShooterState.IDLE);

        shooterFsm.register(ShooterState.UNJAMMING)
                .onUpdate(() -> {
                    launcher.setVelocity(-800.0);
                    windmill.setPower(-1.0);
                })
                .onExit(() -> {
                    launcher.setVelocity(0.0);
                    windmill.setPower(0.0);
                })
                .until(() -> !isUnjamPressed(), ShooterState.IDLE);

        waitForStart();
        matchTimer.reset();
        shooterFsm.start();
        FtcDashboard dashboard = FtcDashboard.getInstance();

        while (opModeIsActive()) {
            // --- A. Driver 1: 6WD Tank Arcade Drive ---
            double rawForward = -gamepad1.left_stick_y;
            double rawTurn = gamepad1.left_stick_x;

            // Linear torque when Right Bumper held; cubed fine-aim curve otherwise
            double forward = gamepad1.left_stick_button ? rawForward: Math.pow(rawForward,3);
            double turn = gamepad1.left_stick_button ? rawTurn : Math.pow(rawTurn,3);
            
            //calculates speed based on player one's trigger
            double speedScale = Math.pow(gamepad1.right_trigger,2);
            //activates slow mode for precision
            if (gamepad1.left_bumper){
              speedScale *= SLOW_MODE_MULTIPLIER;
            }

            robot.setArcadeDrive(forward, turn, speedScale);

            // B. Operator: Intake & Corner Gecko Wheels
            double maxMag = Math.max(1.0, Math.max(Math.abs(leftPower), Math.abs(rightPower)));

            // --- 2B. Operator (Gamepad 2 or Gamepad 1 fallback): Intake & Gecko Servos ---
            double intakeTrigger = gamepad2.left_trigger;
            if (isUnjamPressed()) {
                setIntake(-1.0);
            } else if (intakeTrigger > 0.2) {
                setIntake(intakeTrigger);
            } else {
                setIntake(0.0);
            }

            // --- C. Operator: Flywheel Presets, Pre-Spin & Live Tuning ---
            boolean yPressed = gamepad2.y;
            if (yPressed && !lastYPressed) {
                preSpinEnabled = !preSpinEnabled;
            }
            lastYPressed = yPressed;

            if (gamepad2.a) {
                targetFlywheelTps = BiobuzzHardware.GARDEN_SHOT_TPS;
            } else if (gamepad2.x) {
                targetFlywheelTps = BiobuzzHardware.FLOWER_SHOT_TPS;
            }

            boolean dpadUp = gamepad2.dpad_up;
            if (dpadUp && !lastDpadUp) {
                targetFlywheelTps  += 100.0;
            }
            lastDpadUp = dpadUp;

            boolean dpadDown = gamepad2.dpad_down;
            if (dpadDown && !lastDpadDown) {
                targetFlywheelTps  = Math.max(500.0, targetFlywheelTps  - 100.0);
            }
            lastDpadDown = dpadDown;

            // --- D. Endgame Alert Rumble (at 100 seconds into 2:00 TeleOp) ---
            if (!endgameRumbleTriggered && matchTimer.seconds() >= 100.0) {
                gamepad1.rumbleBlips(2);
                gamepad2.rumbleBlips(2);
                endgameRumbleTriggered = true;
            }

            // --- E. Step Shooter State Machine ---
            TelemetryPacket packet = new TelemetryPacket();
            shooterFsm.update(packet);

            // --- F. Telemetry ---
            boolean atSpeed = robot.isFlywheelAtTarget(targetFlywheelTps);
            packet.put("ShooterState", shooterFsm.getCurrentState().name());
            packet.put("FlywheelTPS", String.format("%.0f / %.0f", launcher.getVelocity(), targetFlywheelTps));
            packet.put("AtTargetSpeed", atSpeed);
            dashboard.sendTelemetryPacket(packet);

            telemetry.addData("Shooter State", shooterFsm.getCurrentState());
            telemetry.addData("Flywheel TPS", "%.0f / %.0f [%s]",
                    launcher.getVelocity(), targetFlywheelTps , atSpeed ? "READY" : "SPINNING");
            telemetry.addData("Shot Preset", targetFlywheelTps  == BiobuzzHardware.GARDEN_SHOT_TPS ? "GARDEN SHOT" :
                    (targetFlywheelTps == BiobuzzHardware.FLOWER_SHOT_TPS ? "FLOWER SHOT" : "CUSTOM"));
            telemetry.addData("Pre-Spin [Y]", preSpinEnabled ? "ON" : "OFF");
            telemetry.addData("Drive Mode", gamepad1.left_bumper ? "SLOW (45%)" :
                    (gamepad1.left_stick_button ? "TURBO" : "NORMAL"));
            telemetry.update();
        }
        robot.stopAllMechanisms();
    }

    private boolean isFireTriggerHeld() {
        return gamepad2.right_trigger > 0.25;
    }

    private boolean isUnjamPressed() {
        return gamepad2.b;
    }

}
