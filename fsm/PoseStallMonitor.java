package org.firstinspires.ftc.teamcode.fsm;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.Supplier;

public class PoseStallMonitor {
    private final Supplier<Pose2d> poseSupplier;
    private final double gracePeriodSec;
    private final double checkWindowSec;
    private final double minTranslationInches;
    private final double minRotationRad;

    private final ElapsedTime windowTimer = new ElapsedTime();
    private Pose2d lastPose;

    public PoseStallMonitor(Supplier<Pose2d> poseSupplier,
                            double gracePeriodSec,
                            double checkWindowSec,
                            double minTranslationInches,
                            double minRotationDeg) {
        this.poseSupplier = poseSupplier;
        this.gracePeriodSec = gracePeriodSec;
        this.checkWindowSec = checkWindowSec;
        this.minTranslationInches = minTranslationInches;
        this.minRotationRad = Math.toRadians(minRotationDeg);
        reset();
    }

    public void reset() {
        windowTimer.reset();
        lastPose = poseSupplier.get();
    }

    public boolean isStalled(double stateElapsedSeconds) {
        if (stateElapsedSeconds < gracePeriodSec) {
            reset();
            return false;
        }
        if (windowTimer.seconds() >= checkWindowSec) {
            Pose2d current = poseSupplier.get();
            double moved = Math.hypot(
                    current.position.x - lastPose.position.x,
                    current.position.y - lastPose.position.y
            );
            double turned = Math.abs(current.heading.toDouble() - lastPose.heading.toDouble());

            lastPose = current;
            windowTimer.reset();

            return moved < minTranslationInches && turned < minRotationRad;
        }
        return false;
    }
}
