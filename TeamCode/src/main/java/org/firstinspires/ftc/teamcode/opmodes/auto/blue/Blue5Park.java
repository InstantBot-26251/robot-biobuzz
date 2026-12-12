package org.firstinspires.ftc.teamcode.opmodes.auto.blue;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;

import org.firstinspires.ftc.teamcode.opmodes.Alliance;
import org.firstinspires.ftc.teamcode.util.AutoFactory;
@Autonomous(name = "Blue Alliance Close P C6")
public class Blue5Park extends AutoFactory {

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75);

    private final Pose start = poseFactory.of(9.9876, 131.985, 90);
    private final Pose path1 = poseFactory.of(10.0721, 113.2575, 90.2586);

    public Path path1() {
        return Paths.line(start, path1).reverseTangent();
    }

    @Override
    protected Alliance getAlliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Pose setStartPose() {
        return start;
    }

    @Override
    protected Command createAutoSequence() {
        return robot.followPath(path1());
    }
}
