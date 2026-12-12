package org.firstinspires.ftc.teamcode.opmodes.auto.red;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.Commands;

import org.firstinspires.ftc.teamcode.opmodes.Alliance;
import org.firstinspires.ftc.teamcode.shooter.Shooter;
import org.firstinspires.ftc.teamcode.shooter.ShooterCommands;
import org.firstinspires.ftc.teamcode.util.AutoFactory;

@Autonomous(name = "Red Alliance Close SP Over-C1")
public class Red6ShootParkOverhand extends AutoFactory {

    @Override
    protected Alliance getAlliance() {
        return Alliance.RED;
    }

    @Override
    protected Pose setStartPose() {
        return start;
    }


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(60.6996, 132.2339, 90);
    private final Pose path1 = poseFactory.of(60.904, 116.9155, 90);
    private final Pose point2Start = poseFactory.of(60.903, 116.9155, 90);
    private final Pose point2 = poseFactory.of(13.3582, 117.2356, 90);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    @Override
    protected Command createAutoSequence() {
        return Commands.sequence(
                robot.enableShooter(),
                robot.overhandShoot(),
                robot.followPath(path1()),
                robot.followPath(path2())
        );
    }
}