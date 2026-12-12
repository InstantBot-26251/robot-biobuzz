package org.firstinspires.ftc.teamcode.intake;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.shooter.Shooter;

public class IntakeCommands {
    public static Command intake(Intake intake) {
        return new InstantCommand(intake::intake, intake);
    }

    public static Command outtake(Intake intake) {
        return new InstantCommand(intake::outtake, intake);
    }

    public static Command stopIntake(Intake intake) {
        return new InstantCommand(intake::stop, intake);
    }

    public static Command runTransfer(Shooter shooter) {
        return new InstantCommand(shooter::runTransfer, shooter);
    }

    public static Command stopTransfer(Shooter shooter) {
        return new InstantCommand(shooter::stopTransfer, shooter);
    }
}