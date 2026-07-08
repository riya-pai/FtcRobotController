package org.firstinspires.ftc.teamcode.opmode;

import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.subsystems.CarouselSubsystem;

public class TeleopTest extends CommandOpMode {

    RobotHardware robot = RobotHardware.getInstance();
    private double looptime = 0.0;
    private GamepadEx gamepadEx1;


    @Override
    public void initialize() {
        gamepadEx1 = new GamepadEx(gamepad1);
        CommandScheduler.getInstance().reset();

        gamepadEx1.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT).whenPressed(
                ()-> robot.carouselSubsystem.setIntakeMode(CarouselSubsystem.IntakeMode.INTAKE)
        ).whenReleased(
                ()-> robot.carouselSubsystem.setIntakeMode(CarouselSubsystem.IntakeMode.STOP)
        );
        gamepadEx1.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(
                ()-> robot.carouselSubsystem.setBlockerMode(CarouselSubsystem.BlockerMode.UP)
        );

        gamepadEx1.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenPressed(
                ()-> robot.carouselSubsystem.setBlockerMode(CarouselSubsystem.BlockerMode.DOWN)
        );

        gamepadEx1.getGamepadButton(GamepadKeys.Button.Y).whenPressed(
                ()-> robot.carouselSubsystem.setTransferMode(CarouselSubsystem.TransferMode.UP)
        );
        gamepadEx1.getGamepadButton(GamepadKeys.Button.A).whenPressed(
                ()-> robot.carouselSubsystem.setTransferMode(CarouselSubsystem.TransferMode.DOWN)
        );






    }


}
