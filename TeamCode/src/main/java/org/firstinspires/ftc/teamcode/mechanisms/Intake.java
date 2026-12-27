package org.firstinspires.ftc.teamcode.mechanisms;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.ivy.Command;
public class Intake {
    private DcMotorEx intakeMotor;

    public void init(HardwareMap hardwareMap) {
        this.intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        this.intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void setVelocity(double velocity) {
        intakeMotor.setVelocity(velocity);
    }

    private void stop() {
        this.setVelocity(0);
    }

    public Command intake(double velocityTicksPerSecond) {
        return Command.build()
                .setExecute(() -> this.setVelocity(velocityTicksPerSecond))
                .setEnd(endCondition -> stop())
                .requiring(this);
    }

    public Command outtake(double velocityTicksPerSecond) {
        return Command.build()
                .setExecute(() -> this.setVelocity(-velocityTicksPerSecond))
                .setEnd(endCondition -> stop())
                .requiring(this);
    }
}
