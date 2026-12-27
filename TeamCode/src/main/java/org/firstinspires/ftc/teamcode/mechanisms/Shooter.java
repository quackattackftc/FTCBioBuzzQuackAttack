package org.firstinspires.ftc.teamcode.mechanisms;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.ivy.Command;

public class Shooter {
    private DcMotorEx shooter1;
    private DcMotorEx shooter2;

    public void init(HardwareMap hardwareMap) {
        /*
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

         */
    }

    private void setVelocity(double velocity) {
        /*
        shooter1.setVelocity(velocity);
        shooter2.setVelocity(velocity);

         */
    }

    private void stop() {
        this.setVelocity(0);
    }

    public Command shoot(double velocityTicksPerSecond) {
        return Command.build()
                .setExecute(() -> setVelocity(velocityTicksPerSecond))
                .setEnd(endCondition -> stop())
                .requiring(this);
    }


}
