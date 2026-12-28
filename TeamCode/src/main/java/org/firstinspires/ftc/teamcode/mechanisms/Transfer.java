package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {
    private DcMotorEx transferMotor;

    public void init(HardwareMap hardwareMap) {
        this.transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        this.transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void setVelocity(double velocity) {
        transferMotor.setVelocity(velocity);
    }

    private void stop() {
        this.setVelocity(0);
    }

    public Command transfer(double velocityTicksPerSecond) {
        return Command.build()
                .setExecute(() -> this.setVelocity(-velocityTicksPerSecond))
                .setEnd(endCondition -> stop())
                .requiring(this);
    }

    public Command outTransfer(double velocityTicksPerSecond) {
        return Command.build()
                .setExecute(() -> this.setVelocity(velocityTicksPerSecond))
                .setEnd(endCondition -> stop())
                .requiring(this);
    }
}
