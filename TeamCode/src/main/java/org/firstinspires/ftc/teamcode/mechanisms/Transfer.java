package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Transfer {
    private DcMotorEx transferMotor;

    public void init(HardwareMap hardwareMap) {
        this.transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        this.transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setVelocity(double velocity) {
        transferMotor.setVelocity(velocity);
    }

    public void transfer(double velocityTicksPerSecond) {
        this.setVelocity(-velocityTicksPerSecond);
    }

    public void outTransfer(double velocityTicksPerSecond) {
        this.setVelocity(velocityTicksPerSecond);
    }

    public void stop() {
        this.setVelocity(0);
    }
}
