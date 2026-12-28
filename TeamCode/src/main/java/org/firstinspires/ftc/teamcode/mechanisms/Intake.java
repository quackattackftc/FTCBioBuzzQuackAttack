package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {
    private DcMotorEx intakeMotor;

    public void init(HardwareMap hardwareMap) {
        this.intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        this.intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setVelocity(double velocity) {
        intakeMotor.setVelocity(velocity);
    }

    public void intake(double velocityTicksPerSecond) {
        this.setVelocity(velocityTicksPerSecond);
    }

    public void outtake(double velocityTicksPerSecond) {
        this.setVelocity(-velocityTicksPerSecond);
    }

    public void stop() {
        this.setVelocity(0);
    }
}
