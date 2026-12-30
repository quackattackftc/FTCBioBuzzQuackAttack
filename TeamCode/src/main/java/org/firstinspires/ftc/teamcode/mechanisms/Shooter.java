package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Shooter {

    private final DcMotorEx shooter1;
    private final DcMotorEx shooter2;

    public Shooter(HardwareMap hardwareMap) {
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void shoot(double velocityTicksPerSecond) {
        shooter1.setVelocity(-velocityTicksPerSecond);
        shooter2.setVelocity(velocityTicksPerSecond);
    }

    public void stop() {
        shooter1.setPower(0);
        shooter2.setPower(0);
    }
}
