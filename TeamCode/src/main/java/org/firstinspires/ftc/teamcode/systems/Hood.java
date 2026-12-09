package org.firstinspires.ftc.teamcode.systems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.SystemConstants;

public class Hood {
    public final Servo servo;
    private double angleDeg = 60;

    public Hood(Servo servo) {
        this.servo = servo;
    }

    public Hood(HardwareMap hardwareMap) {
        this(hardwareMap.get(Servo.class, SystemConstants.Names.HOOD));
    }

    public void setAngle(double deg) {
        angleDeg = Math.max(60, Math.min(90, deg));
        servo.setPosition(position(angleDeg));
    }

    public double angleDeg() {
        return angleDeg;
    }

    public static double position(double deg) {
        double t = (Math.max(60, Math.min(90, deg)) - 60) / 30;
        return SystemConstants.Hood.SERVO_AT_60 + t * (SystemConstants.Hood.SERVO_AT_90 - SystemConstants.Hood.SERVO_AT_60);
    }
}
