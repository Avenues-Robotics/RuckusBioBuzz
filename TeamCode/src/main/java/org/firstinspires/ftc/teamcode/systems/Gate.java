package org.firstinspires.ftc.teamcode.systems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.SystemConstants;

public class Gate {
    private final Servo servo;
    private boolean open;

    public Gate(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, SystemConstants.Names.GATE);
        close();
    }

    public void open() {
        servo.setPosition(SystemConstants.Gate.openPos);
        open = true;
    }

    public void close() {
        servo.setPosition(SystemConstants.Gate.closePos);
        open = false;
    }

    public boolean isOpen() {
        return open;
    }

    public boolean positionsSet() {
        return SystemConstants.Gate.openPos != SystemConstants.Gate.closePos;
    }
}
