package org.firstinspires.ftc.teamcode.subsystems;

public class shootingCalc {
    ShootParams min = new ShootParams(0,0);
    ShootParams max = new ShootParams(0,0);

    public double getRPM(double distance) {
        return min.getVelocity() + ((distance - min.getDistance()) / (max.getDistance() - min.getDistance())) * (max.getVelocity() - min.getVelocity());

    }





}
