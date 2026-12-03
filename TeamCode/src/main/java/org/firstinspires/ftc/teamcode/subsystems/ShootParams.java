package org.firstinspires.ftc.teamcode.subsystems;

public class ShootParams {
    private double distance;

    private double velocity;

    public ShootParams(double distance,double velocity) {
        this.distance = distance;
        this.velocity = velocity;
    }

    public double getDistance() {
        return distance;
    }

    public double getVelocity() {
        return velocity;
    }
}
