package org.firstinspires.ftc.teamcode;

public class BallData {
    public final int id;

    // Limelight angular coordinates (degrees)
    public final double x;
    public final double y;

    // Percentage of image occupied by detection
    public final double area;

    public BallData(double x, double y, double area, int id) {
        this.x = x;
        this.y = y;
        this.area = area;
        this.id = id;
    }

    // Horizontal offset relative to apparent object size
    public double getNormalizedX() {
        return x / Math.sqrt(Math.max(area, 1e-9));
    }
}