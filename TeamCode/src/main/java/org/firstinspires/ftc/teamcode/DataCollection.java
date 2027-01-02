
package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;

public class DataCollection {

    private final ArrayList<Double> data = new ArrayList<>();
    private final ArrayList<Double> timeStamp = new ArrayList<>();
    private final ArrayList<Double> velocities = new ArrayList<>();
    private double filteredData = 0;
    private boolean initialized = false;
    private double alpha = 0.2;
    public void setAlpha(double setAlpha) {
        alpha = setAlpha;
    }
    public void useNoFiltering() {
        alpha = 1;
    }
    public void addDataPoint(double point, double time, boolean velocity) {
        if (!initialized) {
            filteredData = point;
            if (velocity) {
                velocities.add(0.0);
            }
            initialized = true;
        } else {
            filteredData = alpha * point +
                    (1 - alpha) * filteredData;
        }

        if (velocity && !data.isEmpty()) {
            double dt = time - timeStamp.get(timeStamp.size() - 1);
            double dx = filteredData - data.get(data.size() - 1);

            if (dt > 0) {
                velocities.add(dx / dt);
            }
        }

        data.add(filteredData);
        timeStamp.add(time);
    }

    // Check whether the last N velocities are below a threshold
    public boolean velocitiesUnderAbsMin(double min, int amount) {

        if (amount <= 0 || velocities.size() < amount) {
            return false;
        }

        for (int i = 0; i < amount; i++) {

            double velocity = velocities.get(
                    velocities.size() - 1 - i
            );

            if (Math.abs(velocity) >= min) {
                return false;
            }
        }

        return true;
    }

    public void clearData() {
        data.clear();
        timeStamp.clear();
        velocities.clear();
    }

    public void clearVelocities() {
        velocities.clear();
    }

    public void clearTime() {
        timeStamp.clear();
    }

    public double getLatestVelocity() {
        if (velocities.isEmpty()) return 0;
        return velocities.get(velocities.size() - 1);
    }

    public int getVelocityCount() {
        return velocities.size();
    }
    public double getLatestPoint() {
        if (data.isEmpty()) return 0;
        return data.get(data.size()-1);
    }
}
