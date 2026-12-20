package org.firstinspires.ftc.teamcode.robot.avoidance;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Keeps the other robots the camera has seen on a field map. A robot counts after
 * {@link AvoidanceConfig#CONFIRM_SIGHTINGS} sightings and is forgotten after
 * {@link AvoidanceConfig#FORGET_AFTER_S} without one. Positions are smoothed.
 */
public class ObstacleTracker {
    private static final class Track {
        double x;
        double y;
        double vx;
        double vy;
        int sightings;
        double lastSeenS;

        Track(double x, double y, double nowS) {
            this.x = x;
            this.y = y;
            this.sightings = 1;
            this.lastSeenS = nowS;
        }
    }

    private final List<Track> tracks = new ArrayList<>();
    /** Field areas that are never robots (structures), as {minX, minY, maxX, maxY}. */
    private final List<double[]> ignoredAreas;

    public ObstacleTracker() {
        this(Collections.<double[]>emptyList());
    }

    public ObstacleTracker(List<double[]> ignoredAreas) {
        this.ignoredAreas = new ArrayList<>(ignoredAreas);
    }

    /** Adds this frame's sightings (field {x, y} each) and drops robots not seen lately. */
    public void update(List<double[]> fieldPoints, double nowS) {
        for (double[] point : fieldPoints) {
            if (!isPlausible(point[0], point[1])) {
                continue;
            }
            Track nearest = nearestTrack(point[0], point[1]);
            if (nearest == null) {
                tracks.add(new Track(point[0], point[1], nowS));
            } else {
                double a = AvoidanceConfig.POSITION_SMOOTHING;
                double oldX = nearest.x;
                double oldY = nearest.y;
                nearest.x += a * (point[0] - nearest.x);
                nearest.y += a * (point[1] - nearest.y);
                double dt = nowS - nearest.lastSeenS;
                if (dt > 1e-3) {
                    double b = AvoidanceConfig.VELOCITY_SMOOTHING;
                    nearest.vx += b * ((nearest.x - oldX) / dt - nearest.vx);
                    nearest.vy += b * ((nearest.y - oldY) / dt - nearest.vy);
                }
                nearest.sightings++;
                nearest.lastSeenS = nowS;
            }
        }
        for (int i = tracks.size() - 1; i >= 0; i--) {
            if (nowS - tracks.get(i).lastSeenS > AvoidanceConfig.FORGET_AFTER_S) {
                tracks.remove(i);
            }
        }
    }

    /** Robots to avoid now, as field {x, y, vx, vy} (inches, inches per second). */
    public List<double[]> confirmed() {
        List<double[]> out = new ArrayList<>();
        for (Track t : tracks) {
            if (t.sightings >= AvoidanceConfig.CONFIRM_SIGHTINGS) {
                out.add(new double[] {t.x, t.y, t.vx, t.vy});
            }
        }
        return out;
    }

    public void clear() {
        tracks.clear();
    }

    private Track nearestTrack(double x, double y) {
        Track best = null;
        double bestDist = AvoidanceConfig.MATCH_RADIUS_IN;
        for (Track t : tracks) {
            double d = Math.hypot(t.x - x, t.y - y);
            if (d <= bestDist) {
                best = t;
                bestDist = d;
            }
        }
        return best;
    }

    private boolean isPlausible(double x, double y) {
        double m = AvoidanceConfig.FIELD_EDGE_MARGIN_IN;
        double size = AvoidanceConfig.FIELD_SIZE_IN;
        if (Double.isNaN(x) || Double.isNaN(y) || x < m || y < m || x > size - m || y > size - m) {
            return false;
        }
        for (double[] area : ignoredAreas) {
            if (x >= area[0] - m && x <= area[2] + m && y >= area[1] - m && y <= area[3] + m) {
                return false;
            }
        }
        return true;
    }
}
