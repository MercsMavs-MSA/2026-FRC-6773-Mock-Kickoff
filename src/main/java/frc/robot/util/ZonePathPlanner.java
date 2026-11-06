package frc.robot.util;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.constants.FieldConstants;
import java.util.*;

/**
 * Zone-based path planner with repulsion obstacle avoidance. Divides the field into rectangular
 * zones around the two reactors, uses BFS to find zone-level paths, then runs repulsion simulation
 * through each zone leg to avoid reactor obstacles.
 */
public class ZonePathPlanner {

  // ---- Reactor geometry (meters, from FieldConstants / AprilTag layout) ----
  // Blue reactor edges (Tier 1 base is 144 in. × 144 in. per game manual Table 3-1)
  private static final double R1_MIN_X = FieldConstants.LinesVertical.reactorOuterEdge; // tag 103
  private static final double R1_MAX_X = FieldConstants.LinesVertical.reactorInnerEdge; // tag 101
  private static final double R_MIN_Y = FieldConstants.LinesHorizontal.reactorRightEdge; // tag 100
  private static final double R_MAX_Y = FieldConstants.LinesHorizontal.reactorLeftEdge; // tag 102

  // Red reactor edges (mirrored across midfield)
  private static final double R2_MIN_X = FieldConstants.fieldLength - R1_MAX_X;
  private static final double R2_MAX_X = FieldConstants.fieldLength - R1_MIN_X;

  // Reactor centers
  private static final double R1_CENTER_X = (R1_MIN_X + R1_MAX_X) / 2.0;
  private static final double R2_CENTER_X = (R2_MIN_X + R2_MAX_X) / 2.0;
  private static final double R_CENTER_Y = (R_MIN_Y + R_MAX_Y) / 2.0;

  // Reactor half-size (should be ~1.8288m = 72 in.)
  private static final double R_HALF = (R1_MAX_X - R1_MIN_X) / 2.0;

  // Field bounds
  private static final double FIELD_W = FieldConstants.fieldLength;
  private static final double FIELD_H = FieldConstants.fieldWidth;

  // Reactor centers as Translation2d (for repulsion)
  private static final Translation2d R1_CENTER = new Translation2d(R1_CENTER_X, R_CENTER_Y);
  private static final Translation2d R2_CENTER = new Translation2d(R2_CENTER_X, R_CENTER_Y);

  // ---- Repulsion parameters (meters) ----
  private static final double MAX_STEP = 0.05;
  private static final double ATTRACTOR_STRENGTH = 1.0;
  private static final double REPULSION_STRENGTH = 0.8;
  private static final double REPULSION_MARGIN = 3.0;
  private static final double WAYPOINT_THRESHOLD = 0.15;
  private static final int MAX_ITERATIONS = 10000;

  // ---- Zone storage ----
  // Each zone: {minX, minY, width, height}
  private static final Map<String, double[]> ZONE_MAP = new LinkedHashMap<>();
  private static final Map<String, List<String>> ADJACENCY = new HashMap<>();

  static {
    // ---- Zone definitions ----
    // Zones to the left of blue reactor (between blue wall and reactor outer edge)
    addZone("L1_LOW", 0, R_MIN_Y, R1_MIN_X, R_CENTER_Y - R_MIN_Y);
    addZone("L1_HIGH", 0, R_CENTER_Y, R1_MIN_X, R_MAX_Y - R_CENTER_Y);

    // Zones to the right of red reactor (between reactor outer edge and red wall)
    addZone("R2_LOW", R2_MAX_X, R_MIN_Y, FIELD_W - R2_MAX_X, R_CENTER_Y - R_MIN_Y);
    addZone("R2_HIGH", R2_MAX_X, R_CENTER_Y, FIELD_W - R2_MAX_X, R_MAX_Y - R_CENTER_Y);

    // Below blue reactor (small Y side), split at reactor center X
    addZone("BELOW_R1_L", R1_MIN_X, 0, R1_CENTER_X - R1_MIN_X, R_MIN_Y);
    addZone("BELOW_R1_R", R1_CENTER_X, 0, R1_MAX_X - R1_CENTER_X, R_MIN_Y);

    // Above blue reactor (large Y side), split at reactor center X
    addZone("ABOVE_R1_L", R1_MIN_X, R_MAX_Y, R1_CENTER_X - R1_MIN_X, FIELD_H - R_MAX_Y);
    addZone("ABOVE_R1_R", R1_CENTER_X, R_MAX_Y, R1_MAX_X - R1_CENTER_X, FIELD_H - R_MAX_Y);

    // Below red reactor (small Y side), split at reactor center X
    addZone("BELOW_R2_L", R2_MIN_X, 0, R2_CENTER_X - R2_MIN_X, R_MIN_Y);
    addZone("BELOW_R2_R", R2_CENTER_X, 0, R2_MAX_X - R2_CENTER_X, R_MIN_Y);

    // Above red reactor (large Y side), split at reactor center X
    addZone("ABOVE_R2_L", R2_MIN_X, R_MAX_Y, R2_CENTER_X - R2_MIN_X, FIELD_H - R_MAX_Y);
    addZone("ABOVE_R2_R", R2_CENTER_X, R_MAX_Y, R2_MAX_X - R2_CENTER_X, FIELD_H - R_MAX_Y);

    // Between reactors (reactor-height band), split at center Y
    addZone("MID_LOW", R1_MAX_X, R_MIN_Y, R2_MIN_X - R1_MAX_X, R_CENTER_Y - R_MIN_Y);
    addZone("MID_HIGH", R1_MAX_X, R_CENTER_Y, R2_MIN_X - R1_MAX_X, R_MAX_Y - R_CENTER_Y);

    // Between reactors, below reactor band (small Y corridor)
    addZone("MID_BELOW", R1_MAX_X, 0, R2_MIN_X - R1_MAX_X, R_MIN_Y);

    // Between reactors, above reactor band (large Y corridor)
    addZone("MID_ABOVE", R1_MAX_X, R_MAX_Y, R2_MIN_X - R1_MAX_X, FIELD_H - R_MAX_Y);

    // Corner zones
    addZone("CORNER_BL", 0, 0, R1_MIN_X, R_MIN_Y);
    addZone("CORNER_TL", 0, R_MAX_Y, R1_MIN_X, FIELD_H - R_MAX_Y);
    addZone("CORNER_BR", R2_MAX_X, 0, FIELD_W - R2_MAX_X, R_MIN_Y);
    addZone("CORNER_TR", R2_MAX_X, R_MAX_Y, FIELD_W - R2_MAX_X, FIELD_H - R_MAX_Y);

    buildAdjacency();
  }

  private static void addZone(String label, double x, double y, double w, double h) {
    ZONE_MAP.put(label, new double[] {x, y, w, h});
  }

  // ---- Adjacency ----

  private static boolean sharesEdge(double[] a, double[] b) {
    double ax1 = a[0], ay1 = a[1], ax2 = a[0] + a[2], ay2 = a[1] + a[3];
    double bx1 = b[0], by1 = b[1], bx2 = b[0] + b[2], by2 = b[1] + b[3];

    // Shared vertical edge with Y overlap
    if (Math.abs(ax2 - bx1) < 0.01 || Math.abs(bx2 - ax1) < 0.01) {
      double overlap = Math.min(ay2, by2) - Math.max(ay1, by1);
      if (overlap > 0) return true;
    }
    // Shared horizontal edge with X overlap
    if (Math.abs(ay2 - by1) < 0.01 || Math.abs(by2 - ay1) < 0.01) {
      double overlap = Math.min(ax2, bx2) - Math.max(ax1, bx1);
      if (overlap > 0) return true;
    }
    return false;
  }

  private static void buildAdjacency() {
    List<String> labels = new ArrayList<>(ZONE_MAP.keySet());
    for (String label : labels) {
      ADJACENCY.put(label, new ArrayList<>());
    }
    for (int i = 0; i < labels.size(); i++) {
      for (int j = i + 1; j < labels.size(); j++) {
        if (sharesEdge(ZONE_MAP.get(labels.get(i)), ZONE_MAP.get(labels.get(j)))) {
          ADJACENCY.get(labels.get(i)).add(labels.get(j));
          ADJACENCY.get(labels.get(j)).add(labels.get(i));
        }
      }
    }
  }

  // ---- Zone queries ----

  /** Returns the zone label containing the given position, or null if outside all zones. */
  public static String getZone(Translation2d pos) {
    for (var entry : ZONE_MAP.entrySet()) {
      double[] z = entry.getValue();
      if (pos.getX() >= z[0]
          && pos.getX() <= z[0] + z[2]
          && pos.getY() >= z[1]
          && pos.getY() <= z[1] + z[3]) {
        return entry.getKey();
      }
    }
    return null;
  }

  /** Returns the center point of a zone. */
  public static Translation2d getZoneCenter(String label) {
    double[] z = ZONE_MAP.get(label);
    return new Translation2d(z[0] + z[2] / 2.0, z[1] + z[3] / 2.0);
  }

  // ---- BFS ----

  /** BFS shortest zone path from start to end label. Returns null if no path exists. */
  public static List<String> bfsZones(String startLabel, String endLabel) {
    if (startLabel.equals(endLabel)) return List.of(startLabel);

    Set<String> visited = new HashSet<>();
    visited.add(startLabel);
    Deque<List<String>> queue = new ArrayDeque<>();
    queue.add(new ArrayList<>(List.of(startLabel)));

    while (!queue.isEmpty()) {
      List<String> path = queue.poll();
      String current = path.get(path.size() - 1);
      if (current.equals(endLabel)) return path;

      for (String neighbor : ADJACENCY.getOrDefault(current, List.of())) {
        if (!visited.contains(neighbor)) {
          visited.add(neighbor);
          List<String> newPath = new ArrayList<>(path);
          newPath.add(neighbor);
          queue.add(newPath);
        }
      }
    }
    return null;
  }

  // ---- Repulsion simulation ----

  private static Translation2d computeRepulsionStep(
      Translation2d pos, Translation2d target, Translation2d vel) {
    // Attractor: pull toward target
    Translation2d direction = target.minus(pos);
    double distance = direction.getNorm();
    if (distance < 0.001) return vel;

    vel = vel.plus(direction.div(distance).times(ATTRACTOR_STRENGTH / distance));

    // Detractors: push away from each reactor
    Translation2d[] reactorCenters = {R1_CENTER, R2_CENTER};
    for (Translation2d center : reactorCenters) {
      Translation2d diff = pos.minus(center);
      double dx = Math.abs(diff.getX());
      double dy = Math.abs(diff.getY());

      if (Math.max(dx, dy) > R_HALF) continue;

      double distX = R_HALF - dx;
      double distY = R_HALF - dy;
      double forceX = 0, forceY = 0;

      if (distX < REPULSION_MARGIN) {
        double penetration = Math.max(REPULSION_MARGIN - distX, 0.001);
        forceX += Math.signum(diff.getX()) * REPULSION_STRENGTH * penetration / REPULSION_MARGIN;
        forceY +=
            Math.signum(diff.getY()) * REPULSION_STRENGTH * penetration / REPULSION_MARGIN * 0.5;
      }
      if (distY < REPULSION_MARGIN) {
        double penetration = Math.max(REPULSION_MARGIN - distY, 0.001);
        forceY += Math.signum(diff.getY()) * REPULSION_STRENGTH * penetration / REPULSION_MARGIN;
        forceX +=
            Math.signum(diff.getX()) * REPULSION_STRENGTH * penetration / REPULSION_MARGIN * 0.5;
      }

      double forceNorm = Math.hypot(forceX, forceY);
      if (forceNorm > 0) {
        vel = vel.plus(new Translation2d(forceX, forceY));
      }
    }

    // Clamp velocity
    double velNorm = vel.getNorm();
    if (velNorm > MAX_STEP) {
      vel = vel.times(MAX_STEP / velNorm);
    }

    return vel;
  }

  /** Simulate repulsion pathing from start toward target. Returns list of positions. */
  private static List<Translation2d> simulateRepulsion(Translation2d start, Translation2d target) {
    List<Translation2d> points = new ArrayList<>();
    Translation2d pos = start;
    Translation2d vel = Translation2d.kZero;
    points.add(pos);

    for (int i = 0; i < MAX_ITERATIONS; i++) {
      if (pos.getDistance(target) < WAYPOINT_THRESHOLD) break;

      vel = computeRepulsionStep(pos, target, vel);
      pos = pos.plus(vel);
      points.add(pos);
    }

    return points;
  }

  // ---- Public API ----

  /**
   * Generate a full path from start to end using zone BFS + repulsion. Returns a list of
   * Translation2d waypoints.
   */
  public static List<Translation2d> generatePath(Translation2d start, Translation2d end) {
    String startZone = getZone(start);
    String endZone = getZone(end);

    if (startZone == null || endZone == null) {
      return List.of(start, end);
    }

    List<String> zonePath = bfsZones(startZone, endZone);
    if (zonePath == null) {
      return List.of(start, end);
    }

    // Same zone — run repulsion directly
    if (zonePath.size() == 1) {
      return simulateRepulsion(start, end);
    }

    List<Translation2d> fullPath = new ArrayList<>();
    Translation2d currentStart = start;

    for (int idx = 1; idx < zonePath.size(); idx++) {
      Translation2d target;
      if (idx == zonePath.size() - 1) {
        target = end;
      } else {
        target = getZoneCenter(zonePath.get(idx));
      }

      List<Translation2d> leg = simulateRepulsion(currentStart, target);
      fullPath.addAll(leg);
      currentStart = leg.get(leg.size() - 1);
    }

    return fullPath;
  }

  /**
   * Simplify a path by keeping only points where direction changes beyond the given angle
   * tolerance (radians).
   */
  public static List<Translation2d> simplifyPath(List<Translation2d> path, double angleTolerance) {
    if (path.size() <= 2) return new ArrayList<>(path);

    List<Translation2d> simplified = new ArrayList<>();
    simplified.add(path.get(0));

    for (int i = 1; i < path.size() - 1; i++) {
      Translation2d d1 = path.get(i).minus(path.get(i - 1));
      Translation2d d2 = path.get(i + 1).minus(path.get(i));

      if (d1.getNorm() < 0.001 || d2.getNorm() < 0.001) continue;

      double cross = d1.getX() * d2.getY() - d1.getY() * d2.getX();
      double dot = d1.getX() * d2.getX() + d1.getY() * d2.getY();
      double angle = Math.abs(Math.atan2(cross, dot));

      if (angle > angleTolerance) {
        simplified.add(path.get(i));
      }
    }

    simplified.add(path.get(path.size() - 1));
    return simplified;
  }
}
