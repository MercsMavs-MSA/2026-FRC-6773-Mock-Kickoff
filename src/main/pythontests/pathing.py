import matplotlib.pyplot as mp
import numpy as np
import os

script_dir = os.path.dirname(os.path.abspath(__file__))

fig, ax = mp.subplots(figsize=(8,5))
mp.imshow(mp.imread(os.path.join(script_dir, "stellarsurgefield.webp")))
p1_dot = None
p2_dot = None
p1 = None
p2 = None

ax.set_title("Pathing")
currentBotPos = np.array([0, 0])
currentBotPlot = None
currentBotVel = np.array([0, 0])
maxVel = 10
running = False

# Field and reactor geometry
field_w, field_h = 512, 235
r1_center = np.array([153, 116])
r2_center = np.array([360, 116])
r_half = 75

r1_left, r1_right = r1_center[0] - r_half, r1_center[0] + r_half
r2_left, r2_right = r2_center[0] - r_half, r2_center[0] + r_half
r_top = r1_center[1] - r_half  # both reactors same Y
r_bottom = r1_center[1] + r_half

# Zones: [x, y, width, height, label]
from matplotlib.patches import Rectangle
zones = [
    # Left of reactor 1 (top half)
    (0, r_top, r1_left, r1_center[1] - r_top, "L1T"),
    # Left of reactor 1 (bottom half)
    (0, r1_center[1], r1_left, r_bottom - r1_center[1], "L1B"),
    # Right of reactor 2 (top half)
    (r2_right, r_top, field_w - r2_right, r2_center[1] - r_top, "R2T"),
    # Right of reactor 2 (bottom half)
    (r2_right, r2_center[1], field_w - r2_right, r_bottom - r2_center[1], "R2B"),
    # Above reactor 1 (left/right)
    (r1_left, 0, r1_center[0] - r1_left, r_top, "T1L"),
    (r1_center[0], 0, r1_right - r1_center[0], r_top, "T1R"),
    # Below reactor 1 (left/right)
    (r1_left, r_bottom, r1_center[0] - r1_left, field_h - r_bottom, "B1L"),
    (r1_center[0], r_bottom, r1_right - r1_center[0], field_h - r_bottom, "B1R"),
    # Above reactor 2 (left/right)
    (r2_left, 0, r2_center[0] - r2_left, r_top, "T2L"),
    (r2_center[0], 0, r2_right - r2_center[0], r_top, "T2R"),
    # Below reactor 2 (left/right)
    (r2_left, r_bottom, r2_center[0] - r2_left, field_h - r_bottom, "B2L"),
    (r2_center[0], r_bottom, r2_right - r2_center[0], field_h - r_bottom, "B2R"),
    # Between reactors (top/bottom)
    (r1_right, r_top, r2_left - r1_right, r1_center[1] - r_top, "MIDT"),
    (r1_right, r1_center[1], r2_left - r1_right, r_bottom - r1_center[1], "MIDB"),
    # Above between reactors
    (r1_right, 0, r2_left - r1_right, r_top, "TMID"),
    # Below between reactors
    (r1_right, r_bottom, r2_left - r1_right, field_h - r_bottom, "BMID"),
    # Top-left corner
    (0, 0, r1_left, r_top, "CTL"),
    # Bottom-left corner
    (0, r_bottom, r1_left, field_h - r_bottom, "CBL"),
    # Top-right corner
    (r2_right, 0, field_w - r2_right, r_top, "CTR"),
    # Bottom-right corner
    (r2_right, r_bottom, field_w - r2_right, field_h - r_bottom, "CBR"),
]

zone_map = {}  # label -> (x, y, w, h)
for x, y, w, h, label in zones:
    zone_map[label] = (x, y, w, h)
    rect = Rectangle((x, y), w, h, linewidth=1, edgecolor='red', facecolor='none', linestyle='--')
    ax.add_patch(rect)
    ax.text(x + w/2, y + h/2, label, color='red', fontsize=6, ha='center', va='center')

# Build adjacency graph: two zones are neighbors if they share an edge
def shares_edge(a, b):
    ax1, ay1, aw, ah = a
    bx1, by1, bw, bh = b
    ax2, ay2 = ax1 + aw, ay1 + ah
    bx2, by2 = bx1 + bw, by1 + bh
    # Shared vertical edge (one's right == other's left) with Y overlap
    if abs(ax2 - bx1) < 1 or abs(bx2 - ax1) < 1:
        overlap = min(ay2, by2) - max(ay1, by1)
        if overlap > 0:
            return True
    # Shared horizontal edge (one's bottom == other's top) with X overlap
    if abs(ay2 - by1) < 1 or abs(by2 - ay1) < 1:
        overlap = min(ax2, bx2) - max(ax1, bx1)
        if overlap > 0:
            return True
    return False

adjacency = {label: [] for label in zone_map}
labels = list(zone_map.keys())
for i in range(len(labels)):
    for j in range(i + 1, len(labels)):
        if shares_edge(zone_map[labels[i]], zone_map[labels[j]]):
            adjacency[labels[i]].append(labels[j])
            adjacency[labels[j]].append(labels[i])

def get_zone(pos):
    """Return which zone a point is in, or None."""
    for label, (x, y, w, h) in zone_map.items():
        if x <= pos[0] <= x + w and y <= pos[1] <= y + h:
            return label
    return None

def bfs_zones(start_label, end_label):
    """BFS shortest path between two zone labels."""
    from collections import deque
    visited = {start_label}
    queue = deque([(start_label, [start_label])])
    while queue:
        current, path = queue.popleft()
        if current == end_label:
            return path
        for neighbor in adjacency[current]:
            if neighbor not in visited:
                visited.add(neighbor)
                queue.append((neighbor, path + [neighbor]))
    return None

def zone_center(label):
    """Return the center point of a zone."""
    x, y, w, h = zone_map[label]
    return np.array([x + w/2, y + h/2])

def on_click(event):
    global p1_dot, p2_dot, p1, p2
    if event.button == 1:
        if p1_dot:
            p1_dot.remove()
        p1 = np.array([event.xdata, event.ydata])
        p1_dot, = ax.plot(event.xdata, event.ydata, 'ro')
        print(f"p1: ({event.xdata}, {event.ydata})")
    if event.button == 3:
        if p2_dot:
            p2_dot.remove()
        p2 = np.array([event.xdata, event.ydata])
        p2_dot, = ax.plot(event.xdata, event.ydata, 'bo')
        print(f"p2: ({event.xdata}, {event.ydata})")
    fig.canvas.draw_idle()

# Detractors (reactors)
detractors = [[r1_center, 8, r_half], [r2_center, 8, r_half]]

def run_repulsion(start, target, threshold=10):
    """Run repulsion pathing from start toward target, returns when close enough or stopped."""
    global currentBotPos, currentBotVel, currentBotPlot, running
    currentBotPos = start.copy()
    currentBotVel = np.array([0.0, 0.0])
    count = 0

    while running and np.linalg.norm(currentBotPos - target) > threshold and count < 10000:
        # Attractor: pull toward target
        direction = target - currentBotPos
        distance = np.linalg.norm(direction)
        currentBotVel += (direction / distance) * 1000 / distance

        # Detractors: push away from reactors
        for d in detractors:
            diff = currentBotPos - np.array(d[0])
            dx, dy = abs(diff[0]), abs(diff[1])
            half = d[2]
            if max(dx, dy) > half:
                continue
            margin = 200
            dist_x = half - dx
            dist_y = half - dy
            force = np.array([0.0, 0.0])
            strength = d[1]
            if dist_x < margin:
                penetration_x = max(margin - dist_x, 0.1)
                force[0] += np.sign(diff[0]) * strength * penetration_x / margin
                force[1] += np.sign(diff[1]) * strength * penetration_x / margin * 0.5
            if dist_y < margin:
                penetration_y = max(margin - dist_y, 0.1)
                force[1] += np.sign(diff[1]) * strength * penetration_y / margin
                force[0] += np.sign(diff[0]) * strength * penetration_y / margin * 0.5
            if np.linalg.norm(force) > 0:
                currentBotVel += force

        # Clamp velocity
        currentBotVel = currentBotVel * min(1, maxVel / np.linalg.norm(currentBotVel))
        currentBotPos += currentBotVel

        currentBotPlot, = ax.plot(currentBotPos[0], currentBotPos[1], 'mo')
        fig.canvas.draw_idle()
        mp.pause(0.05)
        count += 1

def on_key(event):
    global running, p1_dot, p2_dot, currentBotPlot
    if event.key == 'n':
        running = False
        return
    if event.key == 'c':
        for line in ax.lines[:]:
            line.remove()
        p1_dot = None
        p2_dot = None
        currentBotPlot = None
        fig.canvas.draw_idle()
        return
    if event.key != 'e':
        return
    running = True
    global currentBotPos, p1, p2, currentBotVel, maxVel

    start_zone = get_zone(p1)
    end_zone = get_zone(p2)
    if start_zone is None or end_zone is None:
        print("p1 or p2 is not in a zone!")
        return

    path = bfs_zones(start_zone, end_zone)
    if path is None:
        print("No path found!")
        return

    print(f"Zone path: {' -> '.join(path)}")

    # Build waypoints: center of each next zone, except final leg goes to p2
    current_start = p1.copy()
    for idx in range(1, len(path)):
        if idx == len(path) - 1:
            target = p2.copy()
        else:
            target = zone_center(path[idx])
        print(f"  Leg {idx}: -> {path[idx]} (target: {target})")
        run_repulsion(current_start, target)
        if not running:
            break
        current_start = currentBotPos.copy()

    print("Done!")


fig.canvas.mpl_connect('button_press_event', on_click)
fig.canvas.mpl_connect('key_press_event', on_key)

mp.show()
