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

path = []
ax.set_title("Single Plot Example")
currentBotPos = np.array([0, 0])
currentBotPlot = None
currentBotVel = np.array([0, 0])
botMass = 1.0
maxVel = 10
running = False

attractors = [[[0, 0], 1000]]
detractors = [[[153, 116], -8, 75], [[360, 116], -8, 75]]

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

def on_key(event):
    global running, p1_dot, p2_dot, currentBotPlot
    if event.key == 'n':
        running = False
        return
    if event.key == 'c':
        # Remove all lines except the background image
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
    global currentBotPos, p1, p2, currentBotVel, attractors
    print("Start")
    currentBotPos = p1
    currentBotVel = [0, 0]
    currentBotPlot, = ax.plot(currentBotPos[0], currentBotPos[1], 'mo')
    count = 0
    attractors[0][0] = p2
    while running and (np.linalg.norm((currentBotPos - np.array(p2))) > 10) and count < 10000:
        print("HIGH")
        # if currentBotPlot:
        #     currentBotPlot.remove()
        global maxVel
        # currentBotVel = np.multiply(0.99, currentBotVel)
        dist = 0
        for i in attractors:
            direction = np.array(i[0]) - currentBotPos
            distance = np.linalg.norm(direction)
            currentBotVel += (direction / distance) * i[1] / distance

        for i in detractors:
            diff = currentBotPos - np.array(i[0])
            dx, dy = abs(diff[0]), abs(diff[1])
            half = i[2]
            if max(dx, dy) > half:
                continue
            margin = 200
            dist_x = half - dx
            dist_y = half - dy
            force = np.array([0.0, 0.0])
            # Distance from margin line inward (0 at margin, margin at wall)
            if dist_x < margin:
                penetration_x = max(margin - dist_x, 0.1)
                force[0] += np.sign(diff[0]) * abs(i[1]) * penetration_x / margin
                force[1] += np.sign(diff[1]) * abs(i[1]) * penetration_x / margin * 0.5
            if dist_y < margin:
                penetration_y = max(margin - dist_y, 0.1)
                force[1] += np.sign(diff[1]) * abs(i[1]) * penetration_y / margin
                force[0] += np.sign(diff[0]) * abs(i[1]) * penetration_y / margin * 0.5
            if np.linalg.norm(force) > 0:
                currentBotVel += force

        # Clamp once after all forces are summed
        currentBotVel = currentBotVel * min(1, maxVel / np.linalg.norm(currentBotVel))
        currentBotPos += currentBotVel

        currentBotPlot, = ax.plot(currentBotPos[0], currentBotPos[1], 'mo')
        fig.canvas.draw_idle()
        mp.pause(0.05)
        count += 1      


fig.canvas.mpl_connect('button_press_event', on_click)
fig.canvas.mpl_connect('key_press_event', on_key)

mp.show()


