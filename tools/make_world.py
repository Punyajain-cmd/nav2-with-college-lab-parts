#!/usr/bin/env python3
"""Generates the Gazebo world (SDF) AND the matching Nav2 map (PGM+YAML) from ONE room definition,
so the sim map is exactly consistent with the simulated geometry. World frame == map frame."""
import os, numpy as np
ROOT = os.path.join(os.path.dirname(__file__), '..', 'src', 'uno_nav2_description')
W, H, T = 5.0, 4.0, 0.05          # room interior (m), wall thickness
OBST = [  # (cx, cy, sx, sy)  boxes 0.3 m tall
    (2.5, 2.0, 0.4, 0.4), (1.2, 3.0, 0.6, 0.3), (3.8, 1.0, 0.3, 0.6), (3.9, 3.1, 0.5, 0.5), (1.4, 1.6, 0.25, 0.25)]
RES = 0.05

def boxes():
    b = [(W / 2, -T / 2, W + 2 * T, T), (W / 2, H + T / 2, W + 2 * T, T), (-T / 2, H / 2, T, H), (W + T / 2, H / 2, T, H)]
    return b + OBST

def sdf():
    m = ''
    for i, (cx, cy, sx, sy) in enumerate(boxes()):
        g = f'<geometry><box><size>{sx} {sy} 0.3</size></box></geometry>'
        m += f'''<model name="b{i}"><static>true</static><pose>{cx} {cy} 0.15 0 0 0</pose><link name="l">
<collision name="c">{g}</collision><visual name="v">{g}<material><diffuse>0.6 0.6 0.65 1</diffuse></material></visual></link></model>\n'''
    return f'''<?xml version="1.0"?>
<sdf version="1.9"><world name="room">
<physics name="1ms" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><direction>-0.5 0.1 -0.9</direction></light>
<model name="ground"><static>true</static><link name="l">
<collision name="c"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
<visual name="v"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></visual></link></model>
{m}</world></sdf>
'''

def pgm():
    nx, ny = int(round((W + 0.4) / RES)), int(round((H + 0.4) / RES))
    ox, oy = -0.2, -0.2
    img = np.full((ny, nx), 254, np.uint8)
    for cx, cy, sx, sy in boxes():
        x0, x1 = int((cx - sx / 2 - ox) / RES), int(np.ceil((cx + sx / 2 - ox) / RES))
        y0, y1 = int((cy - sy / 2 - oy) / RES), int(np.ceil((cy + sy / 2 - oy) / RES))
        img[max(0, y0):y1, max(0, x0):x1] = 0
    img[:int((0 - T - oy) / RES)] = 205; img[int((H + T - oy) / RES):] = 205
    img[:, :int((0 - T - ox) / RES)] = 205; img[:, int((W + T - ox) / RES):] = 205
    img = img[::-1]  # PGM row 0 = top (max y)
    return nx, ny, ox, oy, img

if __name__ == '__main__':
    open(os.path.join(ROOT, 'worlds', 'room.sdf'), 'w').write(sdf())
    nx, ny, ox, oy, img = pgm()
    with open(os.path.join(ROOT, 'maps', 'room.pgm'), 'wb') as f:
        f.write(f'P5\n{nx} {ny}\n255\n'.encode()); f.write(img.tobytes())
    open(os.path.join(ROOT, 'maps', 'room.yaml'), 'w').write(
        f'image: room.pgm\nmode: trinary\nresolution: {RES}\norigin: [{ox}, {oy}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print('world + map written', nx, ny)
