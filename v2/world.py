"""Build a MuJoCo scene from a v1 grid building: walls extruded to 3D, N Crazyflie 2 quadrotors.

Drone model. Mass, inertia, thrust actuator and moment actuators come from the Crazyflie 2 model in
mujoco_menagerie (bitcraze_crazyflie_2, MIT license, copied visual meshes in assets/cf2). Two changes,
both stated in the README:
  * collision is one box (10 x 10 x 3 cm) instead of 32 convex meshes, to keep the sim fast;
  * the moment limit is set by MOMENT_MAX (see below) instead of menagerie's 1e-5 N m.
"""
import os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import sim as v1  # noqa: E402  (v1 building generator, unchanged)

CELL = 0.5        # metres per grid cell
WALL_H = 2.0      # wall height, metres
FLY_Z = 1.0       # commanded flight height
MASS = 0.027
J = np.array([2.3951e-5, 2.3951e-5, 3.2347e-5])
THRUST_MAX = 0.35
GEAR_M = 1e-5     # moment per unit ctrl, as in menagerie


def cell_xy(c):
    """Centre of grid cell (x, y) in metres."""
    return np.array([(c[0] + 0.5) * CELL, (c[1] + 0.5) * CELL])


def wall_boxes(b):
    """Merge wall cells into horizontal runs, one box per run."""
    boxes = []
    for y in range(b.H):
        x = 0
        while x < b.W:
            if b.wall[y, x]:
                x0 = x
                while x < b.W and b.wall[y, x]:
                    x += 1
                boxes.append((x0, y, x - x0))
            else:
                x += 1
    return boxes


def scene_xml(b, starts, moment_ctrl_max=1.0, timestep=0.002, targets=()):
    meshdir = os.path.join(HERE, 'assets', 'cf2')
    walls = []
    for k, (x0, y, n) in enumerate(wall_boxes(b)):
        cx, cy = (x0 + n / 2) * CELL, (y + 0.5) * CELL
        walls.append(f'<geom name="wall{k}" type="box" pos="{cx:.3f} {cy:.3f} {WALL_H/2}" '
                     f'size="{n*CELL/2:.3f} {CELL/2:.3f} {WALL_H/2}" material="wall"/>')
    for k, (tx, ty) in enumerate(targets):   # visual only (group 4): rays and collisions ignore them
        walls.append(f'<geom name="target{k}" type="cylinder" size="0.15 0.12" pos="{tx:.3f} {ty:.3f} 0.12" '
                     f'rgba="0.95 0.35 0.1 1" contype="0" conaffinity="0" group="4"/>')
    drones, acts = [], []
    for i, (sx, sy) in enumerate(starts):
        drones.append(f'''
    <body name="cf{i}" pos="{sx:.3f} {sy:.3f} 0.03">
      <freejoint name="cf{i}"/>
      <inertial pos="0 0 0" mass="{MASS}" diaginertia="{J[0]} {J[1]} {J[2]}"/>
      <geom class="vis" mesh="cf2_0" material="prop"/><geom class="vis" mesh="cf2_1" material="pcb"/>
      <geom class="vis" mesh="cf2_2" material="gold"/><geom class="vis" mesh="cf2_3" material="plastic"/>
      <geom class="vis" mesh="cf2_4" material="chrome"/><geom class="vis" mesh="cf2_5" material="frame"/>
      <geom class="vis" mesh="cf2_6" material="white"/>
      <geom name="cf{i}_col" type="box" size="0.05 0.05 0.015" pos="0 0 0.01" rgba="0 0 0 0" group="3"/>
      <site name="act{i}"/>
      <camera name="cam{i}" pos="0.03 0 0.01" xyaxes="0 -1 0 0 0 1" fovy="58.7"/>
    </body>''')
        m = moment_ctrl_max
        acts.append(f'''
    <motor ctrlrange="0 {THRUST_MAX}" gear="0 0 1 0 0 0" site="act{i}" name="thrust{i}"/>
    <motor ctrlrange="{-m} {m}" gear="0 0 0 -{GEAR_M} 0 0" site="act{i}" name="mx{i}"/>
    <motor ctrlrange="{-m} {m}" gear="0 0 0 0 -{GEAR_M} 0" site="act{i}" name="my{i}"/>
    <motor ctrlrange="{-m} {m}" gear="0 0 0 0 0 -{GEAR_M}" site="act{i}" name="mz{i}"/>''')
    return f'''<mujoco model="swarm">
  <compiler meshdir="{meshdir}" autolimits="true"/>
  <option timestep="{timestep}" integrator="RK4" density="1.225" viscosity="1.8e-5"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <default>
    <default class="vis"><geom type="mesh" contype="0" conaffinity="0" group="2"/></default>
  </default>
  <asset>
    <material name="prop" rgba="0.792 0.820 0.933 1"/><material name="pcb" rgba="0.109 0.184 0.0 1"/>
    <material name="gold" rgba="0.969 0.878 0.6 1"/><material name="plastic" rgba="0.631 0.659 0.678 1"/>
    <material name="chrome" rgba="0.898 0.898 0.898 1"/><material name="frame" rgba="0.102 0.102 0.102 1"/>
    <material name="white" rgba="1 1 1 1"/>
    <material name="wall" rgba="0.75 0.72 0.68 1"/>
    <texture name="grid" type="2d" builtin="checker" rgb1=".32 .34 .36" rgb2=".28 .30 .32" width="300" height="300"/>
    <material name="floor" texture="grid" texrepeat="40 40"/>
    <mesh file="cf2_0.obj"/><mesh file="cf2_1.obj"/><mesh file="cf2_2.obj"/><mesh file="cf2_3.obj"/>
    <mesh file="cf2_4.obj"/><mesh file="cf2_5.obj"/><mesh file="cf2_6.obj"/>
  </asset>
  <worldbody>
    <light pos="{b.W*CELL/2} {b.H*CELL/2} 12" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="{b.W*CELL} {b.H*CELL} 0.1" pos="{b.W*CELL/2} {b.H*CELL/2} 0" material="floor"/>
    {chr(10).join(walls)}
    {''.join(drones)}
  </worldbody>
  <actuator>{''.join(acts)}
  </actuator>
</mujoco>'''
