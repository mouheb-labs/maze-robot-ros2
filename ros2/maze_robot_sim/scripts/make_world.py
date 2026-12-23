#!/usr/bin/env python3
"""Turn a text maze into a Gazebo world.

Usage: make_world.py maze.txt > maze.sdf
"""
import sys

CELL = 0.40    # metres between two parallel walls
WALL = 0.012   # wall thickness
HEIGHT = 0.15  # wall height

HEADER = '''<?xml version="1.0"?>
<!-- Made by scripts/make_world.py. Change the text maze, not this file. -->
<sdf version="1.10">
  <world name="maze">
    <physics name="fast" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <gui>
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <ambient_light>0.5 0.5 0.5</ambient_light>
        <background_color>0.75 0.82 0.9</background_color>
        <camera_pose>{cx} {cam_y} {cam_z} 0 1.05 1.5708</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager">
        <gz-gui><property key="resizable" type="bool">false</property><property key="width" type="double">5</property><property key="height" type="double">5</property><property key="state" type="string">floating</property><property key="showTitleBar" type="bool">false</property></gz-gui>
      </plugin>
      <plugin filename="InteractiveViewControl" name="Interactive view control">
        <gz-gui><property key="resizable" type="bool">false</property><property key="width" type="double">5</property><property key="height" type="double">5</property><property key="state" type="string">floating</property><property key="showTitleBar" type="bool">false</property></gz-gui>
      </plugin>
      <plugin filename="WorldControl" name="World control">
        <gz-gui><title>World control</title><property type="bool" key="showTitleBar">false</property><property type="bool" key="resizable">false</property><property type="double" key="height">72</property><property type="double" key="z">1</property><property type="string" key="state">floating</property><anchors target="3D View"><line own="left" target="left"/><line own="bottom" target="bottom"/></anchors></gz-gui>
        <play_pause>true</play_pause><step>true</step><start_paused>false</start_paused>
      </plugin>
    </gui>
    <light type="directional" name="sun">
      <pose>0 0 10 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.9</direction>
    </light>
    <model name="floor">
      <static>true</static>
      <link name="link">
        <collision name="floor_collision"><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
          <material><ambient>0.85 0.83 0.78 1</ambient><diffuse>0.85 0.83 0.78 1</diffuse></material></visual>
      </link>
    </model>
    <model name="maze_walls">
      <static>true</static>
      <link name="link">'''

BOX = '''
        <collision name="wall_{i}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose><geometry><box><size>{sx:.3f} {sy:.3f} {h}</size></box></geometry></collision>
        <visual name="wall_{i}_visual"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose><geometry><box><size>{sx:.3f} {sy:.3f} {h}</size></box></geometry>
          <material><ambient>0.9 0.35 0.15 1</ambient><diffuse>0.9 0.35 0.15 1</diffuse></material></visual>'''

FOOTER = '''
      </link>
    </model>
  </world>
</sdf>'''


def main():
    with open(sys.argv[1]) as f:
        grid = [line.rstrip('\n') for line in f if line.strip()]
    n = len(grid)
    size = (n - 1) * CELL / 2
    out = [HEADER.replace('{cx}', f'{size / 2:.2f}').replace('{cam_y}', f'{-size * 0.18:.2f}')
           .replace('{cam_z}', f'{size * 1.2:.2f}')]
    i = 0
    for r, row in enumerate(grid):
        for c, ch in enumerate(row):
            if ch != '#' or r % 2 == c % 2:
                continue
            along_x = r % 2 == 0
            out.append(BOX.format(i=i, x=c * CELL / 2, y=(n - 1 - r) * CELL / 2, z=HEIGHT / 2, h=HEIGHT,
                                  sx=CELL + WALL if along_x else WALL, sy=WALL if along_x else CELL + WALL))
            i += 1
    out.append(FOOTER)
    print(''.join(out))


if __name__ == '__main__':
    main()
