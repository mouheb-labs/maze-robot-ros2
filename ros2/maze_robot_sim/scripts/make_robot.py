#!/usr/bin/env python3
"""Write the Gazebo model of the maze robot. Sizes come from the SolidWorks CAD.

Usage: make_robot.py > model.sdf
"""

# From the CAD (metres)
BODY = 0.150          # length and width
BODY_H = 0.100
BODY_BOTTOM = 0.0085  # gap under the body
WHEEL_R = 0.034
WHEEL_W = 0.0318
WHEEL_Y = 0.088       # centre of a wheel from the centre of the robot
CASTER_X = 0.050
FRONT_SENSOR_Z = 0.0505
# Estimated, not in the CAD file
SIDE_SENSOR_Z = 0.080
BODY_MASS = 1.0
WHEEL_MASS = 0.05

WOOD = '0.62 0.42 0.27 1'
DARK = '0.27 0.16 0.09 1'
SILVER = '0.75 0.75 0.78 1'
RUBBER = '0.12 0.12 0.13 1'
RIM = '0.45 0.5 0.6 1'


def material(color):
    return f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse><specular>0.1 0.1 0.1 1</specular></material>'


def box(name, x, y, z, sx, sy, sz, color):
    return (f'<visual name="{name}"><pose>{x} {y} {z} 0 0 0</pose><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
            f'{material(color)}</visual>\n')


def sonar(name, x, y, z, yaw):
    """One HC-SR04: two silver cylinders, and a lidar limited to a 30 degree cone."""
    import math
    eyes = ''
    for k, side in enumerate((-0.013, 0.013)):
        ex, ey = x - side * math.sin(yaw), y + side * math.cos(yaw)
        eyes += (f'<visual name="{name}_eye{k}"><pose>{ex:.4f} {ey:.4f} {z} 0 1.5708 {yaw}</pose><geometry><cylinder><radius>0.008</radius>'
                 f'<length>0.012</length></cylinder></geometry>{material(SILVER)}</visual>\n')
    # The sensor sits just outside the panel, so it does not see the robot itself.
    sx, sy = x + 0.007 * math.cos(yaw), y + 0.007 * math.sin(yaw)
    return eyes + f'''<sensor name="{name}" type="gpu_lidar">
  <pose>{sx:.4f} {sy:.4f} {z} 0 0 {yaw}</pose><topic>/ultrasonic/{name}</topic><update_rate>20</update_rate>
  <lidar><scan><horizontal><samples>9</samples><min_angle>-0.2618</min_angle><max_angle>0.2618</max_angle></horizontal></scan>
  <range><min>0.01</min><max>1.0</max></range><noise><type>gaussian</type><mean>0</mean><stddev>0.003</stddev></noise></lidar>
  <always_on>true</always_on>
</sensor>
'''


def contact(name, collision):
    return f'<sensor name="{name}" type="contact"><always_on>true</always_on><update_rate>50</update_rate><contact><collision>{collision}</collision><topic>/contacts</topic></contact></sensor>\n'


def wheel(side, y):
    ixx = WHEEL_MASS / 12 * (3 * WHEEL_R ** 2 + WHEEL_W ** 2)
    iyy = WHEEL_MASS * WHEEL_R ** 2 / 2
    pose = '<pose>0 0 0 1.5708 0 0</pose>'
    spokes = ''.join(f'<visual name="spoke{k}"><pose>0 0 0 0 {k * 1.0472:.4f} 0</pose><geometry><box><size>0.044 {WHEEL_W + 0.001} 0.004</size></box></geometry>{material(RUBBER)}</visual>'
                     for k in range(3))
    return f'''<link name="{side}_wheel"><pose>0 {y} {WHEEL_R} 0 0 0</pose>
<inertial><mass>{WHEEL_MASS}</mass><inertia><ixx>{ixx:.3e}</ixx><iyy>{iyy:.3e}</iyy><izz>{ixx:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
<collision name="{side}_wheel_collision">{pose}<geometry><cylinder><radius>{WHEEL_R}</radius><length>{WHEEL_W}</length></cylinder></geometry>
<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
<visual name="tyre">{pose}<geometry><cylinder><radius>{WHEEL_R}</radius><length>{WHEEL_W - 0.001}</length></cylinder></geometry>{material(RUBBER)}</visual>
<visual name="rim">{pose}<geometry><cylinder><radius>0.023</radius><length>{WHEEL_W}</length></cylinder></geometry>{material(RIM)}</visual>
{spokes}
{contact(side + '_wheel_contact', side + '_wheel_collision')}</link>
<joint name="{side}_wheel_joint" type="revolute"><parent>body</parent><child>{side}_wheel</child><axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>
'''


def main():
    z = BODY_BOTTOM + BODY_H / 2
    top = BODY_BOTTOM + BODY_H
    half = BODY / 2
    ixx = BODY_MASS / 12 * (BODY ** 2 + BODY_H ** 2)
    izz = BODY_MASS / 6 * BODY ** 2
    r = 0.008
    casters = ''.join(f'''<collision name="caster{k}_collision"><pose>{x} 0 {r + 0.0003} 0 0 0</pose><geometry><sphere><radius>{r}</radius></sphere></geometry>
<surface><friction><ode><mu>0.0</mu><mu2>0.0</mu2></ode></friction></surface></collision>
<visual name="caster{k}"><pose>{x} 0 {r + 0.0003} 0 0 0</pose><geometry><sphere><radius>{r}</radius></sphere></geometry>{material(SILVER)}</visual>
''' for k, x in enumerate((CASTER_X, -CASTER_X)))
    body = (box('panels', 0, 0, z, BODY, BODY, BODY_H, WOOD)
            + box('roof', 0, 0, top, BODY, BODY, 0.002, DARK)
            + box('front_mark', half - 0.012, 0, top + 0.001, 0.012, 0.05, 0.002, '0.9 0.5 0.1 1'))
    sensors = (sonar('front', half, 0, FRONT_SENSOR_Z, 0) + sonar('left', 0, half, SIDE_SENSOR_Z, 1.5708)
               + sonar('right', 0, -half, SIDE_SENSOR_Z, -1.5708) + sonar('back', -half, 0, FRONT_SENSOR_Z, 3.1416))
    print(f'''<?xml version="1.0"?>
<!-- Made by scripts/make_robot.py from the CAD dimensions. -->
<sdf version="1.10">
<model name="maze_robot">
<link name="body">
<inertial><pose>0 0 0.04 0 0 0</pose><mass>{BODY_MASS}</mass><inertia><ixx>{ixx:.3e}</ixx><iyy>{ixx:.3e}</iyy><izz>{izz:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
<collision name="body_collision"><pose>0 0 {z} 0 0 0</pose><geometry><box><size>{BODY} {BODY} {BODY_H}</size></box></geometry></collision>
{body}{casters}{sensors}{contact('body_contact', 'body_collision')}</link>
{wheel('left', WHEEL_Y)}{wheel('right', -WHEEL_Y)}
<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
<left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>
<wheel_separation>{2 * WHEEL_Y}</wheel_separation><wheel_radius>{WHEEL_R}</wheel_radius>
<topic>/cmd_vel</topic><odom_topic>/odom</odom_topic>
<max_linear_acceleration>1.5</max_linear_acceleration><min_linear_acceleration>-1.5</min_linear_acceleration>
<max_angular_acceleration>15</max_angular_acceleration><min_angular_acceleration>-15</min_angular_acceleration>
</plugin>
<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
<odom_topic>/ground_truth</odom_topic><odom_frame>world</odom_frame><robot_base_frame>maze_robot</robot_base_frame><odom_publish_frequency>20</odom_publish_frequency>
</plugin>
</model>
</sdf>''')


if __name__ == '__main__':
    main()
