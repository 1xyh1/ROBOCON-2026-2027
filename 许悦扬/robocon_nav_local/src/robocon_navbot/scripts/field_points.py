"""场地名义几何与坐标换算，数据取自仓库根目录《函数封装.txt》。

名义坐标以中央基座中心为 (0,0)，单位 mm，沿用《函数封装.txt》表格。
当前 Gazebo 世界与 ROS 地图中红方位于 y<0（TransferPlatform_R 在 (1.3,-3.5)），
与名义表 Y 向相反，故 MAP_Y_SIGN=-1.0；偏航角为镜像关系 yaw_map=-yaw_nominal。
若日后重建镜像场地，只需把 MAP_Y_SIGN 改回 +1.0。
调用方传入的 observed_pose / dock_pose 一律为 ROS map 系 (x_m, y_m, yaw_rad)。
"""
import math

MM = 0.001
MAP_Y_SIGN = -1.0

Z_GROUND = 0.02
Z_RAMP = 0.30
Z_L1 = 0.62
Z_L2 = 0.92

TOWERS = {
    'L1_1': (-2700, 2700, 600, 'red'),
    'L1_2': (2700, 2700, 600, 'red'),
    'L1_3': (-2700, 0, 600, 'public'),
    'L1_4': (2700, 0, 600, 'public'),
    'L1_5': (-2700, -2700, 600, 'blue'),
    'L1_6': (2700, -2700, 600, 'blue'),
    'L2_1': (-1250, 1250, 900, 'public'),
    'L2_2': (1250, 1250, 900, 'public'),
    'L2_3': (-1250, -1250, 900, 'public'),
    'L2_4': (1250, -1250, 900, 'public'),
}

POINTS = {
    'RED_START_OUTER': (5150, 5150, 0),
    'RED_START_INNER': (5150, 4350, 0),
    'BLUE_START_OUTER': (5150, -5150, 0),
    'BLUE_START_INNER': (5150, -4350, 0),
    'TRANSFER_RED': (1300, 3500, 600),
    'TRANSFER_BLUE': (1300, -3500, 600),
    'RED_RETRY_L1': (-2600, 1830, 600),
    'BLUE_RETRY_L1': (-2600, -1830, 600),
    'CENTER': (0, 0, 900),
    'STONE_SOURCE': (-4250, 0, 0),
}

WAYPOINTS = {
    'START_EXIT': {'red': (4200, 4270, 0), 'blue': (4200, -4270, 0)},
    'RAMP_LANE_ENTRY': {'red': (3650, 4550, 0), 'blue': (3650, -4550, 0)},
    'RAMP_LANE': {'red': (-3350, 4550, 0), 'blue': (-3350, -4550, 0)},
    'RAMP_ALIGN': {'red': (-3350, 3500, 0), 'blue': (-3350, -3500, 0)},
    'RAMP_CENTERLINE': {'red': (-2950, 3500, 0), 'blue': (-2950, -3500, 0)},
    'RAMP_GROUND': {'red': (-2700, 3500, 0), 'blue': (-2700, -3500, 0)},
    'RAMP_SWITCH': {'red': (-525, 3500, 375), 'blue': (-525, -3500, 375)},
    'STAIRS_GROUND': {'red': (2550, 3500, 0), 'blue': (2550, -3500, 0)},
    'TRANSFER': {'red': (1300, 3500, 600), 'blue': (1300, -3500, 600)},
    'L1_ENTRY': {'red': (1300, 2400, 600), 'blue': (1300, -2400, 600)},
    'L2_APPROACH': {'red': (350, 2580, 651), 'blue': (350, -2580, 651)},
    'L2_INSIDE': {'red': (350, 960, 900), 'blue': (350, -960, 900)},
}


def nominal_to_map(x_mm, y_mm, yaw_rad=None):
    if yaw_rad is None:
        return (x_mm * MM, MAP_Y_SIGN * y_mm * MM)
    x, y = nominal_to_map(x_mm, y_mm)
    return (x, y, MAP_Y_SIGN * yaw_rad)


def map_to_nominal(x_m, y_m, yaw_rad=None):
    if yaw_rad is None:
        return (x_m / MM, MAP_Y_SIGN * y_m / MM)
    x, y = map_to_nominal(x_m, y_m)
    return (x, y, MAP_Y_SIGN * yaw_rad)


def tower_map(tower_id):
    x, y, z_mm, _ = TOWERS[tower_id]
    return (x * MM, MAP_Y_SIGN * y * MM, z_mm * MM)


def tower_owner(tower_id):
    return TOWERS[tower_id][3]


def point_map(name):
    x, y, z_mm = POINTS[name]
    return (x * MM, MAP_Y_SIGN * y * MM, z_mm * MM)


def waypoint_map(team, name):
    x, y, z_mm = WAYPOINTS[name][team]
    return (x * MM, MAP_Y_SIGN * y * MM, z_mm * MM)


def dock_map(x_mm, y_mm, distance_mm=600):
    if x_mm == 0:
        dx, dy, yaw = distance_mm, y_mm, math.pi
    else:
        s = 1.0 if x_mm > 0 else -1.0
        dx, dy = x_mm - s * distance_mm, y_mm
        yaw = 0.0 if s > 0 else math.pi
    return nominal_to_map(dx, dy, yaw)


def point_dock(name, distance_mm=600):
    x, y, _ = POINTS[name]
    if name.startswith('TRANSFER_'):
        # Face the material while keeping the car inside the transfer opening.
        return nominal_to_map(x, math.copysign(3320, y), math.copysign(math.pi/2, y))
    return dock_map(x, y, distance_mm)


def default_tower_dock(tower_id, distance_mm=600, team='red'):
    x, y, _, _ = TOWERS[tower_id]
    if tower_id in ('L1_3', 'L1_4'):
        dx, dy = math.copysign(2550, x), distance_mm if team == 'red' else -distance_mm
    else:
        dx = x-math.copysign(distance_mm, x)
        limit = 1060 if tower_id.startswith('L2') else 2500
        dy = max(-limit,min(limit,y))
    return nominal_to_map(dx,dy,math.atan2(y-dy,x-dx))


def resolve_target(team, target_id):
    if target_id in TOWERS:
        return tower_map(target_id)
    if target_id in POINTS:
        return point_map(target_id)
    if target_id in WAYPOINTS:
        return waypoint_map(team, target_id)
    raise KeyError(f'Unknown target id: {target_id}')
