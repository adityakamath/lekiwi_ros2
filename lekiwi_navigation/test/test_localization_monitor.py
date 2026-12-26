"""The verdict of localization_monitor_node, without a running ROS graph."""

from geometry_msgs.msg import Transform
from lekiwi_navigation.localization_monitor_node import scan_fit, Tracker, walls
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan


def room():
    """Return a 4 m map with one wall 1 m ahead of the origin."""
    grid = OccupancyGrid()
    grid.info.resolution = 0.1
    grid.info.width = grid.info.height = 40
    grid.info.origin.position.x = grid.info.origin.position.y = -2.0
    grid.data = [100 if i % 40 == 30 else 0 for i in range(1600)]
    return grid


def test_scan_on_the_wall_fits_and_a_shifted_pose_does_not():
    grid, scan = room(), LaserScan(
        angle_increment=0.1, range_min=0.02, range_max=12.0, ranges=[1.05, 1.06, float('inf')])
    here, there = Transform(), Transform()
    there.translation.x = -0.8
    assert scan_fit(walls(grid), grid.info, scan, here) == 1.0
    assert scan_fit(walls(grid), grid.info, scan, there) == 0.0
    assert scan_fit(walls(grid), grid.info, LaserScan(), here) is None


def test_one_bad_scan_does_not_lose_the_robot():
    track = Tracker()
    assert track(1.0, 10.0) == 'localizing'
    assert track(1.0, 11.1) == 'localized'
    assert track(0.0, 11.2) == 'localized'
    assert track(0.0, 14.3) == 'lost'
