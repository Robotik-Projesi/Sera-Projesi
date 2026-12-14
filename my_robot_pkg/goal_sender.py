"""Robotu kayitli haritada sirayla birden fazla hedefe gonderir.

nav2_simple_commander.BasicNavigator kullanir: Nav2'nin aktif olmasini bekler,
her hedefi NavigateToPose ile gonderir, bitisini takip eder ve sonucu
(BASARILI / IPTAL / BASARISIZ) ekrana yazar.

Hedefler config/goals.yaml dosyasindan okunur (dunya koordinati), map
cercevesine cevrilir.

Calistirma (navigation.launch.py acik ve robot konumlanmisken):
    ros2 run my_robot_pkg goal_sender
    ros2 run my_robot_pkg goal_sender --ros-args -p goals_file:=/tam/yol/goals.yaml
    ros2 run my_robot_pkg goal_sender --ros-args -p set_initial_pose:=true
"""

import math
import os
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.parameter import Parameter
import yaml


SONUC_METNI = {
    TaskResult.SUCCEEDED: 'BASARILI',
    TaskResult.CANCELED: 'IPTAL',
    TaskResult.FAILED: 'BASARISIZ',
    TaskResult.UNKNOWN: 'BILINMIYOR',
}


def world_to_map(x, y, yaw, origin):
    """Dunya (Gazebo) koordinatini map cercevesine cevir.

    origin = [ox, oy, oyaw]: map cercevesinin orijininin dunyadaki pozu
    (haritalamanin basladigi spawn pozu).
    """
    ox, oy, oyaw = origin
    dx, dy = x - ox, y - oy
    c, s = math.cos(-oyaw), math.sin(-oyaw)
    return c * dx - s * dy, s * dx + c * dy, yaw - oyaw


def make_pose(nav, x, y, yaw):
    """Map cercevesinde PoseStamped olustur."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def wait_for_localization(nav):
    """Bekle: AMCL'den poz gelene kadar; kendi baslangic pozunu YAYINLAMA.

    BasicNavigator.waitUntilNav2Active(localizer='amcl') amcl_pose gelene kadar
    surekli kendi initial_pose'unu (varsayilan 0,0,0) yayinlar. Bu, RViz'de
    2D Pose Estimate ile verilen pozu ve yanlis baslangic testini ezer.
    """
    while rclpy.ok() and not nav.initial_pose_received:
        nav.info('AMCL pozu bekleniyor (RViz > 2D Pose Estimate ile verin)...')
        rclpy.spin_once(nav, timeout_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    nav = BasicNavigator(node_name='goal_sender')
    nav.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

    default_goals = os.path.join(
        get_package_share_directory('my_robot_pkg'), 'config', 'goals.yaml')
    goals_file = nav.declare_parameter('goals_file', default_goals).value
    set_initial = nav.declare_parameter('set_initial_pose', False).value
    goal_timeout = nav.declare_parameter('goal_timeout', 240.0).value
    stop_on_failure = nav.declare_parameter('stop_on_failure', False).value

    with open(goals_file, 'r', encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    origin = cfg.get('map_origin_in_world', [0.0, 0.0, 0.0])
    goals = cfg['goals']
    nav.info(f'{len(goals)} hedef okundu: {goals_file}')

    if set_initial:
        ix, iy, iyaw = cfg.get('initial_pose', [0.0, 0.0, 0.0])
        nav.setInitialPose(make_pose(nav, ix, iy, iyaw))
        nav.waitUntilNav2Active()  # amcl_pose gelene kadar bu pozu yayinlar
    else:
        wait_for_localization(nav)
        # 'robot_localization' secenegi AMCL'ye poz yayinlamayi atlar;
        # yalnizca bt_navigator'in aktif olmasini bekler.
        nav.waitUntilNav2Active(localizer='robot_localization')

    sonuclar = []
    for i, g in enumerate(goals, start=1):
        name = g.get('name', f'hedef_{i}')
        mx, my, myaw = world_to_map(g['x'], g['y'], g.get('yaw', 0.0), origin)
        nav.info(f'[{i}/{len(goals)}] {name}: dunya ({g["x"]:.2f}, {g["y"]:.2f}) '
                 f'-> map ({mx:.2f}, {my:.2f}, yaw {myaw:.2f})')

        start = time.monotonic()
        if nav.goToPose(make_pose(nav, mx, my, myaw)) is None:
            sonuclar.append((name, 'REDDEDILDI', 0.0))
            if stop_on_failure:
                break
            continue

        last_log = 0.0
        timed_out = False
        while not nav.isTaskComplete():
            elapsed = time.monotonic() - start
            fb = nav.getFeedback()
            if fb is not None and elapsed - last_log >= 2.0:
                last_log = elapsed
                nav.info(f'    kalan mesafe {fb.distance_remaining:.2f} m, '
                         f'kurtarma sayisi {fb.number_of_recoveries}')
            if elapsed > goal_timeout:
                nav.warn(f'    {goal_timeout:.0f} s asildi, hedef iptal ediliyor')
                nav.cancelTask()
                timed_out = True
                break

        # cancelTask() onceki durumu sildigi icin sonuc burada elle yaziliyor
        result = TaskResult.CANCELED if timed_out else nav.getResult()
        sure = time.monotonic() - start
        metin = SONUC_METNI.get(result, str(result))
        if result != TaskResult.SUCCEEDED:
            code, msg = nav.getTaskError()
            if code or msg:
                metin += f' (hata {code}: {msg})'
        nav.info(f'[{i}/{len(goals)}] {name}: {metin}, {sure:.1f} s')
        sonuclar.append((name, metin, sure))
        if result != TaskResult.SUCCEEDED and stop_on_failure:
            break

    nav.info('===== Ozet =====')
    for name, metin, sure in sonuclar:
        nav.info(f'  {name:<20} {metin:<12} {sure:6.1f} s')

    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
