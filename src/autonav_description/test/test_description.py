"""Static checks for autonav_description (no simulator needed)."""
import filecmp
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

PKG = Path(__file__).resolve().parent.parent
XACRO = PKG / 'urdf' / 'autonav_robot.urdf.xacro'


def _urdf(*args):
    out = subprocess.run(['xacro', str(XACRO), *args], check=True, capture_output=True, text=True)
    return ET.fromstring(out.stdout)


def test_urdf_has_expected_tree():
    robot = _urdf()
    links = {link.get('name') for link in robot.findall('link')}
    assert {'base_footprint', 'base_link', 'left_wheel_link', 'right_wheel_link',
            'caster_link', 'lidar_link', 'imu_link'} <= links

    parents = {j.find('child').get('link'): j.find('parent').get('link')
               for j in robot.findall('joint')}
    # Every link except the root has exactly one parent, and the root is base_footprint (REP 105).
    assert set(parents) == links - {'base_footprint'}
    for link in links - {'base_footprint'}:
        seen = set()
        while link != 'base_footprint':
            assert link not in seen, f'cycle at {link}'
            seen.add(link)
            link = parents[link]


def test_wheel_separation_error_is_applied_to_odometry_only():
    def separation(robot):
        return float(robot.find('.//plugin[@name="gz::sim::systems::DiffDrive"]/wheel_separation').text)

    def wheel_y(robot):
        joint = next(j for j in robot.findall('joint') if j.get('name') == 'left_wheel_joint')
        return float(joint.find('origin').get('xyz').split()[1])

    ideal, miscalibrated = _urdf('wheel_separation_error:=0.0'), _urdf('wheel_separation_error:=0.04')
    assert separation(ideal) == 2 * wheel_y(ideal)
    assert abs(separation(miscalibrated) - 1.04 * separation(ideal)) < 1e-9
    assert wheel_y(miscalibrated) == wheel_y(ideal)  # the physical robot is unchanged


def test_generated_world_and_map_are_up_to_date(tmp_path):
    subprocess.run([sys.executable, str(PKG / 'scripts' / 'generate_world.py'), '--out',
                    str(tmp_path)], check=True, capture_output=True)
    for rel in ('worlds/warehouse.sdf', 'maps/warehouse.pgm', 'maps/warehouse.yaml'):
        assert filecmp.cmp(tmp_path / rel, PKG / rel, shallow=False), \
            f'{rel} is stale: run scripts/generate_world.py'


def test_map_header_and_size():
    data = (PKG / 'maps' / 'warehouse.pgm').read_bytes()
    magic, size, maxval, pixels = data.split(b'\n', 3)
    width, height = map(int, size.split())
    assert magic == b'P5' and maxval == b'255'
    assert len(pixels) == width * height
    assert set(pixels) == {0, 205, 254}  # occupied, unknown, free
