import gz.math7  # noqa: F401 (to convert types returned by gz.sim8)
from gz.sim8 import Link, Model, TestFixture, World, world_entity
import pytest

MASS = 2.0
DT = 0.001
STEPS = 10
# Force between coaxial dipole moments at a distance: 3 * mu_0 * m_1 * m_2 / (2 * pi * r^4)
MOMENT = 1000.0


def attraction(distance):
    return 6e-7 * MOMENT ** 2 / distance ** 4


def link(name, pose='0 0 0 0 0 0'):
    return f'''
      <link name="{name}">
        <pose>{pose}</pose>
        <inertial>
          <mass>{MASS}</mass>
          <inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia>
        </inertial>
      </link>'''


def simulate(tmp_path, models):
    """Run a world without gravity and contacts, and return the linear velocities of the links."""
    world_file = tmp_path / 'test.sdf'
    world_file.write_text(f'''<?xml version="1.0"?>
      <sdf version="1.9">
        <world name="test">
          <gravity>0 0 0</gravity>
          <physics name="1ms" type="ignored"><max_step_size>{DT}</max_step_size></physics>
          <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
          {models}
        </world>
      </sdf>''')
    links = {}
    velocities = {}

    def pre_update(info, ecm):
        if links:
            return
        for model in map(Model, World(world_entity(ecm)).models(ecm)):
            for link in map(Link, model.links(ecm)):
                link.enable_velocity_checks(ecm, True)
                links[f'{model.name(ecm)}::{link.name(ecm)}'] = link

    def post_update(info, ecm):
        for name, link in links.items():
            velocities[name] = link.world_linear_velocity(ecm)

    fixture = TestFixture(str(world_file))
    fixture.on_pre_update(pre_update)
    fixture.on_post_update(post_update)
    fixture.finalize()
    fixture.server().run(True, STEPS, False)
    return velocities


def test_magnets_in_different_models(tmp_path):
    # names of the links are the same on purpose
    velocities = simulate(tmp_path, ''.join(f'''
      <model name="{name}">
        <pose>0 0 {z} 0 0 0</pose>
        {link('magnet')}
        <plugin filename="storm_gazebo_dipole_magnet" name="storm_gazebo_magnet::DipoleMagnet">
          <bodyName>magnet</bodyName>
          <dipole_moment>0 0 {MOMENT}</dipole_moment>
          <calculate>{calculate}</calculate>
        </plugin>
      </model>''' for name, z, calculate in (('lower', 0, 'true'), ('upper', 0.5, 'false'))))
    speed = attraction(0.5) / MASS * STEPS * DT
    assert velocities['lower::magnet'].z() == pytest.approx(speed, rel=1e-2)
    assert velocities['upper::magnet'].z() == pytest.approx(0, abs=1e-9)


@pytest.mark.parametrize('offsets, distance', [
    ('', 0.5),
    # the offsets are subtracted from the positions of the links
    ('<parentxyzOffset>0 0 -0.1</parentxyzOffset>', 0.4),
    ('<childxyzOffset>0 0 -0.1</childxyzOffset>', 0.6),
])
def test_magnet_pair(tmp_path, offsets, distance):
    velocities = simulate(tmp_path, f'''
      <model name="model">
        {link('parent')}
        {link('child', '0 0 0.5 0 0 0')}
        <plugin filename="storm_gazebo_dipole_magnet_pair"
                name="storm_gazebo_magnet::DipoleMagnetPair">
          <parentBodyName>parent</parentBodyName>
          <childBodyName>child</childBodyName>
          <parent_dipole_moment>0 0 {MOMENT}</parent_dipole_moment>
          <child_dipole_moment>0 0 {MOMENT}</child_dipole_moment>
          {offsets}
        </plugin>
      </model>''')
    speed = attraction(distance) / MASS * STEPS * DT
    assert velocities['model::parent'].z() == pytest.approx(speed, rel=1e-2)
    assert velocities['model::child'].z() == pytest.approx(-speed, rel=1e-2)
