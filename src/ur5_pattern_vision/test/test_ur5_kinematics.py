import os

import numpy as np
import pytest

from ur5_pattern_vision import ur5_kinematics as kin

FIXTURE = os.path.join(os.path.dirname(__file__), 'ur5_chain_fixture.urdf')
PARK = np.array([0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0])


@pytest.fixture(scope='module')
def chain():
    with open(FIXTURE) as f:
        return kin.SerialChain.from_urdf(f.read(), 'ur5_base_link', 'ur5_camera_optical_frame')


def test_chain_has_the_six_ur5_joints(chain):
    assert chain.joint_names == ['ur5_shoulder_pan_joint', 'ur5_shoulder_lift_joint', 'ur5_elbow_joint',
                                 'ur5_wrist_1_joint', 'ur5_wrist_2_joint', 'ur5_wrist_3_joint']
    assert np.isclose(chain.upper[2], np.pi) and np.isclose(chain.lower[2], -np.pi)


def test_park_pose_camera_points_down(chain):
    z_axis = chain.forward(PARK)[:3, 2]
    assert np.allclose(z_axis, [0, 0, -1], atol=1e-3)


def test_look_down_ik_reaches_observation_point(chain):
    target = np.array([0.40, -0.35, 0.55])        # table centre seen from the UR5 base, camera 0.55 m up
    q = kin.solve_look_down(chain, target, PARK)
    assert q is not None and chain.within_limits(q)
    pose = chain.forward(q)
    assert np.allclose(pose[:3, 3], target, atol=1e-3)
    assert np.allclose(pose[:3, 2], [0, 0, -1], atol=1e-2)


def test_unknown_tip_link_is_rejected():
    with open(FIXTURE) as f:
        urdf = f.read()
    with pytest.raises(ValueError):
        kin.SerialChain.from_urdf(urdf, 'ur5_base_link', 'no_such_link')
