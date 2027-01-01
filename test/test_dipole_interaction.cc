#include <gtest/gtest.h>

#include "storm_gazebo_magnet/dipole_interaction.hh"

using gz::math::Pose3d;
using gz::math::Vector3d;

struct Case {
  Pose3d p_self;
  Vector3d m_self;
  Pose3d p_other;
  Vector3d m_other;
  // results of the Gazebo Classic version of this plugin
  Vector3d force, torque, mfs;
};

class DipoleInteraction : public testing::TestWithParam<Case> {};

TEST_P(DipoleInteraction, IsSameAsGazeboClassic) {
  const Case& c = GetParam();
  Vector3d force, torque;
  storm_gazebo_magnet::GetForceTorque(c.p_self, c.m_self, c.p_other, c.m_other, force, torque);
  EXPECT_TRUE(force.Equal(c.force, 1e-9)) << force;
  EXPECT_TRUE(torque.Equal(c.torque, 1e-9)) << torque;
  const Vector3d mfs = storm_gazebo_magnet::GetMFS(c.p_self, c.p_other, c.m_other);
  EXPECT_TRUE(mfs.Equal(c.mfs, 1e-9)) << mfs;
}

INSTANTIATE_TEST_SUITE_P(Cases, DipoleInteraction, testing::Values(
    // magnets in worlds/dipole_magnet.world
    Case{Pose3d(0.08, 0, 0.925, 0, 0, 0), Vector3d(0, 0, 1.26),
         Pose3d(0, 0, 1.05, 0, 0, 0), Vector3d(0, 0, 970),
         Vector3d(-1.037792846, 0, 0.3483011306), Vector3d(0, -0.05093000765, 0),
         Vector3d(-0.04042064099, 0, 0.03348176429)},
    Case{Pose3d(0.1, -0.2, 0.3, 0.4, -0.5, 0.6), Vector3d(1, -2, 3) * 1e3,
         Pose3d(-0.3, 0.1, 0.05, 0, 0, 0), Vector3d(-4, 5, 6),
         Vector3d(6.000933842e-02, -1.478252018e-02, 9.836695584e-02),
         Vector3d(1.193867104e-02, 1.950853035e-03, -2.678988322e-03),
         Vector3d(-3.700604949e-06, -1.244505818e-06, -4.247487724e-06)}));
