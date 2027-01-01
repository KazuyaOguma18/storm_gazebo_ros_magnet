/*
 * Copyright (c) 2016, Vanderbilt University
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Author: Addisu Z. Taddese
 */

#ifndef STORM_GAZEBO_MAGNET_DIPOLE_INTERACTION_HH_
#define STORM_GAZEBO_MAGNET_DIPOLE_INTERACTION_HH_

#include <cmath>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

namespace storm_gazebo_magnet {

/// \brief Calculate the magnetic field made by a magnet
/// \param[in] p Position to calculate the field relative to the magnet
/// \param[in] m Dipole moment of the magnet
inline gz::math::Vector3d GetField(const gz::math::Vector3d& p, const gz::math::Vector3d& m) {
  const gz::math::Vector3d p_unit = p / p.Length();
  return 1e-7 / std::pow(p.Length(), 3) * (3 * m.Dot(p_unit) * p_unit - m);
}

/// \brief Calculate force and torque on a magnet from another
/// \param[in] p_self Pose of the magnet on which the force is calculated
/// \param[in] m_self Dipole moment of the magnet on which the force is calculated
/// \param[in] p_other Pose of the other magnet
/// \param[in] m_other Dipole moment of the other magnet
/// \param[out] force Calculated force vector
/// \param[out] torque Calculated torque vector
inline void GetForceTorque(const gz::math::Pose3d& p_self, const gz::math::Vector3d& m_self,
    const gz::math::Pose3d& p_other, const gz::math::Vector3d& m_other,
    gz::math::Vector3d& force, gz::math::Vector3d& torque) {
  const gz::math::Vector3d p = p_self.Pos() - p_other.Pos();
  const gz::math::Vector3d p_unit = p / p.Length();

  const double K = 3.0 * 1e-7 / std::pow(p.Length(), 4);
  force = K * (m_self * m_other.Dot(p_unit) + m_other * m_self.Dot(p_unit) +
      p_unit * m_other.Dot(m_self) -
      5 * p_unit * m_other.Dot(p_unit) * m_self.Dot(p_unit));
  torque = m_self.Cross(GetField(p, m_other));
}

/// \brief Calculate the magnetic field measured by a sensor
/// \param[in] p_self Pose of the sensor
/// \param[in] p_other Pose of the magnet
/// \param[in] m_other Dipole moment of the magnet
/// \return Magnetic field in the frame of the sensor
inline gz::math::Vector3d GetMFS(const gz::math::Pose3d& p_self,
    const gz::math::Pose3d& p_other, const gz::math::Vector3d& m_other) {
  return p_self.Rot().RotateVectorReverse(GetField(p_self.Pos() - p_other.Pos(), m_other));
}

}  // namespace storm_gazebo_magnet

#endif  // STORM_GAZEBO_MAGNET_DIPOLE_INTERACTION_HH_
