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

#include <algorithm>
#include <memory>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>

#include "storm_gazebo_magnet/dipole_interaction.hh"
#include "storm_gazebo_magnet/magnet.hh"
#include "storm_gazebo_magnet/magnet_publisher.hh"

namespace storm_gazebo_magnet {

/// \brief Applies forces and torques from all other DipoleMagnet plugins to a link
class DipoleMagnet : public gz::sim::System,
                     public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPreUpdate {
 public:
  ~DipoleMagnet() override {
    magnets.erase(std::remove(magnets.begin(), magnets.end(), this->mag), magnets.end());
  }

  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
      gz::sim::EntityComponentManager& ecm, gz::sim::EventManager& /*event_mgr*/) override {
    auto mag = std::make_shared<Magnet>();
    if (!mag->LoadLink(entity, *sdf, "bodyName", ecm))
      return;
    mag->moment = sdf->Get<gz::math::Vector3d>("dipole_moment", mag->moment).first;
    mag->offset.Pos() = sdf->Get<gz::math::Vector3d>("xyzOffset", mag->offset.Pos()).first;
    mag->offset.Rot() = gz::math::Quaterniond(
        sdf->Get<gz::math::Vector3d>("rpyOffset", gz::math::Vector3d::Zero).first);

    this->calculate = sdf->Get<bool>("calculate", true).first;
    this->publisher.Load(*sdf, mag->link_name);

    this->mag = mag;
    magnets.push_back(mag);
  }

  void PreUpdate(const gz::sim::UpdateInfo& info,
      gz::sim::EntityComponentManager& ecm) override {
    if (info.paused || !this->calculate || !this->mag || !this->mag->link.Valid(ecm))
      return;

    const gz::math::Pose3d p_self = this->mag->WorldPose(ecm);
    const gz::math::Vector3d m_self = p_self.Rot().RotateVector(this->mag->moment);

    gz::math::Vector3d force, torque, mfs;
    for (const auto& other : magnets) {
      // magnets on the same link do not interact
      if (other->link.Entity() == this->mag->link.Entity() || !other->link.Valid(ecm))
        continue;
      const gz::math::Pose3d p_other = other->WorldPose(ecm);
      const gz::math::Vector3d m_other = p_other.Rot().RotateVector(other->moment);

      gz::math::Vector3d force_tmp, torque_tmp;
      GetForceTorque(p_self, m_self, p_other, m_other, force_tmp, torque_tmp);
      force += force_tmp;
      torque += torque_tmp;
      mfs += GetMFS(p_self, p_other, m_other);
    }

    // the force acts at the center of mass
    this->mag->link.AddWorldForce(ecm, force);
    this->mag->link.AddWorldWrench(ecm, gz::math::Vector3d::Zero, torque);
    this->publisher.Publish(info.simTime, force, torque, mfs);
  }

 private:
  /// \brief Magnets of all DipoleMagnet plugins in the world
  inline static std::vector<std::shared_ptr<Magnet>> magnets;

  std::shared_ptr<Magnet> mag;
  bool calculate = true;
  MagnetPublisher publisher;
};

}  // namespace storm_gazebo_magnet

GZ_ADD_PLUGIN(storm_gazebo_magnet::DipoleMagnet, gz::sim::System,
    storm_gazebo_magnet::DipoleMagnet::ISystemConfigure,
    storm_gazebo_magnet::DipoleMagnet::ISystemPreUpdate)
