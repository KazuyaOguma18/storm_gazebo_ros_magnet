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

#include <memory>
#include <utility>

#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>

#include "storm_gazebo_magnet/dipole_interaction.hh"
#include "storm_gazebo_magnet/magnet.hh"
#include "storm_gazebo_magnet/magnet_publisher.hh"

namespace storm_gazebo_magnet {

/// \brief Applies forces and torques between two links in a model
class DipoleMagnetPair : public gz::sim::System,
                         public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
      gz::sim::EntityComponentManager& ecm, gz::sim::EventManager& /*event_mgr*/) override {
    if (!this->mag.first.LoadLink(entity, *sdf, "parentBodyName", ecm) ||
        !this->mag.second.LoadLink(entity, *sdf, "childBodyName", ecm))
      return;

    const auto get_vector = [&sdf](const std::string& name) {
      return sdf->Get<gz::math::Vector3d>(name, gz::math::Vector3d::Zero).first;
    };
    this->mag.first.moment = get_vector("parent_dipole_moment");
    this->mag.second.moment = get_vector("child_dipole_moment");
    if (sdf->HasElement("parentxyzOffset"))
      this->mag.first.offset.Pos() = get_vector("xyzOffset");
    if (sdf->HasElement("childxyzOffset"))
      this->mag.first.offset.Pos() = get_vector("xyzOffset");
    if (sdf->HasElement("parentrpyOffset"))
      this->mag.first.offset.Rot() = gz::math::Quaterniond(get_vector("rpyOffset"));
    if (sdf->HasElement("childrpyOffset"))
      this->mag.second.offset.Rot() = gz::math::Quaterniond(get_vector("rpyOffset"));

    this->publisher.Load(*sdf, this->mag.first.link_name);
    this->loaded = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo& info,
      gz::sim::EntityComponentManager& ecm) override {
    if (info.paused || !this->loaded || !this->mag.first.link.Valid(ecm) ||
        !this->mag.second.link.Valid(ecm))
      return;

    const gz::math::Pose3d p_self = this->mag.first.WorldPose(ecm);
    const gz::math::Pose3d p_other = this->mag.second.WorldPose(ecm);
    const gz::math::Vector3d m_self = p_self.Rot().RotateVector(this->mag.first.moment);
    const gz::math::Vector3d m_other = p_other.Rot().RotateVector(this->mag.second.moment);

    gz::math::Vector3d force, torque;
    GetForceTorque(p_self, m_self, p_other, m_other, force, torque);

    // the force acts at the center of mass
    this->mag.first.link.AddWorldForce(ecm, force);
    this->mag.first.link.AddWorldWrench(ecm, gz::math::Vector3d::Zero, torque);
    this->mag.second.link.AddWorldForce(ecm, -force);
    this->mag.second.link.AddWorldWrench(ecm, gz::math::Vector3d::Zero, -torque);
    this->publisher.Publish(info.simTime, force, torque, GetMFS(p_self, p_other, m_other));
  }

 private:
  std::pair<Magnet, Magnet> mag;
  bool loaded = false;
  MagnetPublisher publisher;
};

}  // namespace storm_gazebo_magnet

GZ_ADD_PLUGIN(storm_gazebo_magnet::DipoleMagnetPair, gz::sim::System,
    storm_gazebo_magnet::DipoleMagnetPair::ISystemConfigure,
    storm_gazebo_magnet::DipoleMagnetPair::ISystemPreUpdate)
