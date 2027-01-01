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

#ifndef STORM_GAZEBO_MAGNET_MAGNET_HH_
#define STORM_GAZEBO_MAGNET_MAGNET_HH_

#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <sdf/Element.hh>

namespace storm_gazebo_magnet {

/// \brief A magnet fixed to a link
struct Magnet {
  gz::sim::Link link{gz::sim::kNullEntity};
  std::string link_name;
  gz::math::Vector3d moment;
  gz::math::Pose3d offset;

  /// \brief Find the link of the magnet
  /// \return False if the link is not specified or does not exist
  bool LoadLink(const gz::sim::Entity& model_entity, const sdf::Element& sdf,
      const std::string& element_name, const gz::sim::EntityComponentManager& ecm) {
    if (!sdf.HasElement(element_name)) {
      gzerr << "Magnet plugin missing <" << element_name << ">, cannot proceed" << std::endl;
      return false;
    }
    this->link_name = sdf.Get<std::string>(element_name);
    this->link = gz::sim::Link(
        gz::sim::Model(model_entity).LinkByName(ecm, this->link_name));
    if (!this->link.Valid(ecm)) {
      gzerr << "Error: link named " << this->link_name << " does not exist" << std::endl;
      return false;
    }
    return true;
  }

  /// \brief Get the pose of the magnet in the world frame
  gz::math::Pose3d WorldPose(const gz::sim::EntityComponentManager& ecm) const {
    gz::math::Pose3d pose = *this->link.WorldInertialPose(ecm);
    pose.Pos() -= pose.Rot().RotateVector(this->offset.Pos());
    pose.Rot() *= this->offset.Rot().Inverse();
    return pose;
  }
};

}  // namespace storm_gazebo_magnet

#endif  // STORM_GAZEBO_MAGNET_MAGNET_HH_
