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

#ifndef STORM_GAZEBO_MAGNET_MAGNET_PUBLISHER_HH_
#define STORM_GAZEBO_MAGNET_MAGNET_PUBLISHER_HH_

#include <chrono>
#include <memory>
#include <string>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <gz/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>
#include <sdf/Element.hh>
#include <sensor_msgs/msg/magnetic_field.hpp>

namespace storm_gazebo_magnet {

/// \brief Publishes the wrench on a magnet and the magnetic field around it to ROS topics
class MagnetPublisher {
 public:
  /// \brief Does nothing if <shouldPublish> is not true
  void Load(const sdf::Element& sdf, const std::string& link_name) {
    if (!sdf.Get<bool>("shouldPublish", false).first)
      return;

    const double update_rate = sdf.Get<double>("updateRate", 0.0).first;
    if (update_rate > 0) {
      this->period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(1.0 / update_rate));
    }

    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    }
    this->node = std::make_shared<rclcpp::Node>(
        "dipole_magnet", sdf.Get<std::string>("robotNamespace", "").first);
    const std::string topic_ns = sdf.Get<std::string>("topicNs", link_name).first;
    this->wrench_pub = this->node->create_publisher<geometry_msgs::msg::WrenchStamped>(
        topic_ns + "/wrench", 1);
    this->mfs_pub = this->node->create_publisher<sensor_msgs::msg::MagneticField>(
        topic_ns + "/mfs", 1);
    this->link_name = link_name;
  }

  void Publish(const std::chrono::steady_clock::duration& sim_time,
      const gz::math::Vector3d& force, const gz::math::Vector3d& torque,
      const gz::math::Vector3d& mfs) {
    if (!this->node || (this->published && sim_time - this->last_time < this->period))
      return;
    this->published = true;
    this->last_time = sim_time;

    geometry_msgs::msg::WrenchStamped wrench_msg;
    wrench_msg.header.frame_id = "world";
    wrench_msg.header.stamp = rclcpp::Time(
        std::chrono::duration_cast<std::chrono::nanoseconds>(sim_time).count());
    wrench_msg.wrench.force.x = force.X();
    wrench_msg.wrench.force.y = force.Y();
    wrench_msg.wrench.force.z = force.Z();
    wrench_msg.wrench.torque.x = torque.X();
    wrench_msg.wrench.torque.y = torque.Y();
    wrench_msg.wrench.torque.z = torque.Z();
    this->wrench_pub->publish(wrench_msg);

    sensor_msgs::msg::MagneticField mfs_msg;
    mfs_msg.header.frame_id = this->link_name;
    mfs_msg.header.stamp = wrench_msg.header.stamp;
    mfs_msg.magnetic_field.x = mfs.X();
    mfs_msg.magnetic_field.y = mfs.Y();
    mfs_msg.magnetic_field.z = mfs.Z();
    this->mfs_pub->publish(mfs_msg);
  }

 private:
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mfs_pub;
  std::string link_name;
  std::chrono::steady_clock::duration period{0}, last_time{0};
  bool published = false;
};

}  // namespace storm_gazebo_magnet

#endif  // STORM_GAZEBO_MAGNET_MAGNET_PUBLISHER_HH_
