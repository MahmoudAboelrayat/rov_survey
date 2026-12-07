/*
 * Copyright (C) 2024 Rakesh Vivekanandan
 * Modified for rov_survey: publishes geometry_msgs/TwistWithCovarianceStamped
 * instead of dave_interfaces/DVL.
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
 */

#include "rov_survey/DVLBridge.hh"

#include <functional>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>

GZ_ADD_PLUGIN(
  rov_survey::DVLBridge, gz::sim::System, rov_survey::DVLBridge::ISystemConfigure,
  rov_survey::DVLBridge::ISystemPostUpdate)

namespace rov_survey
{

struct DVLBridge::PrivateData
{
  std::mutex mutex_;
  gz::transport::Node gz_node;
  std::string dvl_topic;
  std::string ros_topic;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr dvl_pub;
};

DVLBridge::DVLBridge() : dataPtr(std::make_unique<PrivateData>()) {}

DVLBridge::~DVLBridge() = default;

void DVLBridge::Configure(
  const gz::sim::Entity & _entity, const std::shared_ptr<const sdf::Element> & _sdf,
  gz::sim::EntityComponentManager &, gz::sim::EventManager &)
{
  gzdbg << "rov_survey::DVLBridge::Configure on entity: " << _entity << std::endl;

  if (!rclcpp::ok())
  {
    rclcpp::init(0, nullptr);
  }

  this->ros_node_ = std::make_shared<rclcpp::Node>("dvl_bridge_node");

  this->dataPtr->dvl_topic =
    _sdf->HasElement("topic") ? _sdf->Get<std::string>("topic") : "/dvl/velocity";
  this->dataPtr->ros_topic =
    _sdf->HasElement("ros_topic") ? _sdf->Get<std::string>("ros_topic") : this->dataPtr->dvl_topic;

  gzmsg << "DVLBridge: gz topic [" << this->dataPtr->dvl_topic << "] -> ROS topic ["
        << this->dataPtr->ros_topic << "]" << std::endl;

  // ROS 2 publisher (create before subscribing so the callback never sees a null publisher)
  this->dataPtr->dvl_pub =
    this->ros_node_->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      this->dataPtr->ros_topic, rclcpp::SensorDataQoS());

  // Gazebo subscriber
  std::function<void(const gz::msgs::DVLVelocityTracking &)> callback =
    std::bind(&DVLBridge::receiveGazeboCallback, this, std::placeholders::_1);
  this->dataPtr->gz_node.Subscribe(this->dataPtr->dvl_topic, callback);
}

void DVLBridge::receiveGazeboCallback(const gz::msgs::DVLVelocityTracking & msg)
{
  std::lock_guard<std::mutex> lock(this->dataPtr->mutex_);

  // No velocity means the DVL has no lock (e.g. bottom out of range): publish nothing.
  if (!msg.has_velocity())
  {
    return;
  }

  geometry_msgs::msg::TwistWithCovarianceStamped out;
  out.header.stamp.sec = msg.header().stamp().sec();
  out.header.stamp.nanosec = msg.header().stamp().nsec();

  for (int i = 0; i < msg.header().data_size(); ++i)
  {
    const auto & entry = msg.header().data(i);
    if (entry.key() == "frame_id" && entry.value_size() > 0)
    {
      // gz scoped names use "::", ROS frames use "/"
      out.header.frame_id = entry.value(0);
      std::string::size_type pos = 0;
      while ((pos = out.header.frame_id.find("::", pos)) != std::string::npos)
      {
        out.header.frame_id.replace(pos, 2, "/");
        ++pos;
      }
      break;
    }
  }

  const auto & vel = msg.velocity();
  out.twist.twist.linear.x = vel.mean().x();
  out.twist.twist.linear.y = vel.mean().y();
  out.twist.twist.linear.z = vel.mean().z();

  // gz gives a row-major 3x3 linear-velocity covariance; place it in the
  // linear (top-left) block of the ROS 6x6 covariance.
  if (vel.covariance_size() == 9)
  {
    for (int r = 0; r < 3; ++r)
    {
      for (int c = 0; c < 3; ++c)
      {
        out.twist.covariance[r * 6 + c] = vel.covariance(r * 3 + c);
      }
    }
  }
  // Angular velocity is not measured by a DVL: mark it unknown.
  for (int k = 3; k < 6; ++k)
  {
    out.twist.covariance[k * 6 + k] = -1.0;
  }

  this->dataPtr->dvl_pub->publish(out);
}

void DVLBridge::PostUpdate(const gz::sim::UpdateInfo & _info, const gz::sim::EntityComponentManager &)
{
  if (_info.paused || !this->ros_node_ || !rclcpp::ok())
  {
    return;
  }

  try
  {
    rclcpp::spin_some(this->ros_node_);
  }
  catch (const rclcpp::exceptions::RCLError & error)
  {
    // SIGINT can invalidate the global context between the ok() check and
    // temporary executor construction inside rclcpp::spin_some().
    if (rclcpp::ok())
    {
      throw;
    }
    gzdbg << "Skipping DVL ROS spin during shutdown: " << error.what() << std::endl;
  }
}

}  // namespace rov_survey
