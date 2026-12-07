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

#ifndef ROV_SURVEY__DVLBRIDGE_HH_
#define ROV_SURVEY__DVLBRIDGE_HH_

#include <gz/msgs/dvl_velocity_tracking.pb.h>

#include <memory>

#include <gz/sim/System.hh>
#include <rclcpp/rclcpp.hpp>

namespace rov_survey
{

/// Subscribes to a gz-sim DVL sensor topic (gz.msgs.DVLVelocityTracking)
/// and republishes the bottom/water-track velocity on ROS 2 as
/// geometry_msgs/msg/TwistWithCovarianceStamped.
///
/// SDF parameters:
///   <topic>      Gazebo DVL topic to subscribe to (default /dvl/velocity)
///   <ros_topic>  ROS 2 topic to publish on (default: same as <topic>)
class DVLBridge : public gz::sim::System,
                  public gz::sim::ISystemConfigure,
                  public gz::sim::ISystemPostUpdate
{
public:
  DVLBridge();
  ~DVLBridge() override;

  void Configure(
    const gz::sim::Entity & _entity, const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager & _ecm, gz::sim::EventManager & _eventManager) override;

  void PostUpdate(
    const gz::sim::UpdateInfo & _info, const gz::sim::EntityComponentManager & _ecm) override;

  void receiveGazeboCallback(const gz::msgs::DVLVelocityTracking & msg);

private:
  std::shared_ptr<rclcpp::Node> ros_node_;

  struct PrivateData;
  std::unique_ptr<PrivateData> dataPtr;
};

}  // namespace rov_survey

#endif  // ROV_SURVEY__DVLBRIDGE_HH_
