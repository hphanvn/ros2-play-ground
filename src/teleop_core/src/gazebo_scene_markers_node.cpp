#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace teleop_core
{

namespace
{

constexpr double kWorldToBaseZ = 0.78;

geometry_msgs::msg::Pose make_pose(
  double x, double y, double z,
  double yaw = 0.0)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.position.z = z;
  p.orientation.w = std::cos(yaw * 0.5);
  p.orientation.x = 0.0;
  p.orientation.y = 0.0;
  p.orientation.z = std::sin(yaw * 0.5);
  return p;
}

visualization_msgs::msg::Marker make_mesh_marker(
  const rclcpp::Time & stamp,
  const std::string & ns,
  int id,
  const std::string & mesh_uri,
  const geometry_msgs::msg::Pose & pose)
{
  visualization_msgs::msg::Marker m;
  m.header.stamp = stamp;
  m.header.frame_id = "base_link";
  m.ns = ns;
  m.id = id;
  m.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose = pose;
  m.scale.x = 1.0;
  m.scale.y = 1.0;
  m.scale.z = 1.0;
  m.mesh_resource = mesh_uri;
  m.mesh_use_embedded_materials = true;
  return m;
}

}  // namespace

/// Bridges Gazebo Harmonic dynamic object poses (/model/*/pose) and static workcell
/// meshes into RViz2 MarkerArray (/scene/markers) in `base_link` coordinates.
class GazeboSceneMarkersNode : public rclcpp::Node
{
public:
  GazeboSceneMarkersNode()
  : Node("gazebo_scene_markers_node")
  {
    const auto markers_topic =
      this->declare_parameter<std::string>("markers_topic", "/scene/markers");

    dynamic_objects_ = {
      {"/model/target_block_red/pose",
       "package://arm_description/meshes/env/target_cube_red.dae",
       make_pose(0.52, 0.16, 0.82 - kWorldToBaseZ, 0.25)},
      {"/model/target_cylinder_green/pose",
       "package://arm_description/meshes/env/target_canister_green.dae",
       make_pose(0.58, -0.15, 0.83 - kWorldToBaseZ, 0.0)},
      {"/model/target_block_blue/pose",
       "package://arm_description/meshes/env/target_cube_blue.dae",
       make_pose(0.70, 0.02, 0.82 - kWorldToBaseZ, -0.40)},
    };

    markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      markers_topic, rclcpp::QoS(10));

    for (std::size_t i = 0; i < dynamic_objects_.size(); ++i) {
      pose_subs_.push_back(this->create_subscription<geometry_msgs::msg::PoseStamped>(
        dynamic_objects_[i].topic, rclcpp::QoS(10),
        [this, i](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          this->on_pose(i, msg);
        }));
    }

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(33),
      std::bind(&GazeboSceneMarkersNode::on_timer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "Gazebo scene markers bridge started (3 dynamic models -> %s)",
      markers_topic.c_str());
  }

private:
  struct DynamicObj
  {
    std::string topic;
    std::string mesh_uri;
    geometry_msgs::msg::Pose pose;
  };

  void on_pose(std::size_t idx, const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    const auto & p = msg->pose.position;
    const auto & o = msg->pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(o.w) || !std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.z))
    {
      return;
    }
    auto & obj = dynamic_objects_[idx];
    obj.pose.position.x = p.x;
    obj.pose.position.y = p.y;
    obj.pose.position.z = p.z - kWorldToBaseZ;
    obj.pose.orientation = o;
  }

  void on_timer()
  {
    const rclcpp::Time stamp = this->get_clock()->now();
    visualization_msgs::msg::MarkerArray arr;

    for (std::size_t i = 0; i < dynamic_objects_.size(); ++i) {
      arr.markers.push_back(make_mesh_marker(
        stamp, "gz_dynamic", static_cast<int>(i),
        dynamic_objects_[i].mesh_uri, dynamic_objects_[i].pose));
    }

    // Re-publish static workcell meshes at ~1 Hz so late-joining RViz2 windows always see them
    if ((tick_count_++ % 30U) == 0U) {
      arr.markers.push_back(make_mesh_marker(
        stamp, "gz_static", 0,
        "package://arm_description/meshes/env/pedestal.dae",
        make_pose(0.0, 0.0, -0.39)));
      arr.markers.push_back(make_mesh_marker(
        stamp, "gz_static", 1,
        "package://arm_description/meshes/env/workbench_frame.dae",
        make_pose(0.62, 0.0, -0.39)));
      arr.markers.push_back(make_mesh_marker(
        stamp, "gz_static", 2,
        "package://arm_description/meshes/env/workbench_top.dae",
        make_pose(0.62, 0.0, -0.39)));
      arr.markers.push_back(make_mesh_marker(
        stamp, "gz_static", 3,
        "package://arm_description/meshes/env/parts_tray.dae",
        make_pose(0.83, -0.33, 0.0)));
      arr.markers.push_back(make_mesh_marker(
        stamp, "gz_static", 4,
        "package://arm_description/meshes/env/target_pad_amber.dae",
        make_pose(0.46, -0.02, 0.005)));
      arr.markers.push_back(make_mesh_marker(
        stamp, "gz_static", 5,
        "package://arm_description/meshes/env/safety_perimeter.dae",
        make_pose(0.0, 0.0, -kWorldToBaseZ)));
    }

    markers_pub_->publish(arr);
  }

  std::vector<DynamicObj> dynamic_objects_;
  uint32_t tick_count_{0U};

  std::vector<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr> pose_subs_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace teleop_core

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<teleop_core::GazeboSceneMarkersNode>());
  rclcpp::shutdown();
  return 0;
}
