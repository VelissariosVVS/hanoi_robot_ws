#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>

#include <moveit/move_group_interface/move_group_interface.hpp>


struct OrientationTest
{
  std::string name;

  double qx;
  double qy;
  double qz;
  double qw;
};


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;

  options
    .automatically_declare_parameters_from_overrides(
      true);

  auto node =
    std::make_shared<rclcpp::Node>(
      "ik_orientation_scan",
      options);


  rclcpp::executors::MultiThreadedExecutor executor;

  executor.add_node(node);


  std::thread spin_thread(
    [&executor]()
    {
      executor.spin();
    });


  moveit::planning_interface::MoveGroupInterface
    move_group(
      node,
      "arm");


  move_group.setEndEffectorLink(
    "tool0");


  // ---------------------------------------------------------
  // Position under test
  // ---------------------------------------------------------

  const double x = 0.20;
  const double y = -0.11;
  const double z = 0.22;


  // ---------------------------------------------------------
  // Candidate orientations
  // ---------------------------------------------------------

  const std::vector<OrientationTest> tests = {

    {
      "identity",
      0.0,
      0.0,
      0.0,
      1.0
    },

    {
      "Rx +90 deg",
      0.7071067811865476,
      0.0,
      0.0,
      0.7071067811865476
    },

    {
      "Rx -90 deg",
      -0.7071067811865476,
      0.0,
      0.0,
      0.7071067811865476
    },

    {
      "Ry +90 deg",
      0.0,
      0.7071067811865476,
      0.0,
      0.7071067811865476
    },

    {
      "Ry -90 deg",
      0.0,
      -0.7071067811865476,
      0.0,
      0.7071067811865476
    },

    {
      "Rx 180 deg",
      1.0,
      0.0,
      0.0,
      0.0
    },

    {
      "Ry 180 deg",
      0.0,
      1.0,
      0.0,
      0.0
    }
  };


  RCLCPP_INFO(
    node->get_logger(),
    "Testing IK orientations at:");

  RCLCPP_INFO(
    node->get_logger(),
    "x = %.4f, y = %.4f, z = %.4f",
    x,
    y,
    z);


  for (const auto& test : tests)
  {
    geometry_msgs::msg::Pose pose;

    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;

    pose.orientation.x = test.qx;
    pose.orientation.y = test.qy;
    pose.orientation.z = test.qz;
    pose.orientation.w = test.qw;


    // Ask MoveIt IK for a joint-space state
    // corresponding to this Cartesian pose.
    //
    // In ROS 2 Jazzy the relevant overload is:
    //
    // setJointValueTarget(
    //   const geometry_msgs::msg::Pose&,
    //   const std::string& end_effector_link)
    //
    // so only two arguments are used here.
    const bool ik_found =
      move_group.setJointValueTarget(
        pose,
        "tool0");


    if (ik_found)
    {
      RCLCPP_INFO(
        node->get_logger(),
        "[PASS] %s",
        test.name.c_str());
    }
    else
    {
      RCLCPP_WARN(
        node->get_logger(),
        "[FAIL] %s",
        test.name.c_str());
    }
  }


  executor.cancel();

  if (spin_thread.joinable())
  {
    spin_thread.join();
  }

  rclcpp::shutdown();

  return 0;
}

