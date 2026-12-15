// Synthetic test for the M1 strike tracker/controller. No camera, VIO library or
// serial device is needed: target detections and VIO/FC poses are injected.
#include <cmath>
#include <iostream>
#include <string>

#include <Eigen/Geometry>

#include "tasks/strike/strike.hpp"
#include "tasks/strike/target_tracker.hpp"
#include "tools/camera_calibration.hpp"

namespace
{
int fail(const std::string & message)
{
  std::cerr << message << "\n";
  return 1;
}

rm_drone::ArmorDetection make_armor()
{
  rm_drone::ArmorDetection armor;
  armor.armor_type = rm_drone::ArmorType::Small;
  armor.color = "blue";
  armor.kind = "base";
  armor.confidence = 1.0f;
  armor.camera_translation = rm_drone::Vec3(-1.0, 0.0, 0.0);
  // Armor +Z maps to camera -X, so the outward normal -Z becomes +X.
  armor.camera_rotation = rm_drone::Quat(
    Eigen::AngleAxisd(-M_PI / 2.0, rm_drone::Vec3::UnitY()));
  armor.distance = 1.0f;
  armor.reprojection_error = 0.5f;
  return armor;
}

strike::StrikeInput make_input(const Eigen::Vector3d & position)
{
  strike::StrikeInput input;
  input.local_from_body = Eigen::Isometry3d::Identity();
  input.local_from_body.translation() = position;
  input.velocity_local.setZero();
  input.vio_ok = true;
  input.fc_attitude_valid = true;
  input.world_from_body = Eigen::Quaterniond::Identity();
  input.specific_force = Eigen::Vector3d(0.0, 0.0, 9.81);
  input.now_s = 0.2;
  return input;
}
}  // namespace

int main()
{
  try {
    rm_drone::CameraCalibration calibration;
    calibration.body_from_camera = Eigen::Isometry3d::Identity();
    calibration.has_body_from_camera = true;

    strike::TargetConfig target_config;
    target_config.confirm_frames = 3;
    target_config.max_age_s = 0.5;
    strike::TargetTracker tracker(target_config, calibration);

    rm_drone::ArmorDetectionArray detections;
    detections.stamp_s = 0.2;
    detections.armors.push_back(make_armor());

    // Vehicle at x=1, target at x=0; camera sees the target 1 m ahead.
    Eigen::Isometry3d vehicle = Eigen::Isometry3d::Identity();
    vehicle.translation() = Eigen::Vector3d(1.0, 0.0, 0.0);
    for (int i = 0; i < target_config.confirm_frames; ++i) {
      tracker.update(detections, vehicle, 0.2);
    }
    if (!tracker.state().valid) {return fail("target did not become valid after confirm frames");}
    if ((tracker.state().position - Eigen::Vector3d::Zero()).norm() > 1e-6) {
      return fail("target position was not transformed into the local frame");
    }
    if ((tracker.state().normal - Eigen::Vector3d::UnitX()).norm() > 1e-6) {
      return fail("outward armor normal is not +X");
    }

    strike::StrikeConfig strike_config;
    strike_config.standoff_m = 0.5;
    strike_config.approach_tolerance_m = 0.05;
    strike_config.impact_distance_m = 0.10;
    strike_config.egress_distance_m = 0.50;
    strike::StrikeController controller(strike_config);
    controller.start(0.2);

    auto input = make_input(Eigen::Vector3d(1.5, 0.0, 0.0));
    input.target = tracker.state();
    auto output = controller.update(input);
    if (output.state != strike::State::Approach) {return fail("did not enter APPROACH");}
    if (output.command.request_flags != (io::kVelocityValid | io::kYawValid)) {
      return fail("velocity/yaw valid flags are missing");
    }

    input = make_input(Eigen::Vector3d(0.5, 0.0, 0.0));
    input.target = tracker.state();
    output = controller.update(input);
    if (output.state != strike::State::Terminal) {return fail("did not enter TERMINAL at standoff");}

    input = make_input(Eigen::Vector3d(0.05, 0.0, 0.0));
    input.target = tracker.state();
    output = controller.update(input);
    if (output.state != strike::State::Egress) {return fail("did not enter EGRESS after impact");}

    input = make_input(Eigen::Vector3d(0.70, 0.0, 0.0));
    input.target = tracker.state();
    output = controller.update(input);
    if (output.state != strike::State::Done) {return fail("did not finish EGRESS at 0.5 m");}
    if (output.command.vx != 0.0f || output.command.vy != 0.0f || output.command.vz != 0.0f) {
      return fail("DONE must command zero velocity");
    }

    // Losing the target during terminal must abort rather than continue blind.
    controller.start(0.2);
    input = make_input(Eigen::Vector3d(1.5, 0.0, 0.0));
    input.target = tracker.state();
    controller.update(input);
    input = make_input(Eigen::Vector3d(0.5, 0.0, 0.0));
    input.target = tracker.state();
    controller.update(input);
    input = make_input(Eigen::Vector3d(0.4, 0.0, 0.0));
    input.target = strike::TargetState{};
    output = controller.update(input);
    if (output.state != strike::State::Abort) {return fail("target loss during terminal did not abort");}

    std::cout << "strike_test ok\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << "\n";
    return 1;
  }
}
