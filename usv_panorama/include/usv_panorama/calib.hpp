#pragma once

#include "usv_panorama/fisheye.hpp"

#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>

namespace usv_panorama
{

struct CameraCalib
{
  Fisheye fisheye;
  cv::Matx33d R;

  CameraCalib(const std::string & intrinsic_json, const cv::Matx33d & r)
  : fisheye(intrinsic_json), R(r) {}
};

struct PanoramaCalib
{
  std::unique_ptr<CameraCalib> front;
  std::unique_ptr<CameraCalib> left;
  std::unique_ptr<CameraCalib> right;

  double f_c = 900.0;
  double yaw_min_deg = -99.62;
  double yaw_max_deg = 92.59;
  double pitch_min_deg = -14.0;
  double pitch_max_deg = 20.0;
  double feather_deg = 8.0;
  int width = 0;
  int height = 0;
  double v0 = 0.0;

  static cv::Matx33d read_R(const nlohmann::json & j)
  {
    cv::Matx33d R = cv::Matx33d::eye();
    if (j.is_array() && j.size() == 9) {
      for (int i = 0; i < 3; ++i) {
        for (int k = 0; k < 3; ++k) {
          R(i, k) = j.at(i * 3 + k).get<double>();
        }
      }
    } else if (j.is_array() && j.size() == 3) {
      for (int i = 0; i < 3; ++i) {
        for (int k = 0; k < 3; ++k) {
          R(i, k) = j.at(i).at(k).get<double>();
        }
      }
    }
    return R;
  }

  static PanoramaCalib load(const std::string & json_path, const std::string & intrinsic_dir)
  {
    std::ifstream f(json_path);
    if (!f) {
      throw std::runtime_error("cannot open panorama calib: " + json_path);
    }
    nlohmann::json j;
    f >> j;

    PanoramaCalib p;
    const auto & cv = j.at("canvas");
    p.f_c = cv.value("f_c", 900.0);
    p.yaw_min_deg = cv.value("yaw_min_deg", -99.62);
    p.yaw_max_deg = cv.value("yaw_max_deg", 92.59);
    p.pitch_min_deg = cv.value("pitch_min_deg", -14.0);
    p.pitch_max_deg = cv.value("pitch_max_deg", 20.0);
    p.feather_deg = cv.value("feather_deg", 8.0);

    const std::filesystem::path calib_path(json_path);
    const std::filesystem::path calib_dir = calib_path.parent_path();
    auto resolve_intrinsic = [&](std::string intrinsic) {
        if (intrinsic.empty() || intrinsic.front() == '/') {
          return intrinsic;
        }
        const std::filesystem::path rel(intrinsic);
        if (!intrinsic_dir.empty()) {
          const auto candidate = std::filesystem::path(intrinsic_dir) / rel;
          if (std::filesystem::exists(candidate)) {
            return candidate.string();
          }
        }
        if (!calib_dir.empty()) {
          const auto candidate = calib_dir / rel;
          if (std::filesystem::exists(candidate)) {
            return candidate.string();
          }
        }
        if (!intrinsic_dir.empty()) {
          return (std::filesystem::path(intrinsic_dir) / rel).string();
        }
        if (!calib_dir.empty()) {
          return (calib_dir / rel).string();
        }
        return intrinsic;
      };

    auto make = [&](const char * name) {
        const auto & c = j.at("cameras").at(name);
        const std::string intrinsic = resolve_intrinsic(
          c.at("intrinsic").get<std::string>());
        return std::make_unique<CameraCalib>(intrinsic, read_R(c.at("R")));
      };

    p.front = make("front");
    p.left = make("left");
    p.right = make("right");

    constexpr double kPi = 3.14159265358979323846;
    p.v0 = -p.f_c * std::tan(p.pitch_min_deg * kPi / 180.0);
    p.width = static_cast<int>(std::lround(
        (p.yaw_max_deg - p.yaw_min_deg) * kPi / 180.0 * p.f_c));
    p.height = static_cast<int>(std::lround(
        p.v0 + p.f_c * std::tan(p.pitch_max_deg * kPi / 180.0)));
    return p;
  }
};

}  // namespace usv_panorama
