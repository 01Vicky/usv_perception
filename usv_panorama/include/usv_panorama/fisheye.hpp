#pragma once

#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace usv_panorama
{

/// MATLAB fisheye / Scaramuzza model:
///   rho = hypot(u-cx, v-cy)
///   z   = a0 + a1*rho + a2*rho^2 + a3*rho^3 + a4*rho^4
///   ray = [u-cx, v-cy, z]
/// The forward map is evaluated through a monotonic theta -> rho LUT.
class Fisheye
{
public:
  explicit Fisheye(const std::string & json_path)
  {
    std::ifstream f(json_path);
    if (!f) {
      throw std::runtime_error("cannot open intrinsic file: " + json_path);
    }
    nlohmann::json j;
    f >> j;

    const auto & dist = j.at("dist_coeffs");
    const auto & row = dist.at(0).is_array() ? dist.at(0) : dist;
    for (int i = 0; i < 5; ++i) {
      a_[i] = row.at(i).get<double>();
    }
    cx_ = j.at("principal_point").at("cx").get<double>();
    cy_ = j.at("principal_point").at("cy").get<double>();
    w_ = j.at("resolution").at("width").get<int>();
    h_ = j.at("resolution").at("height").get<int>();
    build_lut();
  }

  int width() const {return w_;}
  int height() const {return h_;}
  double cx() const {return cx_;}
  double cy() const {return cy_;}

  double polyval(double rho) const
  {
    double z = a_[4];
    for (int k = 3; k >= 0; --k) {
      z = z * rho + a_[k];
    }
    return z;
  }

  cv::Vec3d unproject(double u, double v) const
  {
    const double dx = u - cx_;
    const double dy = v - cy_;
    const double rho = std::hypot(dx, dy);
    cv::Vec3d b(dx, dy, polyval(rho));
    const double n = cv::norm(b);
    return (n > 1e-12) ? b / n : cv::Vec3d(0, 0, 1);
  }

  bool project(const cv::Vec3d & b, double & u, double & v) const
  {
    const double s = std::hypot(b[0], b[1]);
    if (s < 1e-12) {
      u = cx_;
      v = cy_;
      return true;
    }
    const double theta = std::atan2(s, b[2]);
    if (theta < theta_.front() || theta > theta_.back()) {
      return false;
    }
    const auto it = std::lower_bound(theta_.begin(), theta_.end(), theta);
    if (it == theta_.begin()) {
      return false;
    }
    const size_t i = static_cast<size_t>(it - theta_.begin());
    const double t0 = theta_[i - 1];
    const double t1 = theta_[i];
    const double alpha = (theta - t0) / std::max(1e-12, t1 - t0);
    const double rho = rho_[i - 1] + alpha * (rho_[i] - rho_[i - 1]);
    u = cx_ + rho * b[0] / s;
    v = cy_ + rho * b[1] / s;
    return true;
  }

private:
  void build_lut()
  {
    const double rho_max =
      1.15 * std::hypot(std::max(cx_, w_ - 1.0 - cx_), std::max(cy_, h_ - 1.0 - cy_));
    const int n = 4096;
    std::vector<std::pair<double, double>> lut(n);
    for (int i = 0; i < n; ++i) {
      const double rho = rho_max * static_cast<double>(i) / (n - 1);
      lut[i] = {std::atan2(rho, polyval(rho)), rho};
    }
    std::sort(lut.begin(), lut.end());
    theta_.resize(n);
    rho_.resize(n);
    for (int i = 0; i < n; ++i) {
      theta_[i] = lut[i].first;
      rho_[i] = lut[i].second;
    }
  }

  double a_[5] = {0, 0, 0, 0, 0};
  double cx_ = 0;
  double cy_ = 0;
  int w_ = 0;
  int h_ = 0;
  std::vector<double> theta_;
  std::vector<double> rho_;
};

}  // namespace usv_panorama
