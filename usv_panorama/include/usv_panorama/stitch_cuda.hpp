#pragma once

#include <opencv2/core.hpp>

#include <memory>
#include <vector>

namespace usv_panorama
{

/// GPU stitcher: one kernel does bilinear sampling + weighted blend for all
/// three cameras. LUT maps and weights are uploaded once; each frame uploads
/// the three source images and downloads the panorama.
class StitchCuda
{
public:
  StitchCuda(
    int width, int height,
    const std::vector<cv::Mat> & mapx,
    const std::vector<cv::Mat> & mapy,
    const std::vector<cv::Mat> & weight);
  ~StitchCuda();

  StitchCuda(const StitchCuda &) = delete;
  StitchCuda & operator=(const StitchCuda &) = delete;

  bool available() const {return ok_;}
  bool stitch(
    const cv::Mat & s0, const cv::Mat & s1, const cv::Mat & s2,
    cv::Mat & out);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  bool ok_ = false;
};

}  // namespace usv_panorama
