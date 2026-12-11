#include "usv_panorama/stitch_cuda.hpp"

#include <cuda_runtime.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <vector>

namespace usv_panorama
{
namespace
{

__device__ __forceinline__ float3 sample_bilinear(
  const unsigned char * src, int w, int h, int step, float u, float v)
{
  if (u < 0.0F || v < 0.0F || u > static_cast<float>(w - 1) ||
    v > static_cast<float>(h - 1))
  {
    return make_float3(0.0F, 0.0F, 0.0F);
  }
  const int x0 = static_cast<int>(floorf(u));
  const int y0 = static_cast<int>(floorf(v));
  const int x1 = min(x0 + 1, w - 1);
  const int y1 = min(y0 + 1, h - 1);
  const float ax = u - static_cast<float>(x0);
  const float ay = v - static_cast<float>(y0);
  const unsigned char * p00 = src + static_cast<size_t>(y0) * step + x0 * 3;
  const unsigned char * p10 = src + static_cast<size_t>(y0) * step + x1 * 3;
  const unsigned char * p01 = src + static_cast<size_t>(y1) * step + x0 * 3;
  const unsigned char * p11 = src + static_cast<size_t>(y1) * step + x1 * 3;
  const float w00 = (1.0F - ax) * (1.0F - ay);
  const float w10 = ax * (1.0F - ay);
  const float w01 = (1.0F - ax) * ay;
  const float w11 = ax * ay;
  return make_float3(
    p00[0] * w00 + p10[0] * w10 + p01[0] * w01 + p11[0] * w11,
    p00[1] * w00 + p10[1] * w10 + p01[1] * w01 + p11[1] * w11,
    p00[2] * w00 + p10[2] * w10 + p01[2] * w01 + p11[2] * w11);
}

__global__ void stitch_kernel(
  const unsigned char * s0, int s0w, int s0h, int s0step,
  const unsigned char * s1, int s1w, int s1h, int s1step,
  const unsigned char * s2, int s2w, int s2h, int s2step,
  const float2 * m0, const float * a0,
  const float2 * m1, const float * a1,
  const float2 * m2, const float * a2,
  unsigned char * out, int W, int H)
{
  const int x = blockIdx.x * blockDim.x + threadIdx.x;
  const int y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= W || y >= H) {
    return;
  }
  const int i = y * W + x;
  float3 c = make_float3(0.0F, 0.0F, 0.0F);
  const float w0 = a0[i];
  if (w0 > 0.0F) {
    const float2 m = m0[i];
    const float3 p = sample_bilinear(s0, s0w, s0h, s0step, m.x, m.y);
    c.x += w0 * p.x;
    c.y += w0 * p.y;
    c.z += w0 * p.z;
  }
  const float w1 = a1[i];
  if (w1 > 0.0F) {
    const float2 m = m1[i];
    const float3 p = sample_bilinear(s1, s1w, s1h, s1step, m.x, m.y);
    c.x += w1 * p.x;
    c.y += w1 * p.y;
    c.z += w1 * p.z;
  }
  const float w2 = a2[i];
  if (w2 > 0.0F) {
    const float2 m = m2[i];
    const float3 p = sample_bilinear(s2, s2w, s2h, s2step, m.x, m.y);
    c.x += w2 * p.x;
    c.y += w2 * p.y;
    c.z += w2 * p.z;
  }
  unsigned char * o = out + static_cast<size_t>(i) * 3;
  o[0] = static_cast<unsigned char>(fminf(fmaxf(c.x + 0.5F, 0.0F), 255.0F));
  o[1] = static_cast<unsigned char>(fminf(fmaxf(c.y + 0.5F, 0.0F), 255.0F));
  o[2] = static_cast<unsigned char>(fminf(fmaxf(c.z + 0.5F, 0.0F), 255.0F));
}

}  // namespace

struct StitchCuda::Impl
{
  int W = 0;
  int H = 0;
  float2 * map[3] = {nullptr, nullptr, nullptr};
  float * weight[3] = {nullptr, nullptr, nullptr};
  unsigned char * src[3] = {nullptr, nullptr, nullptr};
  size_t src_cap[3] = {0, 0, 0};
  int src_w[3] = {0, 0, 0};
  int src_h[3] = {0, 0, 0};
  unsigned char * out = nullptr;
  cudaStream_t stream = nullptr;
  bool ok = false;

  ~Impl()
  {
    for (int k = 0; k < 3; ++k) {
      if (map[k]) {cudaFree(map[k]);}
      if (weight[k]) {cudaFree(weight[k]);}
      if (src[k]) {cudaFree(src[k]);}
    }
    if (out) {cudaFree(out);}
    if (stream) {cudaStreamDestroy(stream);}
  }

  bool init(
    int w, int h,
    const std::vector<cv::Mat> & mapx,
    const std::vector<cv::Mat> & mapy,
    const std::vector<cv::Mat> & weight_mats)
  {
    W = w;
    H = h;
    int count = 0;
    if (cudaGetDeviceCount(&count) != cudaSuccess || count <= 0) {
      return false;
    }
    if (cudaStreamCreate(&stream) != cudaSuccess) {
      return false;
    }
    const size_t n = static_cast<size_t>(W) * H;
    if (mapx.size() < 3 || mapy.size() < 3 || weight_mats.size() < 3) {
      return false;
    }
    std::vector<float2> host_map(n);
    for (int k = 0; k < 3; ++k) {
      const cv::Mat & mx = mapx[k];
      const cv::Mat & my = mapy[k];
      const cv::Mat & wm = weight_mats[k];
      if (mx.size() != cv::Size(W, H) || my.size() != cv::Size(W, H) ||
        wm.size() != cv::Size(W, H) || mx.type() != CV_32FC1 ||
        my.type() != CV_32FC1 || wm.type() != CV_32FC1)
      {
        return false;
      }
      for (int y = 0; y < H; ++y) {
        const float * px = mx.ptr<float>(y);
        const float * py = my.ptr<float>(y);
        for (int x = 0; x < W; ++x) {
          host_map[static_cast<size_t>(y) * W + x] = make_float2(px[x], py[x]);
        }
      }
      if (cudaMalloc(&map[k], n * sizeof(float2)) != cudaSuccess) {
        return false;
      }
      if (cudaMemcpy(
          map[k], host_map.data(), n * sizeof(float2),
          cudaMemcpyHostToDevice) != cudaSuccess)
      {
        return false;
      }
      if (cudaMalloc(&weight[k], n * sizeof(float)) != cudaSuccess) {
        return false;
      }
      if (cudaMemcpy(
          weight[k], wm.data, n * sizeof(float),
          cudaMemcpyHostToDevice) != cudaSuccess)
      {
        return false;
      }
    }
    if (cudaMalloc(&out, n * 3) != cudaSuccess) {
      return false;
    }
    ok = true;
    return true;
  }

  bool run(
    const cv::Mat & s0, const cv::Mat & s1, const cv::Mat & s2,
    cv::Mat & o)
  {
    if (!ok) {
      return false;
    }
    const cv::Mat * in[3] = {&s0, &s1, &s2};
    for (int k = 0; k < 3; ++k) {
      const cv::Mat & m = *in[k];
      if (m.empty() || m.type() != CV_8UC3) {
        return false;
      }
      const size_t need = static_cast<size_t>(m.step) * m.rows;
      if (need > src_cap[k]) {
        if (src[k]) {cudaFree(src[k]);}
        if (cudaMalloc(&src[k], need) != cudaSuccess) {
          src[k] = nullptr;
          src_cap[k] = 0;
          return false;
        }
        src_cap[k] = need;
      }
      if (cudaMemcpy2DAsync(
          src[k], static_cast<size_t>(m.cols) * 3, m.data,
          static_cast<size_t>(m.step), static_cast<size_t>(m.cols) * 3,
          static_cast<size_t>(m.rows), cudaMemcpyHostToDevice,
          stream) != cudaSuccess)
      {
        return false;
      }
      src_w[k] = m.cols;
      src_h[k] = m.rows;
    }

    o.create(H, W, CV_8UC3);
    const dim3 block(16, 16);
    const dim3 grid((W + 15) / 16, (H + 15) / 16);
    stitch_kernel<<<grid, block, 0, stream>>>(
      src[0], src_w[0], src_h[0], src_w[0] * 3,
      src[1], src_w[1], src_h[1], src_w[1] * 3,
      src[2], src_w[2], src_h[2], src_w[2] * 3,
      map[0], weight[0], map[1], weight[1], map[2], weight[2],
      out, W, H);
    if (cudaGetLastError() != cudaSuccess) {
      return false;
    }
    if (cudaMemcpy2DAsync(
        o.data, static_cast<size_t>(o.cols) * 3, out,
        static_cast<size_t>(W) * 3, static_cast<size_t>(W) * 3,
        static_cast<size_t>(H), cudaMemcpyDeviceToHost, stream) != cudaSuccess)
    {
      return false;
    }
    return cudaStreamSynchronize(stream) == cudaSuccess;
  }
};

StitchCuda::StitchCuda(
  int width, int height,
  const std::vector<cv::Mat> & mapx,
  const std::vector<cv::Mat> & mapy,
  const std::vector<cv::Mat> & weight)
: impl_(std::make_unique<Impl>())
{
  ok_ = impl_->init(width, height, mapx, mapy, weight);
}

StitchCuda::~StitchCuda() = default;

bool StitchCuda::stitch(
  const cv::Mat & s0, const cv::Mat & s1, const cv::Mat & s2,
  cv::Mat & out)
{
  return impl_ && impl_->run(s0, s1, s2, out);
}

}  // namespace usv_panorama
