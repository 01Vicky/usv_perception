#include "usv_panorama/calib.hpp"
#ifdef USV_PANORAMA_CUDA
#include "usv_panorama/stitch_cuda.hpp"
#endif

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#ifdef USV_PANORAMA_RECORD
#include <usv_vision_gmsl_cpp/h264_streamer.hpp>
#endif

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{
constexpr double kPi = 3.14159265358979323846;
using Image = sensor_msgs::msg::Image;
using CompressedImage = sensor_msgs::msg::CompressedImage;
using Stamp = std::pair<int32_t, uint32_t>;
}  // namespace

class PanoramaNode : public rclcpp::Node
{
public:
  PanoramaNode()
  : Node("panorama_node")
  {
    front_topic_ = declare_parameter<std::string>(
      "front_topic", "/sensors/camera/front/image_raw");
    left_topic_ = declare_parameter<std::string>(
      "left_topic", "/sensors/camera/left/image_raw");
    right_topic_ = declare_parameter<std::string>(
      "right_topic", "/sensors/camera/right/image_raw");
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "/perception/camera/panorama/image_raw");
    status_topic_ = declare_parameter<std::string>(
      "status_topic", "/perception/camera/panorama/status");
    calib_json_ = declare_parameter<std::string>("calib_json", "");
    intrinsic_dir_ = declare_parameter<std::string>("intrinsic_dir", "");
    sync_slop_ms_ = declare_parameter<double>("sync_slop_ms", 8.0);
    max_age_ms_ = declare_parameter<double>("max_age_ms", 200.0);
    publish_status_ = declare_parameter<bool>("publish_status", true);
    publish_only_when_subscribed_ =
      declare_parameter<bool>("publish_only_when_subscribed", true);
    input_compressed_ = declare_parameter<bool>("input_compressed", false);
    latest_fallback_ = declare_parameter<bool>("latest_fallback", false);
    seam_right_bias_deg_ = declare_parameter<double>("seam_right_bias_deg", 0.0);

    record_rtsp_url_ = declare_parameter<std::string>(
      "record_rtsp_url", "rtsp://127.0.0.1:8554/panorama");
    record_out_width_ = declare_parameter<int>("record_out_width", 0);
    record_out_height_ = declare_parameter<int>("record_out_height", 0);
    record_bitrate_ = declare_parameter<int>("record_bitrate", 8000000);
    record_fps_ = declare_parameter<int>("record_fps", 30);
    record_iframe_interval_ = declare_parameter<int>("record_iframe_interval", 30);
    record_idr_interval_ = declare_parameter<int>("record_idr_interval", 30);
    record_preset_level_ = declare_parameter<int>("record_preset_level", 1);
    record_control_rate_ = declare_parameter<int>("record_control_rate", 1);
    record_queue_depth_ = declare_parameter<int>("record_queue_depth", 3);
    record_warmup_ms_ = declare_parameter<int>("record_warmup_ms", 0);

    if (calib_json_.empty()) {
      calib_json_ = ament_index_cpp::get_package_share_directory("usv_panorama") +
        "/config/panorama_extrinsics.json";
    }
    if (intrinsic_dir_.empty()) {
      try {
        intrinsic_dir_ =
          ament_index_cpp::get_package_share_directory("usv_vision_gmsl_cpp");
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          get_logger(),
          "usv_vision_gmsl_cpp share not found (%s); use calib_json directory for intrinsics",
          e.what());
        intrinsic_dir_.clear();
      }
    }

    calib_ = usv_panorama::PanoramaCalib::load(calib_json_, intrinsic_dir_);
    build_luts();
#ifdef USV_PANORAMA_CUDA
    cuda_ = std::make_unique<usv_panorama::StitchCuda>(
      calib_.width, calib_.height, mapx_, mapy_, weight_);
    if (!cuda_ || !cuda_->available()) {
      cuda_.reset();
      RCLCPP_WARN(get_logger(), "CUDA stitcher unavailable, using CPU");
    } else {
      RCLCPP_INFO(get_logger(), "CUDA stitcher enabled");
    }
#endif

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = callback_group_;
    const std::array<std::string, 3> topics = {front_topic_, left_topic_, right_topic_};
    for (size_t i = 0; i < 3; ++i) {
      if (input_compressed_) {
        subs_comp_[i] = create_subscription<CompressedImage>(
          topics[i], qos,
          [this, i](const CompressedImage::ConstSharedPtr msg) {on_compressed(i, msg);},
          sub_opts);
      } else {
        subs_[i] = create_subscription<Image>(
          topics[i], qos,
          [this, i](const Image::ConstSharedPtr msg) {on_one(i, msg);}, sub_opts);
      }
    }

    // Reliable output so rviz / default subscribers can see it.
    pub_ = create_publisher<Image>(
      output_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    if (publish_status_) {
      status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, 10);
    }
#ifdef USV_PANORAMA_RECORD
    start_record_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/start_record",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {
        handle_start_record(response);
      });
    stop_record_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/stop_record",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {
        handle_stop_record(response);
      });
    RCLCPP_INFO(
      get_logger(), "recording services: ~/start_record, ~/stop_record -> %s",
      record_rtsp_url_.c_str());
#endif
    worker_ = std::thread(&PanoramaNode::worker_loop, this);

    last_status_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(
      get_logger(),
      "panorama ready: %dx%d, topics=%s,%s,%s, calib=%s",
      calib_.width, calib_.height, front_topic_.c_str(), left_topic_.c_str(),
      right_topic_.c_str(), calib_json_.c_str());
  }

  ~PanoramaNode() override
  {
    running_ = false;
    cv_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
#ifdef USV_PANORAMA_RECORD
    std::shared_ptr<usv_vision_gmsl_cpp::H264Streamer> streamer;
    {
      std::lock_guard<std::mutex> lock(record_mutex_);
      streamer = streamer_;
      streamer_.reset();
    }
    if (streamer) {
      streamer->stop();
    }
#endif
  }

private:
  struct Triplet
  {
    Image::ConstSharedPtr front;
    Image::ConstSharedPtr left;
    Image::ConstSharedPtr right;
  };

  void build_luts()
  {
    const int w = calib_.width;
    const int h = calib_.height;
    mapx_.resize(3);
    mapy_.resize(3);
    map1_.resize(3);
    map2_.resize(3);
    weight_.resize(3);
    for (int k = 0; k < 3; ++k) {
      mapx_[k].create(h, w, CV_32FC1);
      mapy_[k].create(h, w, CV_32FC1);
      weight_[k].create(h, w, CV_32FC1);
    }

    usv_panorama::CameraCalib * cams[3] = {
      calib_.front.get(), calib_.left.get(), calib_.right.get()};

    auto center_deg = [](const cv::Matx33d & R) {
        const cv::Vec3d z = R * cv::Vec3d(0, 0, 1);
        return std::atan2(z[0], z[2]) * 180.0 / kPi;
      };
    const double c_front = 0.0;
    const double c_left = center_deg(calib_.left->R);
    const double c_right = center_deg(calib_.right->R);
    const double b_left = 0.5 * (c_left + c_front);
    const double b_right = 0.5 * (c_front + c_right) + seam_right_bias_deg_;
    const double feather = std::max(1.0, calib_.feather_deg);

    auto sstep = [](double t) {
        t = std::clamp(t, 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
      };

    for (int y = 0; y < h; ++y) {
      const double pitch = std::atan((y - calib_.v0) / calib_.f_c);
      float * mx[3];
      float * my[3];
      float * ww[3];
      for (int k = 0; k < 3; ++k) {
        mx[k] = mapx_[k].ptr<float>(y);
        my[k] = mapy_[k].ptr<float>(y);
        ww[k] = weight_[k].ptr<float>(y);
      }
      for (int x = 0; x < w; ++x) {
        const double yaw = calib_.yaw_min_deg * kPi / 180.0 +
          (static_cast<double>(x) + 0.5) / calib_.f_c;
        const double cp = std::cos(pitch);
        const cv::Vec3d b(
          std::sin(yaw) * cp, std::sin(pitch), std::cos(yaw) * cp);
        const double yaw_deg = yaw * 180.0 / kPi;

        const double wl = sstep((b_left + feather / 2.0 - yaw_deg) / feather);
        const double wr = sstep((yaw_deg - (b_right - feather / 2.0)) / feather);
        const double wf = std::clamp(1.0 - wl - wr, 0.0, 1.0);
        const double win[3] = {wf, wl, wr};

        double sum = 0.0;
        double wout[3] = {0.0, 0.0, 0.0};
        for (int k = 0; k < 3; ++k) {
          const cv::Vec3d bi = cams[k]->R.t() * b;
          double u = 0.0;
          double v = 0.0;
          const bool ok = cams[k]->fisheye.project(bi, u, v);
          if (ok && u >= 0.0 && u <= cams[k]->fisheye.width() - 1.0 &&
            v >= 0.0 && v <= cams[k]->fisheye.height() - 1.0)
          {
            mx[k][x] = static_cast<float>(u);
            my[k][x] = static_cast<float>(v);
            wout[k] = win[k];
            sum += win[k];
          } else {
            mx[k][x] = 0.0F;
            my[k][x] = 0.0F;
            wout[k] = 0.0;
          }
        }
        if (sum > 1e-9) {
          for (int k = 0; k < 3; ++k) {
            ww[k][x] = static_cast<float>(wout[k] / sum);
          }
        } else {
          for (int k = 0; k < 3; ++k) {
            ww[k][x] = 0.0F;
          }
        }
      }
    }

    for (int k = 0; k < 3; ++k) {
      cv::convertMaps(mapx_[k], mapy_[k], map1_[k], map2_[k], CV_16SC2, false);
      cv::Mat mask = weight_[k] > 0.0F;
      std::vector<cv::Point> pts;
      cv::findNonZero(mask, pts);
      roi_[k] = pts.empty() ? cv::Rect(0, 0, 1, 1) : cv::boundingRect(pts);
      RCLCPP_INFO(
        get_logger(), "camera %d ROI: x=%d y=%d w=%d h=%d",
        k, roi_[k].x, roi_[k].y, roi_[k].width, roi_[k].height);
    }
    RCLCPP_INFO(
      get_logger(), "LUT built: %dx%d, centers left=%.2f right=%.2f",
      w, h, c_left, c_right);
  }

  void on_compressed(int idx, const CompressedImage::ConstSharedPtr & msg)
  {
    cv::Mat img = cv::imdecode(msg->data, cv::IMREAD_COLOR);
    if (img.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "failed to decode compressed image");
      return;
    }
    auto image = std::make_shared<Image>();
    image->header = msg->header;
    image->height = static_cast<uint32_t>(img.rows);
    image->width = static_cast<uint32_t>(img.cols);
    image->encoding = "bgr8";
    image->is_bigendian = 0;
    image->step = static_cast<uint32_t>(img.step);
    image->data.assign(
      img.data, img.data + static_cast<size_t>(img.step) * static_cast<size_t>(img.rows));
    on_one(idx, image);
  }

  void on_one(int idx, const Image::ConstSharedPtr & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    in_frames_[idx].fetch_add(1, std::memory_order_relaxed);
    const Stamp key{msg->header.stamp.sec, msg->header.stamp.nanosec};
    auto & buf = buffers_[idx];
    buf[key] = msg;
    while (buf.size() > 4) {
      buf.erase(buf.begin());
    }

    const double slop = std::max(0.001, sync_slop_ms_ / 1000.0);
    auto stamp_sec = [](const Stamp & s) {
        return static_cast<double>(s.first) + 1e-9 * static_cast<double>(s.second);
      };
    auto nearest = [&](const std::map<Stamp, Image::ConstSharedPtr> & m,
        double t, Image::ConstSharedPtr & out) {
        double best = 1e9;
        for (const auto & kv : m) {
          const double d = std::abs(stamp_sec(kv.first) - t);
          if (d < best) {
            best = d;
            out = kv.second;
          }
        }
        return best;
      };

    bool found = false;
    Stamp best_key{};
    double best_skew = 1e9;
    Image::ConstSharedPtr best_left;
    Image::ConstSharedPtr best_right;
    for (const auto & kv : buffers_[0]) {
      const double tf = stamp_sec(kv.first);
      Image::ConstSharedPtr lm;
      Image::ConstSharedPtr rm;
      const double dl = nearest(buffers_[1], tf, lm);
      const double dr = nearest(buffers_[2], tf, rm);
      const double skew = std::max(dl, dr);
      if (dl <= slop && dr <= slop && skew < best_skew) {
        best_skew = skew;
        best_key = kv.first;
        best_left = lm;
        best_right = rm;
        found = true;
      }
    }
    // 实船某些相机 header stamp 会跳变；配对失败时用三路最新帧兜底，保证实时输出。
    if (!found && latest_fallback_ && !buffers_[0].empty() &&
      !buffers_[1].empty() && !buffers_[2].empty())
    {
      best_key = buffers_[0].rbegin()->first;
      best_left = buffers_[1].rbegin()->second;
      best_right = buffers_[2].rbegin()->second;
      found = true;
    }
    if (found) {
      ready_ = Triplet{buffers_[0].at(best_key), best_left, best_right};
      triplet_frames_.fetch_add(1, std::memory_order_relaxed);
      for (auto & b : buffers_) {
        auto end = b.upper_bound(best_key);
        b.erase(b.begin(), end);
      }
      cv_.notify_one();
    }
  }

  void worker_loop()
  {
    while (running_) {
      Triplet triplet;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait_for(lock, std::chrono::milliseconds(100), [this] {
            return ready_.has_value() || !running_;
        });
        if (!running_) {
          break;
        }
        if (!ready_) {
          continue;
        }
        triplet = *ready_;
        ready_.reset();
      }
      process(triplet);
    }
  }

  void process(const Triplet & triplet)
  {
    const auto t_start = std::chrono::steady_clock::now();
    const double tf = triplet.front->header.stamp.sec + 1e-9 * triplet.front->header.stamp.nanosec;
    const double tl = triplet.left->header.stamp.sec + 1e-9 * triplet.left->header.stamp.nanosec;
    const double tr = triplet.right->header.stamp.sec + 1e-9 * triplet.right->header.stamp.nanosec;
    const double skew_ms = 1000.0 *
      std::max({std::abs(tl - tf), std::abs(tr - tf)});
    last_skew_ms_ = skew_ms;
    if (skew_ms > max_age_ms_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "drop triplet: stamp skew %.1f ms > %.1f ms", skew_ms, max_age_ms_);
      return;
    }

    if (triplet.front->encoding != "bgr8" || triplet.left->encoding != "bgr8" ||
      triplet.right->encoding != "bgr8")
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000, "unsupported encoding %s/%s/%s",
        triplet.front->encoding.c_str(), triplet.left->encoding.c_str(),
        triplet.right->encoding.c_str());
      return;
    }
    auto to_mat = [](const Image::ConstSharedPtr & m) {
        return cv::Mat(
          static_cast<int>(m->height), static_cast<int>(m->width), CV_8UC3,
          const_cast<uchar *>(m->data.data()), static_cast<size_t>(m->step));
      };
    const cv::Mat img_front = to_mat(triplet.front);
    const cv::Mat img_left = to_mat(triplet.left);
    const cv::Mat img_right = to_mat(triplet.right);

    bool gpu_ok = false;
#ifdef USV_PANORAMA_CUDA
    if (cuda_) {
      gpu_ok = cuda_->stitch(img_front, img_left, img_right, out_);
    }
#endif
    if (!gpu_ok) {
      if (r0_.size() != cv::Size(calib_.width, calib_.height)) {
        r0_.create(calib_.height, calib_.width, CV_8UC3);
        r1_.create(calib_.height, calib_.width, CV_8UC3);
        r2_.create(calib_.height, calib_.width, CV_8UC3);
      }
      for (int k = 0; k < 3; ++k) {
        const cv::Mat & src =
          (k == 0) ? img_front : ((k == 1) ? img_left : img_right);
        cv::Mat & dst_full = (k == 0) ? r0_ : ((k == 1) ? r1_ : r2_);
        cv::Mat tmp;
        cv::remap(
          src, tmp, mapx_[k](roi_[k]), mapy_[k](roi_[k]), cv::INTER_LINEAR,
          cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
        tmp.copyTo(dst_full(roi_[k]));
      }
      blend();
    }

    if (!publish_only_when_subscribed_ || pub_->get_subscription_count() > 0) {
      auto out_msg = std::make_unique<Image>();
      out_msg->header = triplet.front->header;
      out_msg->header.frame_id = "panorama";
      out_msg->height = static_cast<uint32_t>(out_.rows);
      out_msg->width = static_cast<uint32_t>(out_.cols);
      out_msg->encoding = "bgr8";
      out_msg->is_bigendian = 0;
      out_msg->step = static_cast<uint32_t>(out_.step);
      out_msg->data.resize(static_cast<size_t>(out_.step) * out_.rows);
      std::memcpy(out_msg->data.data(), out_.data, out_msg->data.size());
      pub_->publish(std::move(out_msg));
    }

#ifdef USV_PANORAMA_RECORD
    push_stream_frame();
#endif

    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t_start).count();
    ++out_frames_;
    ++proc_frames_;
    total_ms_ += ms;

    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - last_status_).count();
    if (dt >= 2.0) {
      const double fps = static_cast<double>(out_frames_ - last_out_frames_) / dt;
      const double avg_ms = proc_frames_ > 0 ? total_ms_ / proc_frames_ : 0.0;
      std::ostringstream ins;
      double in_fps[3] = {0.0, 0.0, 0.0};
      for (int i = 0; i < 3; ++i) {
        const uint64_t cur = in_frames_[i].load(std::memory_order_relaxed);
        in_fps[i] = static_cast<double>(cur - last_in_[i]) / dt;
        last_in_[i] = cur;
        ins << in_fps[i] << (i < 2 ? "/" : "");
      }
      const uint64_t tc = triplet_frames_.load(std::memory_order_relaxed);
      const double trip_fps = static_cast<double>(tc - last_triplets_) / dt;
      last_triplets_ = tc;
      RCLCPP_INFO(
        get_logger(),
        "panorama %.1f fps, in=%s, tri=%.1f, avg %.2f ms, last skew %.2f ms, frames %lu",
        fps, ins.str().c_str(), trip_fps, avg_ms, last_skew_ms_,
        static_cast<unsigned long>(out_frames_));
      if (status_pub_) {
        std::ostringstream ss;
        ss << "{\"state\":\"running\",\"out_fps\":" << fps
           << ",\"avg_ms\":" << avg_ms
           << ",\"skew_ms\":" << last_skew_ms_
           << ",\"width\":" << calib_.width
           << ",\"height\":" << calib_.height
           << ",\"recording\":" << (recording_.load() ? "true" : "false")
           << ",\"frames\":" << out_frames_ << "}";
        std_msgs::msg::String status;
        status.data = ss.str();
        status_pub_->publish(status);
      }
      last_status_ = now;
      last_out_frames_ = out_frames_;
      proc_frames_ = 0;
      total_ms_ = 0.0;
    }
  }

#ifdef USV_PANORAMA_RECORD
  static int align16_floor(int v)
  {
    return std::max(16, (v / 16) * 16);
  }

  void handle_start_record(
    const std::shared_ptr<std_srvs::srv::Trigger::Response> & response)
  {
    std::lock_guard<std::mutex> lock(record_mutex_);
    if (streamer_) {
      response->success = true;
      response->message = "already recording to " + record_rtsp_url_;
      return;
    }
    auto streamer = std::make_shared<usv_vision_gmsl_cpp::H264Streamer>();
    usv_vision_gmsl_cpp::H264StreamerOptions opts;
    opts.rtsp_url = record_rtsp_url_;
    opts.width = calib_.width;
    opts.height = calib_.height;
    opts.out_width = record_out_width_ > 0
      ? record_out_width_ : align16_floor(calib_.width);
    // H.264/NVENC 要求 16 对齐；2784x1317 会裁到 1312，避免编码器拒绝奇数高度。
    opts.out_height = record_out_height_ > 0
      ? record_out_height_ : align16_floor(calib_.height);
    // 证据录像按帧号打时间戳：编码器启动的等待不会在文件里形成空洞。
    opts.use_sequence_timestamps = true;
    opts.startup_warmup_sec = std::max(0, record_warmup_ms_) / 1000.0;
    opts.fps = record_fps_;
    opts.bitrate = record_bitrate_;
    opts.iframe_interval = record_iframe_interval_;
    opts.idr_interval = record_idr_interval_;
    opts.preset_level = record_preset_level_;
    opts.control_rate = record_control_rate_;
    opts.queue_depth = static_cast<size_t>(std::max(1, record_queue_depth_));

    std::string err;
    if (!streamer->start(opts, &err)) {
      response->success = false;
      response->message = "start_record failed: " + err;
      return;
    }
    streamer_ = streamer;
    recording_.store(true);
    RCLCPP_INFO(
      get_logger(), "recording started: %s, canvas=%dx%d -> enc=%dx%d @%d, %d kbps",
      opts.rtsp_url.c_str(), opts.width, opts.height, opts.out_width, opts.out_height,
      opts.fps, opts.bitrate / 1000);
    std::ostringstream msg;
    msg << "recording started: " << opts.rtsp_url
        << " (" << opts.out_width << "x" << opts.out_height
        << " @" << opts.fps << ", " << opts.bitrate / 1000 << " kbps)";
    response->success = true;
    response->message = msg.str();
  }

  void handle_stop_record(
    const std::shared_ptr<std_srvs::srv::Trigger::Response> & response)
  {
    std::shared_ptr<usv_vision_gmsl_cpp::H264Streamer> streamer;
    {
      std::lock_guard<std::mutex> lock(record_mutex_);
      streamer = streamer_;
      streamer_.reset();
      recording_.store(false);
    }
    if (!streamer) {
      response->success = true;
      response->message = "not recording";
      return;
    }
    const uint64_t pushed = streamer->pushed();
    const uint64_t dropped = streamer->dropped();
    streamer->stop();
    RCLCPP_INFO(
      get_logger(), "recording stopped: pushed=%lu dropped=%lu",
      static_cast<unsigned long>(pushed), static_cast<unsigned long>(dropped));
    std::ostringstream msg;
    msg << "recording stopped: pushed=" << pushed << " dropped=" << dropped;
    response->success = true;
    response->message = msg.str();
  }

  void push_stream_frame()
  {
    std::shared_ptr<usv_vision_gmsl_cpp::H264Streamer> streamer;
    {
      std::lock_guard<std::mutex> lock(record_mutex_);
      streamer = streamer_;
    }
    if (!streamer || out_.empty()) {
      return;
    }
    cv::cvtColor(out_, stream_bgra_, cv::COLOR_BGR2BGRA);
    streamer->push(stream_bgra_);
  }
#endif

  void blend()
  {
    out_.create(calib_.height, calib_.width, CV_8UC3);
    const int w = calib_.width;
    cv::parallel_for_(cv::Range(0, calib_.height), [&](const cv::Range & range) {
        for (int y = range.start; y < range.end; ++y) {
          const uchar * p0 = r0_.ptr<uchar>(y);
          const uchar * p1 = r1_.ptr<uchar>(y);
          const uchar * p2 = r2_.ptr<uchar>(y);
          const float * a0 = weight_[0].ptr<float>(y);
          const float * a1 = weight_[1].ptr<float>(y);
          const float * a2 = weight_[2].ptr<float>(y);
          uchar * o = out_.ptr<uchar>(y);
          for (int x = 0; x < w; ++x) {
            const int i = 3 * x;
            const float w0 = a0[x];
            const float w1 = a1[x];
            const float w2 = a2[x];
            o[i + 0] = cv::saturate_cast<uchar>(
              w0 * p0[i + 0] + w1 * p1[i + 0] + w2 * p2[i + 0]);
            o[i + 1] = cv::saturate_cast<uchar>(
              w0 * p0[i + 1] + w1 * p1[i + 1] + w2 * p2[i + 1]);
            o[i + 2] = cv::saturate_cast<uchar>(
              w0 * p0[i + 2] + w1 * p1[i + 2] + w2 * p2[i + 2]);
          }
        }
      });
  }

  std::string front_topic_;
  std::string left_topic_;
  std::string right_topic_;
  std::string output_topic_;
  std::string status_topic_;
  std::string calib_json_;
  std::string intrinsic_dir_;
  double sync_slop_ms_ = 8.0;
  double max_age_ms_ = 200.0;
  bool publish_status_ = true;
  bool publish_only_when_subscribed_ = true;
  bool input_compressed_ = false;
  bool latest_fallback_ = false;
  double seam_right_bias_deg_ = 0.0;

  std::string record_rtsp_url_;
  int record_out_width_ = 0;
  int record_out_height_ = 0;
  int record_bitrate_ = 8000000;
  int record_fps_ = 30;
  int record_iframe_interval_ = 30;
  int record_idr_interval_ = 30;
  int record_preset_level_ = 1;
  int record_control_rate_ = 1;
  int record_queue_depth_ = 3;
  int record_warmup_ms_ = 0;
  std::atomic<bool> recording_{false};

  usv_panorama::PanoramaCalib calib_;
  std::vector<cv::Mat> mapx_;
  std::vector<cv::Mat> mapy_;
  std::vector<cv::Mat> map1_;
  std::vector<cv::Mat> map2_;
  std::vector<cv::Mat> weight_;
  std::array<cv::Rect, 3> roi_ = {
    cv::Rect(0, 0, 1, 1), cv::Rect(0, 0, 1, 1), cv::Rect(0, 0, 1, 1)};
  cv::Mat r0_;
  cv::Mat r1_;
  cv::Mat r2_;
  cv::Mat out_;
#ifdef USV_PANORAMA_CUDA
  std::unique_ptr<usv_panorama::StitchCuda> cuda_;
#endif

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  std::array<rclcpp::Subscription<Image>::SharedPtr, 3> subs_;
  std::array<rclcpp::Subscription<CompressedImage>::SharedPtr, 3> subs_comp_;
  rclcpp::Publisher<Image>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
#ifdef USV_PANORAMA_RECORD
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_record_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_record_srv_;
  std::shared_ptr<usv_vision_gmsl_cpp::H264Streamer> streamer_;
  std::mutex record_mutex_;
  cv::Mat stream_bgra_;
#endif

  std::array<std::map<Stamp, Image::ConstSharedPtr>, 3> buffers_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<Triplet> ready_;
  std::thread worker_;
  std::atomic<bool> running_{true};

  std::chrono::steady_clock::time_point last_status_;
  uint64_t out_frames_ = 0;
  uint64_t last_out_frames_ = 0;
  uint64_t proc_frames_ = 0;
  double total_ms_ = 0.0;
  double last_skew_ms_ = 0.0;
  std::array<std::atomic<uint64_t>, 3> in_frames_{};
  std::array<uint64_t, 3> last_in_{0, 0, 0};
  std::atomic<uint64_t> triplet_frames_{0};
  uint64_t last_triplets_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PanoramaNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
