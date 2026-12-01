// object_localizer: 2D 탐지 + aligned depth + camera_info → target_frame(기본 odom) 3D 위치.
// detections 와 depth 는 ApproximateTime 으로 맞추고, camera_info 는 최신값을 쓴다.
#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "message_filters/subscriber.hpp"
#include "message_filters/sync_policies/approximate_time.hpp"
#include "message_filters/synchronizer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "recycle_perception/depth_projection.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

namespace recycle_perception
{

using vision_msgs::msg::Detection2DArray;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::CameraInfo;
using recycle_interfaces::msg::DetectedObject;
using recycle_interfaces::msg::DetectedObjectArray;

class ObjectLocalizer : public rclcpp::Node
{
  using Policy = message_filters::sync_policies::ApproximateTime<Detection2DArray, Image>;

public:
  explicit ObjectLocalizer(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
  : Node("object_localizer", opts)
  {
    const auto det_topic = declare_parameter<std::string>(
      "detections_topic", "/recycle/detections_2d");
    const auto depth_topic = declare_parameter<std::string>(
      "depth_topic", "/camera/aligned_depth_to_color/image_raw");
    const auto info_topic = declare_parameter<std::string>(
      "camera_info_topic", "/camera/color/camera_info");
    target_frame_ = declare_parameter<std::string>("target_frame", "odom");
    roi_.roi_scale = declare_parameter<double>("roi_scale", 0.5);
    roi_.min_valid_ratio = declare_parameter<double>("min_valid_ratio", 0.2);
    roi_.min_depth_m = declare_parameter<double>("min_depth_m", 0.2);
    roi_.max_depth_m = declare_parameter<double>("max_depth_m", 3.0);
    depth_unit_m_ = declare_parameter<double>("depth_unit_m", 0.001);  // 16UC1 한 단위 [m]
    tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.1);
    // 카메라가 보는 것은 물체 앞면이다. 클래스별로 시선 방향으로 이만큼 밀어 물체 중심을 낸다 ("클래스:거리[m]").
    for (const auto & item : declare_parameter<std::vector<std::string>>("center_offsets", std::vector<std::string>{})) {
      const auto colon = item.find(':');
      if (colon == std::string::npos) {
        throw std::invalid_argument("center_offsets 형식은 \"클래스:거리\": " + item);
      }
      center_offsets_[item.substr(0, colon)] = std::stod(item.substr(colon + 1));
    }
    const int queue = declare_parameter<int>("sync_queue_size", 30);
    const double max_interval = declare_parameter<double>("sync_max_interval_s", 0.1);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    info_sub_ = create_subscription<CameraInfo>(
      info_topic, rclcpp::SensorDataQoS(),
      [this](CameraInfo::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(info_mtx_);
        info_ = m;
      });

    det_sub_.subscribe(this, det_topic, rclcpp::QoS(10));
    depth_sub_.subscribe(this, depth_topic, rclcpp::SensorDataQoS());
    sync_ = std::make_shared<message_filters::Synchronizer<Policy>>(
      Policy(static_cast<uint32_t>(std::max(queue, 2))), det_sub_, depth_sub_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(max_interval));
    sync_->registerCallback(
      std::bind(&ObjectLocalizer::on_synced, this, std::placeholders::_1, std::placeholders::_2));

    pub_ = create_publisher<DetectedObjectArray>("/recycle/objects", 10);
    RCLCPP_INFO(get_logger(), "%s + %s + %s → /recycle/objects (frame %s)", det_topic.c_str(),
      depth_topic.c_str(), info_topic.c_str(), target_frame_.c_str());
  }

private:
  void on_synced(const Detection2DArray::ConstSharedPtr & dets, const Image::ConstSharedPtr & depth)
  {
    CameraInfo::ConstSharedPtr info;
    {
      std::lock_guard<std::mutex> lk(info_mtx_);
      info = info_;
    }
    if (!info) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "camera_info 를 아직 받지 못함");
      return;
    }
    const Intrinsics k{info->k[0], info->k[4], info->k[2], info->k[5]};
    if (!k.valid()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "camera_info K 가 유효하지 않음");
      return;
    }
    if (info->width != depth->width || info->height != depth->height) {
      // aligned depth 는 color 와 해상도가 같아야 한다. 다르면 intrinsics 가 맞지 않음
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "camera_info %ux%u 와 깊이 %ux%u 해상도가 다름 → 버림", info->width, info->height,
        depth->width, depth->height);
      return;
    }
    const auto enc = parse_depth_encoding(depth->encoding);
    if (!enc || depth->is_bigendian) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "지원하지 않는 깊이 인코딩 %s (16UC1/32FC1 little-endian 만)", depth->encoding.c_str());
      return;
    }
    const std::size_t bpp = (*enc == DepthView::Encoding::U16_MM) ? 2 : 4;
    if (depth->step < depth->width * bpp || depth->data.size() < depth->step * depth->height) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "깊이 이미지 크기 불일치");
      return;
    }
    const std::string & src_frame = depth->header.frame_id;
    if (!dets->header.frame_id.empty() && dets->header.frame_id != src_frame) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
        "탐지 frame(%s) 과 깊이 frame(%s) 이 다름. aligned depth 인지 확인 (깊이 frame 사용)",
        dets->header.frame_id.c_str(), src_frame.c_str());
    }

    const DepthView view{depth->data.data(), static_cast<int>(depth->width),
      static_cast<int>(depth->height), depth->step, *enc, depth_unit_m_};

    DetectedObjectArray out;
    out.header.stamp = dets->header.stamp;
    out.header.frame_id = target_frame_;

    geometry_msgs::msg::TransformStamped tf;
    const bool need_tf = target_frame_ != src_frame;
    if (need_tf && !dets->detections.empty()) {
      try {
        tf = tf_buffer_->lookupTransform(target_frame_, src_frame,
          rclcpp::Time(dets->header.stamp), rclcpp::Duration::from_seconds(tf_timeout_s_));
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "TF %s → %s 실패, 프레임 버림: %s", src_frame.c_str(), target_frame_.c_str(), e.what());
        return;
      }
    }

    for (const auto & d : dets->detections) {
      if (d.results.empty()) {
        continue;
      }
      const BBox box{d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x,
        d.bbox.size_y};
      const RoiDepth r = roi_median_depth(view, box, roi_);
      if (!r.ok) {
        RCLCPP_DEBUG(get_logger(), "%s 버림: %s (비율 %.2f, 깊이 %.2f)",
          d.results[0].hypothesis.class_id.c_str(), r.reason.c_str(), r.valid_ratio, r.depth_m);
        continue;
      }
      Point3 p = backproject(box.cu, box.cv, r.depth_m, k);
      const auto off = center_offsets_.find(d.results[0].hypothesis.class_id);
      if (off != center_offsets_.end()) {
        p = push_along_ray(p, off->second);
      }

      geometry_msgs::msg::PointStamped ps, pt;
      ps.header.frame_id = src_frame;
      ps.header.stamp = dets->header.stamp;
      ps.point.x = p.x;
      ps.point.y = p.y;
      ps.point.z = p.z;
      if (need_tf) {
        tf2::doTransform(ps, pt, tf);
      } else {
        pt = ps;
      }

      DetectedObject o;
      o.class_name = d.results[0].hypothesis.class_id;
      o.source_label = d.id;
      o.score = static_cast<float>(d.results[0].hypothesis.score);
      o.position = pt.point;
      o.width_m = static_cast<float>(box.w * r.depth_m / k.fx);
      o.height_m = static_cast<float>(box.h * r.depth_m / k.fy);
      const int wmax = static_cast<int>(depth->width) - 1;
      const int hmax = static_cast<int>(depth->height) - 1;
      o.u_min = std::clamp(static_cast<int>(std::lround(box.cu - box.w / 2)), 0, wmax);
      o.v_min = std::clamp(static_cast<int>(std::lround(box.cv - box.h / 2)), 0, hmax);
      o.u_max = std::clamp(static_cast<int>(std::lround(box.cu + box.w / 2)), 0, wmax);
      o.v_max = std::clamp(static_cast<int>(std::lround(box.cv + box.h / 2)), 0, hmax);
      out.objects.push_back(o);
    }
    pub_->publish(out);
  }

  std::string target_frame_;
  RoiParams roi_;
  double depth_unit_m_{0.001};
  double tf_timeout_s_{0.1};
  std::map<std::string, double> center_offsets_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  std::mutex info_mtx_;
  CameraInfo::ConstSharedPtr info_;
  message_filters::Subscriber<Detection2DArray> det_sub_;
  message_filters::Subscriber<Image> depth_sub_;
  std::shared_ptr<message_filters::Synchronizer<Policy>> sync_;
  rclcpp::Publisher<DetectedObjectArray>::SharedPtr pub_;
};

}  // namespace recycle_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<recycle_perception::ObjectLocalizer>());
  rclcpp::shutdown();
  return 0;
}
