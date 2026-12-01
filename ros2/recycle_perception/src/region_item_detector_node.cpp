// 받침대·수거함 영역 위 물품 탐지 (깊이 + TF, 학습 모델 없음).
//
// 깊이 픽셀을 map 좌표로 옮겨, 지도에 고정된 영역(받침대 윗면, 수거함 바닥) 위로 솟은 점을 영역별로 모은다.
// 높이로 클래스를 정한다 (예: 종이팩 < 0.115 m < 캔 < 0.17 m < 페트).
//   받침대 → /recycle/objects      (mission 이 목표로 사용, source_label = 영역 이름)
//   수거함 → /recycle/bin_objects  (놓은 뒤 확인)
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "recycle_perception/depth_projection.hpp"
#include "recycle_perception/region_items.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace recycle_perception
{

using recycle_interfaces::msg::DetectedObject;
using recycle_interfaces::msg::DetectedObjectArray;

class RegionItemDetector : public rclcpp::Node
{
public:
  RegionItemDetector()
  : Node("region_item_detector")
  {
    map_frame_ = declare_parameter("map_frame", std::string("map"));
    output_frame_ = declare_parameter("output_frame", std::string("odom"));
    stride_ = std::max(1, static_cast<int>(declare_parameter("pixel_stride", 3)));
    max_range_ = declare_parameter("max_range_m", 2.5);
    min_range_ = declare_parameter("min_range_m", 0.2);
    depth_unit_ = declare_parameter("depth_unit_m", 0.001);
    period_ = 1.0 / declare_parameter("max_rate_hz", 5.0);
    params_.edge_margin = declare_parameter("edge_margin_m", params_.edge_margin);
    params_.min_height = declare_parameter("min_height_m", params_.min_height);
    params_.min_points = static_cast<int>(declare_parameter("min_points", static_cast<int64_t>(params_.min_points)));
    for (const auto & s : declare_parameter("regions", std::vector<std::string>{})) {
      const auto r = parse_region(s);
      if (!r) {
        throw std::invalid_argument("regions 형식 오류 (이름:stand|bin:cx,cy,yaw_deg,half_x,half_y,surface_z): " + s);
      }
      regions_.push_back(*r);
    }
    for (const auto & s : declare_parameter("height_classes", std::vector<std::string>{})) {
      const auto c = parse_height_class(s);
      if (!c) {
        throw std::invalid_argument("height_classes 형식 오류 (클래스:lo:hi[:center_offset]): " + s);
      }
      classes_.push_back(*c);
    }
    if (regions_.empty()) {
      RCLCPP_WARN(get_logger(), "regions 가 비어 있어 아무것도 찾지 않습니다");
    }
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    stands_pub_ = create_publisher<DetectedObjectArray>(declare_parameter("stand_topic", std::string("/recycle/objects")), 10);
    bins_pub_ = create_publisher<DetectedObjectArray>(declare_parameter("bin_topic", std::string("/recycle/bin_objects")), 10);
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      declare_parameter("camera_info_topic", std::string("/camera/color/camera_info")), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        info_ = m;
      });
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
      declare_parameter("depth_topic", std::string("/camera/aligned_depth_to_color/image_raw")),
      rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Image::ConstSharedPtr m) {on_depth(m);});
    RCLCPP_INFO(get_logger(), "영역 %zu 개, 높이 클래스 %zu 개 → %s 기준", regions_.size(), classes_.size(),
      output_frame_.c_str());
  }

private:
  void on_depth(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
    if (last_ && (stamp - *last_).seconds() < period_) {
      return;
    }
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      info = info_;
    }
    if (!info) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "camera_info 를 아직 받지 못함");
      return;
    }
    const auto enc = parse_depth_encoding(msg->encoding);
    if (!enc || msg->is_bigendian) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "지원하지 않는 깊이 인코딩: %s", msg->encoding.c_str());
      return;
    }
    Eigen::Isometry3d map_T_cam, out_T_map;
    try {
      map_T_cam = tf2::transformToEigen(tf_buffer_->lookupTransform(map_frame_, msg->header.frame_id, stamp,
          rclcpp::Duration::from_seconds(0.1)));
      out_T_map = tf2::transformToEigen(tf_buffer_->lookupTransform(output_frame_, map_frame_, stamp,
          rclcpp::Duration::from_seconds(0.1)));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF 실패, 프레임 버림: %s", e.what());
      return;
    }
    last_ = stamp;
    DepthView view{msg->data.data(), static_cast<int>(msg->width), static_cast<int>(msg->height), msg->step, *enc,
      depth_unit_};
    const double fx = info->k[0], fy = info->k[4], cx = info->k[2], cy = info->k[5];
    RegionAccumulator acc(regions_, params_);
    for (int v = 0; v < view.height; v += stride_) {
      for (int u = 0; u < view.width; u += stride_) {
        const double z = view.at(u, v);
        if (z < min_range_ || z > max_range_) {
          continue;
        }
        acc.add(map_T_cam * Eigen::Vector3d((u - cx) * z / fx, (v - cy) * z / fy, z));
      }
    }
    DetectedObjectArray stands, bins;
    stands.header.stamp = bins.header.stamp = msg->header.stamp;
    stands.header.frame_id = bins.header.frame_id = output_frame_;
    for (const auto & it : acc.items(classes_, map_T_cam.translation())) {
      DetectedObject o;
      o.class_name = it.class_name;
      o.source_label = it.region;
      o.score = static_cast<float>(std::min(1.0, it.points / 150.0));
      const Eigen::Vector3d p = out_T_map * it.center;
      o.position.x = p.x();
      o.position.y = p.y();
      o.position.z = p.z();
      o.width_m = static_cast<float>(it.width);
      o.height_m = static_cast<float>(it.height);
      (it.kind == "bin" ? bins : stands).objects.push_back(o);
    }
    stands_pub_->publish(stands);  // 빈 배열도 발행 (물체가 사라졌는지 확인용)
    bins_pub_->publish(bins);
  }

  std::string map_frame_, output_frame_;
  int stride_;
  double max_range_, min_range_, depth_unit_, period_;
  RegionParams params_;
  std::vector<Region> regions_;
  std::vector<HeightClass> classes_;
  std::optional<rclcpp::Time> last_;
  std::mutex mutex_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<DetectedObjectArray>::SharedPtr stands_pub_, bins_pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
};

}  // namespace recycle_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<recycle_perception::RegionItemDetector>());
  rclcpp::shutdown();
  return 0;
}
