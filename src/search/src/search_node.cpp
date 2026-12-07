#include "geometry.hpp"
#include "waypoints.hpp"

#include <atomic>
#include <chrono>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <navigation/navigation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

using namespace std::chrono_literals;

namespace {

using Image = sensor_msgs::msg::Image;
using CameraInfo = sensor_msgs::msg::CameraInfo;
using Detections = vision_msgs::msg::Detection2DArray;
using Pose = geometry_msgs::msg::Pose;
using Marker = visualization_msgs::msg::Marker;
using MarkerArray = visualization_msgs::msg::MarkerArray;

constexpr double turn_step = 1.0471975511965976;  // 60 degrees, with overlap in the camera FOV.
constexpr std::int64_t depth_slop_ns = 40'000'000;
constexpr std::int64_t pair_wait_ns = 3'000'000'000;

Pose make_pose(double x, double y, double yaw)
{
  Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.orientation.z = std::sin(yaw / 2);
  pose.orientation.w = std::cos(yaw / 2);
  return pose;
}

class Search : public rclcpp::Node {
public:
  Search()
  : Node("warehouse_search"),
    tf_(get_clock()),
    listener_(tf_, this, false),
    base_frame_(declare_parameter("base_frame", std::string("base_footprint"))),
    optical_frame_override_(declare_parameter("optical_frame_override", std::string(""))),
    max_depth_(declare_parameter("max_depth_m", 8.0)),
    dwell_(declare_parameter("spin_dwell_sec", 1.0)),
    navigate_(declare_parameter("navigate", true))
  {
    if (!std::isfinite(max_depth_) || max_depth_ <= 0.3 ||
      !std::isfinite(dwell_) || dwell_ < 0.0)
    {
      throw std::invalid_argument("Set max_depth_m above 0.3 and spin_dwell_sec nonnegative");
    }

    const auto depth_topic = declare_parameter("depth_topic", std::string("/rgbd_camera/depth_image"));
    const auto info_topic = declare_parameter("info_topic", std::string("/rgbd_camera/camera_info"));
    depth_sub_ = create_subscription<Image>(depth_topic, rclcpp::SensorDataQoS(),
      [this](Image::ConstSharedPtr msg) {
        depth_frames_.push_back(msg);
        if (depth_frames_.size() > 64) {
          depth_frames_.pop_front();
        }
      });
    info_sub_ = create_subscription<CameraInfo>(info_topic, rclcpp::SensorDataQoS(),
      [this](CameraInfo::ConstSharedPtr msg) {calibration_ = msg;});
    detection_sub_ = create_subscription<Detections>("/search/detections", 10,
      [this](Detections::ConstSharedPtr msg) {
        if (finished_ || (navigate_ && !searching_)) {
          return;
        }
        if (!msg->detections.empty()) {
          pending_.push_back(msg);
          if (pending_.size() > 30) {
            pending_.pop_front();
          }
        }
      });
    // A separate subscription is unnecessary: readiness checks for the detector publisher.
    markers_ = create_publisher<MarkerArray>(
      "/search/markers", rclcpp::QoS(1).transient_local());
    navigate_probe_ = rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
      this, "navigate_to_pose");
    spin_probe_ = rclcpp_action::create_client<nav2_msgs::action::Spin>(this, "spin");

    timer_ = create_wall_timer(50ms, [this]() {process_pending();});
    publish_route();
    RCLCPP_INFO(get_logger(), "Listening for detections and aligned RGB-D frames");
  }

  bool navigates() const {return navigate_;}

  std::optional<Pose> wait_for_start()
  {
    const auto deadline = std::chrono::steady_clock::now() + 90s;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (navigate_probe_->action_server_is_ready() && spin_probe_->action_server_is_ready() &&
        count_publishers("/search/detections") > 0 && camera_ready_)
      {
        try {
          const auto pose_tf = tf_.lookupTransform("map", base_frame_, tf2::TimePointZero);
          Pose pose;
          pose.position.x = pose_tf.transform.translation.x;
          pose.position.y = pose_tf.transform.translation.y;
          pose.orientation = pose_tf.transform.rotation;
          return pose;
        } catch (const tf2::TransformException &) {
          // AMCL will publish map -> odom once localized.
        }
      }
      std::this_thread::sleep_for(100ms);
    }
    if (rclcpp::ok()) {
      RCLCPP_ERROR(get_logger(),
        "Startup timed out. Check Gazebo /clock, AMCL map TF, both actions, RGB-D and detector.");
    }
    return std::nullopt;
  }

  void run_mission(Navigator & navigator, const Pose & start)
  {
    searching_ = true;
    RCLCPP_INFO(get_logger(), "Starting pose (%.2f, %.2f)", start.position.x, start.position.y);
    if (!scan(navigator)) {
      RCLCPP_WARN(get_logger(), "Initial scan was interrupted");
    }
    std::size_t index = 0;
    std::size_t visited = 0;
    for (const auto & waypoint : warehouse::waypoints) {
      if (!rclcpp::ok()) {
        return;
      }
      ++index;
      // Face the next waypoint, or home at the end. The scan covers all headings either way.
      const auto next = index < warehouse::waypoints.size() ? warehouse::waypoints[index]
        : warehouse::Waypoint{start.position.x, start.position.y};
      const auto yaw = std::atan2(next.y - waypoint.y, next.x - waypoint.x);
      RCLCPP_INFO(get_logger(), "Waypoint %zu/%zu (%.2f, %.2f)",
        index, warehouse::waypoints.size(), waypoint.x, waypoint.y);
      const auto goal = std::make_shared<Pose>(make_pose(waypoint.x, waypoint.y, yaw));
      if (!wait_for_task(navigator, navigator.GoToPose(goal), 150.0)) {
        RCLCPP_WARN(get_logger(), "Waypoint %zu failed; proceeding to the next", index);
        continue;
      }
      ++visited;
      if (!scan(navigator)) {
        RCLCPP_WARN(get_logger(), "Scan interrupted at waypoint %zu", index);
      }
    }
    if (!rclcpp::ok()) {
      return;
    }
    RCLCPP_INFO(get_logger(), "Visited %zu/%zu waypoints. Returning to start.",
      visited, warehouse::waypoints.size());
    if (!wait_for_task(navigator, navigator.GoToPose(std::make_shared<Pose>(start)), 180.0)) {
      RCLCPP_WARN(get_logger(), "Navigation did not reach the starting pose");
    }

    // Allow frames captured on the way home to finish inference and TF pairing.
    const auto until = std::chrono::steady_clock::now() + 2s;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < until) {
      std::this_thread::sleep_for(50ms);
    }
    report_requested_ = true;
  }

private:
  bool wait_for_task(Navigator & navigator, bool accepted, double seconds)
  {
    if (!accepted) {
      return false;
    }
    const auto deadline = now() + rclcpp::Duration::from_seconds(seconds);
    while (rclcpp::ok() && !navigator.IsTaskComplete()) {
      if (now() >= deadline) {
        navigator.CancelTask();
        return false;
      }
      std::this_thread::sleep_for(20ms);
    }
    return rclcpp::ok() && navigator.GetResult() == rclcpp_action::ResultCode::SUCCEEDED;
  }

  bool scan(Navigator & navigator)
  {
    for (int step = 0; step < 6 && rclcpp::ok(); ++step) {
      dwell();
      if (!rclcpp::ok() || !wait_for_task(navigator, navigator.Spin(turn_step), 15.0)) {
        return false;
      }
    }
    return rclcpp::ok();
  }

  void dwell()
  {
    const auto until = now() + rclcpp::Duration::from_seconds(dwell_);
    while (rclcpp::ok() && now() < until) {
      std::this_thread::sleep_for(30ms);
    }
  }

  static std::int64_t ns(const builtin_interfaces::msg::Time & stamp)
  {
    return rclcpp::Time(stamp, RCL_ROS_TIME).nanoseconds();
  }

  bool aligned(const Image & depth, const Detections & batch) const
  {
    if (depth.width == 0 || depth.height == 0 ||
      depth.width != calibration_->width || depth.height != calibration_->height)
    {
      return false;
    }
    if (!optical_frame_override_.empty()) {
      return true;
    }
    return !batch.header.frame_id.empty() && batch.header.frame_id == depth.header.frame_id &&
      batch.header.frame_id == calibration_->header.frame_id;
  }

  std::optional<warehouse::Point> optical_point(
    const Image & image, const vision_msgs::msg::BoundingBox2D & box) const
  {
    const bool float_depth = image.encoding == "32FC1";
    if (!float_depth && image.encoding != "16UC1") {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Unsupported depth encoding: %s", image.encoding.c_str());
      return std::nullopt;
    }
    const std::size_t pixel_bytes = float_depth ? 4 : 2;
    if (image.step < image.width * pixel_bytes ||
      image.data.size() < static_cast<std::size_t>(image.step) * image.height)
    {
      return std::nullopt;
    }
    const double u = box.center.position.x;
    const double v = box.center.position.y;
    if (!std::isfinite(u) || !std::isfinite(v) || !std::isfinite(box.size_x) ||
      !std::isfinite(box.size_y) || box.size_x <= 0 || box.size_y <= 0 ||
      u < 0 || v < 0 || u >= image.width || v >= image.height)
    {
      return std::nullopt;
    }
    // Use the central 50% of the box's width and height to reduce background pixels.
    const auto bound = [](double value, std::uint32_t size) {
      return static_cast<int>(std::clamp(value, 0.0, static_cast<double>(size - 1)));
    };
    const int x0 = bound(std::ceil(u - box.size_x * 0.25), image.width);
    const int x1 = bound(std::floor(u + box.size_x * 0.25), image.width);
    const int y0 = bound(std::ceil(v - box.size_y * 0.25), image.height);
    const int y1 = bound(std::floor(v + box.size_y * 0.25), image.height);

    std::vector<double> depths;
    for (int y = y0; y <= y1; ++y) {
      const auto * row = image.data.data() + static_cast<std::size_t>(y) * image.step;
      for (int x = x0; x <= x1; ++x) {
        const double d = warehouse::depth_meters(
          row + x * pixel_bytes, float_depth, image.is_bigendian);
        if (std::isfinite(d) && d >= 0.3) {
          depths.push_back(d);
        }
      }
    }

    const int area = (x1 - x0 + 1) * (y1 - y0 + 1);
    const auto min_samples = static_cast<std::size_t>(std::max(5, area / 4));
    if (depths.size() < min_samples) {
      return std::nullopt;
    }
    auto mid = depths.begin() + depths.size() / 2;
    std::nth_element(depths.begin(), mid, depths.end());
    if (*mid > max_depth_) {
      return std::nullopt;
    }
    const auto & k = calibration_->k;
    return warehouse::deproject(u, v, *mid, k[0], k[4], k[2], k[5]);
  }

  void process_pending()
  {
    if (finished_) {
      return;
    }
    camera_ready_ = calibration_ && std::isfinite(calibration_->k[0]) &&
      std::isfinite(calibration_->k[4]) && calibration_->k[0] > 0 && calibration_->k[4] > 0 &&
      !depth_frames_.empty();

    while (camera_ready_ && !pending_.empty()) {
      const auto & batch = *pending_.front();
      const auto stamp = ns(batch.header.stamp);
      if (stamp <= last_processed_) {
        pending_.pop_front();
        continue;
      }
      const auto age = now().nanoseconds() - stamp;
      if (age > pair_wait_ns) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Detection expired while waiting for matching depth or image-time TF");
        pending_.pop_front();
        continue;
      }
      // Wait for a depth frame at or after the RGB stamp before choosing the nearest one.
      if (ns(depth_frames_.back()->header.stamp) < stamp) {
        break;
      }
      const Image * depth = nullptr;
      std::int64_t best_gap = depth_slop_ns + 1;
      for (const auto & frame : depth_frames_) {
        const auto gap = std::abs(ns(frame->header.stamp) - stamp);
        if (gap < best_gap) {
          depth = frame.get();
          best_gap = gap;
        }
      }
      if (depth == nullptr || best_gap > depth_slop_ns || !aligned(*depth, batch)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "No aligned depth within 40 ms. Check RGB-D frames, image size and timestamps.");
        pending_.pop_front();
        continue;
      }
      const std::string & frame = optical_frame_override_.empty() ?
        batch.header.frame_id : optical_frame_override_;
      geometry_msgs::msg::TransformStamped transform;
      try {
        transform = tf_.lookupTransform("map", frame, rclcpp::Time(batch.header.stamp));
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Waiting for image-time TF from %s to map: %s", frame.c_str(), error.what());
        break;
      }

      std::vector<std::pair<std::size_t, const vision_msgs::msg::BoundingBox2D *>> frame_tracks;
      for (const auto & detection : batch.detections) {
        if (const auto point = optical_point(*depth, detection.bbox)) {
          geometry_msgs::msg::PointStamped camera_point;
          camera_point.header = batch.header;
          camera_point.header.frame_id = frame;
          camera_point.point.x = point->x;
          camera_point.point.y = point->y;
          camera_point.point.z = point->z;
          geometry_msgs::msg::PointStamped map_point;
          tf2::doTransform(camera_point, map_point, transform);
          const auto & p = map_point.point;
          if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
            const auto track = warehouse::merge_observation(tracks_, {p.x, p.y, p.z}, stamp);
            const auto & box = detection.bbox;
            for (const auto & [other_track, other_box] : frame_tracks) {
              // Disjoint boxes in one frame are evidence of two separate people.
              const auto dx = std::abs(box.center.position.x - other_box->center.position.x);
              const auto dy = std::abs(box.center.position.y - other_box->center.position.y);
              if (2 * dx >= box.size_x + other_box->size_x ||
                2 * dy >= box.size_y + other_box->size_y)
              {
                separate_tracks_.emplace(std::min(track, other_track), std::max(track, other_track));
              }
            }
            frame_tracks.emplace_back(track, &box);
          }
        }
      }
      last_processed_ = stamp;
      pending_.pop_front();
      publish_people();
    }
    if (report_requested_) {
      finished_ = true;
      warehouse::merge_duplicate_tracks(tracks_, std::move(separate_tracks_));
      publish_people();
      print_results();
    }
  }

  Marker marker(const std::string & name, int id, int type) const
  {
    Marker output;
    output.header.frame_id = "map";
    output.header.stamp = now();
    output.ns = name;
    output.id = id;
    output.type = type;
    output.action = Marker::ADD;
    output.pose.orientation.w = 1;
    return output;
  }

  void publish_route()
  {
    route_markers_ = create_publisher<MarkerArray>(
      "/search/waypoints", rclcpp::QoS(1).transient_local());
    MarkerArray route;
    int id = 0;
    for (const auto & waypoint : warehouse::waypoints) {
      auto label = marker("waypoints", ++id, Marker::TEXT_VIEW_FACING);
      label.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
      label.pose.position.x = waypoint.x;
      label.pose.position.y = waypoint.y;
      label.pose.position.z = 0.30;
      label.scale.z = 0.28;
      label.color.r = 0.15F;
      label.color.g = 0.62F;
      label.color.b = 0.93F;
      label.color.a = 1.0F;
      label.text = std::to_string(id);
      route.markers.push_back(label);
    }
    route_markers_->publish(route);
  }

  void publish_people()
  {
    MarkerArray output;
    int id = 0;
    for (const auto & track : tracks_) {
      ++id;
      if (track.count == 0) {
        auto deletion = marker("people", id, Marker::SPHERE);
        deletion.action = Marker::DELETE;
        output.markers.push_back(deletion);
        continue;
      }
      if (track.count < 2) {
        continue;
      }
      auto dot = marker("people", id, Marker::SPHERE);
      dot.pose.position.x = track.position.x;
      dot.pose.position.y = track.position.y;
      dot.pose.position.z = 0.30;
      dot.scale.x = dot.scale.y = dot.scale.z = 0.36;
      dot.color.r = 0.95F;
      dot.color.g = 0.37F;
      dot.color.b = 0.10F;
      dot.color.a = 1.0F;
      output.markers.push_back(dot);
    }
    markers_->publish(output);
  }

  void print_results()
  {
    int people = 0;
    RCLCPP_INFO(get_logger(), "Final list in map coordinates (meters)");
    for (const auto & track : tracks_) {
      if (track.count >= 2) {
        RCLCPP_INFO(get_logger(), "Person %d: x=%.3f y=%.3f, detections=%d",
          ++people, track.position.x, track.position.y, track.count);
      }
    }
    RCLCPP_INFO(get_logger(), "Total confirmed people: %d", people);
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  const std::string base_frame_;
  const std::string optical_frame_override_;
  const double max_depth_;
  const double dwell_;
  const bool navigate_;
  std::atomic<bool> camera_ready_{false};
  std::atomic<bool> searching_{false};
  std::atomic<bool> report_requested_{false};
  bool finished_{false};
  std::int64_t last_processed_{0};
  CameraInfo::ConstSharedPtr calibration_;
  std::deque<Image::ConstSharedPtr> depth_frames_;
  std::deque<Detections::ConstSharedPtr> pending_;
  std::vector<warehouse::Track> tracks_;
  warehouse::SeparateTracks separate_tracks_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<Detections>::SharedPtr detection_sub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr markers_;
  rclcpp::Publisher<MarkerArray>::SharedPtr route_markers_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr navigate_probe_;
  rclcpp_action::Client<nav2_msgs::action::Spin>::SharedPtr spin_probe_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto search = std::make_shared<Search>();
  if (!search->navigates()) {
    rclcpp::spin(search);
    rclcpp::shutdown();
    return 0;
  }

  // Navigator spins its own callbacks internally. The sensor executor continues separately.
  rclcpp::executors::SingleThreadedExecutor sensors;
  sensors.add_node(search);
  std::thread sensor_thread([&sensors]() {sensors.spin();});
  int status = 0;
  try {
    const auto navigator = std::make_shared<Navigator>();
    navigator->set_parameter(rclcpp::Parameter("use_sim_time", true));
    if (const auto start = search->wait_for_start()) {
      search->run_mission(*navigator, *start);
    } else {
      status = rclcpp::ok() ? 1 : 0;
      sensors.cancel();
    }
  } catch (const std::exception & error) {
    if (rclcpp::ok()) {
      RCLCPP_ERROR(search->get_logger(), "Mission stopped: %s", error.what());
      status = 1;
    }
    sensors.cancel();
  }
  sensor_thread.join();
  rclcpp::shutdown();
  return status;
}
