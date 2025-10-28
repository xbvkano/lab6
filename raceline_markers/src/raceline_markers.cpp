#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/interactive_marker.hpp>
#include <visualization_msgs/msg/interactive_marker_control.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <rclcpp/qos.hpp>                 // add this include

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>

#include <std_srvs/srv/trigger.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>   // Foxy fix: .hpp may be required in your image
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <memory>
#include <unordered_map>
#include <iomanip>

class RacelineMarkersNode : public rclcpp::Node {
public:
  RacelineMarkersNode()
  : Node("raceline_markers_node")
  {
    csv_path_ = declare_parameter<std::string>("csv_path", "/sim_ws/src/Dataset/levine_blocked.csv");
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    marker_scale_ = declare_parameter<double>("marker_scale", 0.25);  // cube size & gizmo scale
    save_path_ = declare_parameter<std::string>("save_path", "/sim_ws/src/Dataset/edited.csv");

    RCLCPP_INFO(get_logger(), "Loading CSV: %s", csv_path_.c_str());
    if (!load_csv(csv_path_)) {
      RCLCPP_FATAL(get_logger(), "Failed to load CSV '%s'", csv_path_.c_str());
      throw std::runtime_error("CSV load failed");
    }
    RCLCPP_INFO(get_logger(), "Loaded %zu waypoints", poses_.size());

    server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>(
        "raceline_markers",
        get_node_base_interface(),
        get_node_clock_interface(),
        get_node_logging_interface(),
        get_node_topics_interface(),
        get_node_services_interface(),
        rclcpp::SystemDefaultsQoS(),
        rclcpp::SystemDefaultsQoS()
        );

    // Build markers
    for (size_t i = 0; i < poses_.size(); ++i) {
      make_wp_marker(i, poses_[i]);
    }
    server_->applyChanges();

    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("raceline_path", 10);
    publish_path(); // initial

    // Timer to republish (helps RViz update if many edits happen quickly)
    timer_ = this->create_wall_timer(std::chrono::milliseconds(200), [this]() {
      if (dirty_) { publish_path(); dirty_ = false; }
    });

    // Save service
    save_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "save_raceline",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> resp) {
        if (save_csv(save_path_)) {
          resp->success = true;
          resp->message = std::string("Saved to ") + save_path_;
        } else {
          resp->success = false;
          resp->message = std::string("Failed saving to ") + save_path_;
        }
      });

    RCLCPP_INFO(get_logger(), "RViz: Add display by topic → /raceline_markers/update → InteractiveMarkers");
    RCLCPP_INFO(get_logger(), "Fixed Frame should be '%s'", frame_id_.c_str());
    RCLCPP_INFO(get_logger(), "To save edits: ros2 service call /save_raceline std_srvs/srv/Trigger {}");
  }

private:
  bool load_csv(const std::string &path) {
    std::ifstream f(path);
    if (!f.is_open()) return false;
    std::string line;
    while (std::getline(f, line)) {
      if (line.empty()) continue;
      // allow comments
      if (line[0] == '#' || line[0] == '%') continue;
      // replace commas with spaces
      for (char &c : line) if (c == ',') c = ' ';
      std::stringstream ss(line);
      double x, y, yaw = 0.0;
      if (!(ss >> x >> y)) continue; // need at least x y
      if (!(ss >> yaw)) yaw = 0.0;   // yaw optional
      geometry_msgs::msg::Pose p;
      p.position.x = x; p.position.y = y; p.position.z = 0.0;
      tf2::Quaternion q; q.setRPY(0,0,yaw);
      p.orientation = tf2::toMsg(q);
      poses_.push_back(p);
    }
    return !poses_.empty();
  }

  bool save_csv(const std::string &path) {
    std::ofstream out(path, std::ios::trunc);
    if (!out.is_open()) return false;
    out << std::fixed << std::setprecision(6);
    for (const auto &p : poses_) {
        tf2::Quaternion q;
        tf2::fromMsg(p.orientation, q);
        double roll, pitch, yaw;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        out << p.position.x << "," << p.position.y << "," << yaw << "\n";
    }
    RCLCPP_INFO(get_logger(), "Saved %zu points to %s", poses_.size(), path.c_str());
    return true;
  }

  void publish_path() {
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = frame_id_;
    path.poses.reserve(poses_.size());
    for (const auto &p : poses_) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose = p;
      path.poses.push_back(ps);
    }
    path_pub_->publish(path);
  }

  void make_wp_marker(size_t idx, const geometry_msgs::msg::Pose &pose) {
    using visualization_msgs::msg::InteractiveMarker;
    using visualization_msgs::msg::InteractiveMarkerControl;
    using visualization_msgs::msg::Marker;

    InteractiveMarker int_marker;
    int_marker.header.frame_id = frame_id_;
    int_marker.header.stamp = now();
    int_marker.name = "wp_" + std::to_string(idx);
    int_marker.description = std::to_string(idx);
    int_marker.pose = pose;
    int_marker.scale = marker_scale_;

    // Visual cube
    Marker cube;
    cube.type = Marker::CUBE;
    cube.scale.x = cube.scale.y = cube.scale.z = marker_scale_ * 0.6;
    cube.color.r = 0.0f; cube.color.g = 1.0f; cube.color.b = 0.2f; cube.color.a = 1.0f;

    InteractiveMarkerControl vis;
    vis.always_visible = true;
    vis.markers.push_back(cube);
    int_marker.controls.push_back(vis);

    // Planar move (x,y)
    InteractiveMarkerControl move;
    move.interaction_mode = InteractiveMarkerControl::MOVE_PLANE;
    move.orientation_mode = InteractiveMarkerControl::INHERIT;
    move.orientation.x = 1;
    move.orientation.y = 0;
    move.orientation.z = 1;
    move.orientation.w = 0;

    move.name = "move_xy";
    int_marker.controls.push_back(move);

    // Yaw rotate (around z)
    // InteractiveMarkerControl rot;
    // rot.interaction_mode = InteractiveMarkerControl::ROTATE_AXIS;
    // rot.orientation.w = 1;
    // rot.orientation.x = 0; rot.orientation.y = 1; rot.orientation.z = 0; // axis = Z
    // rot.name = "rotate_yaw";
    // int_marker.controls.push_back(rot);

    auto cb = [this, idx](const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr &fb) {
      if (fb->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE ||
          fb->event_type == visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP) {
        if (idx < poses_.size()) {
          poses_[idx] = fb->pose;
          dirty_ = true;
        }
      }
    };

    server_->insert(int_marker, cb);
    // Provide a basic menu/selection if desired later
  }

private:
  std::string csv_path_;
  std::string frame_id_;
  std::string save_path_;
  double marker_scale_{0.25};

  std::vector<geometry_msgs::msg::Pose> poses_;
  bool dirty_{false};

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;

  std::shared_ptr<interactive_markers::InteractiveMarkerServer> server_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  // Foxy header quirk (if needed in your image):
  // Ensure tf2_geometry_msgs.hpp exists as a copy of .h (you already did this earlier).
  auto node = std::make_shared<RacelineMarkersNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
