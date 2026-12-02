#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <pcl/filters/passthrough.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

struct WallBox { double cx, cy, hw, hh, angle; };

class ObstacleDetectorNode : public rclcpp::Node
{
public:
  ObstacleDetectorNode() : Node("obstacle_detector_node")
  {
    // ── Parameters ──────────────────────────────────────────────────────────
    declare_parameter("scan_topic",        std::string("/scan"));
    declare_parameter("x_min",            -0.5);
    declare_parameter("x_max",             0.5);
    declare_parameter("y_min",            -0.5);
    declare_parameter("y_max",             0.5);
    declare_parameter("cluster_distance",  0.15);
    declare_parameter("min_cluster_size",  5);
    declare_parameter("min_clusters",      1);
    declare_parameter("vicinity_debounce", 5);
    declare_parameter("vicinity_x_min",   -0.6);
    declare_parameter("vicinity_x_max",    0.6);
    declare_parameter("vicinity_y_min",   -0.6);
    declare_parameter("vicinity_y_max",    0.6);
    // Wall zone — laser TF (base_link → laser, static)
    declare_parameter("laser_tf_x",   0.11);
    declare_parameter("laser_tf_yaw", M_PI);

    x_min_             = get_parameter("x_min").as_double();
    x_max_             = get_parameter("x_max").as_double();
    y_min_             = get_parameter("y_min").as_double();
    y_max_             = get_parameter("y_max").as_double();
    cluster_dist_      = get_parameter("cluster_distance").as_double();
    min_cluster_sz_    = get_parameter("min_cluster_size").as_int();
    min_clusters_      = get_parameter("min_clusters").as_int();
    vicinity_debounce_ = get_parameter("vicinity_debounce").as_int();
    vx_min_            = get_parameter("vicinity_x_min").as_double();
    vx_max_            = get_parameter("vicinity_x_max").as_double();
    vy_min_            = get_parameter("vicinity_y_min").as_double();
    vy_max_            = get_parameter("vicinity_y_max").as_double();
    laser_tf_x_        = get_parameter("laser_tf_x").as_double();
    laser_tf_yaw_      = get_parameter("laser_tf_yaw").as_double();
    auto scan_topic    = get_parameter("scan_topic").as_string();

    // ── Publishers ───────────────────────────────────────────────────────────
    pub_obstacle_          = create_publisher<std_msgs::msg::Bool>("/obstacle_detected",          10);
    pub_obstacle_filtered_ = create_publisher<std_msgs::msg::Bool>("/obstacle_detected_filtered", 10);
    pub_in_wall_zone_      = create_publisher<std_msgs::msg::Bool>("/in_wall_zone",               10);
    pub_vicinity_          = create_publisher<std_msgs::msg::Bool>("/obstacle_in_vicinity",       10);
    pub_markers_           = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/obstacle_detector/markers", 10);

    // ── Subscribers ──────────────────────────────────────────────────────────
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, 10,
      std::bind(&ObstacleDetectorNode::cb_scan, this, std::placeholders::_1));

    sub_pose_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/current_pose", 10,
      [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) { current_pose_ = msg; });

    // TRANSIENT_LOCAL so we receive wall zones even if published before we subscribe
    rclcpp::QoS wz_qos(1);
    wz_qos.transient_local().reliable();
    sub_wall_zones_ = create_subscription<std_msgs::msg::String>(
      "/wall_zones", wz_qos,
      std::bind(&ObstacleDetectorNode::cb_wall_zones, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Obstacle detector ready\n"
      "  scan:    %s\n"
      "  box:     x[%.2f, %.2f]  y[%.2f, %.2f]  (metres)\n"
      "  cluster: size>=%d  gap<=%.2f m  min_clusters=%d",
      scan_topic.c_str(), x_min_, x_max_, y_min_, y_max_,
      min_cluster_sz_, cluster_dist_, min_clusters_);
  }

private:
  // ── Wall zone callbacks ───────────────────────────────────────────────────

  void cb_wall_zones(const std_msgs::msg::String::SharedPtr msg)
  {
    try {
      auto j = nlohmann::json::parse(msg->data);
      inflation_m_ = j.value("inflation_m", 0.20);
      wall_boxes_.clear();
      for (const auto & wb : j.value("wall_boxes", nlohmann::json::array())) {
        WallBox b;
        b.cx    = wb.value("cx",    0.0);
        b.cy    = wb.value("cy",    0.0);
        b.hw    = wb.value("hw",    0.0);
        b.hh    = wb.value("hh",    0.0);
        b.angle = wb.value("angle", 0.0);
        wall_boxes_.push_back(b);
      }
      RCLCPP_INFO(get_logger(), "Wall zones updated: %zu box(es), inflation=%.2f m",
        wall_boxes_.size(), inflation_m_);
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Wall zones parse error: %s", e.what());
    }
  }

  // ── Geometric helpers ─────────────────────────────────────────────────────

  static bool point_in_box(double px, double py, const WallBox & b, double extra = 0.0)
  {
    double dx =  (px - b.cx) * std::cos(b.angle) + (py - b.cy) * std::sin(b.angle);
    double dy = -(px - b.cx) * std::sin(b.angle) + (py - b.cy) * std::cos(b.angle);
    return std::abs(dx) <= b.hw + extra && std::abs(dy) <= b.hh + extra;
  }

  bool in_any_wall_box(double px, double py, double extra = 0.0) const
  {
    for (const auto & b : wall_boxes_) {
      if (point_in_box(px, py, b, extra)) return true;
    }
    return false;
  }

  // Transform a point from laser frame → map frame using stored pose.
  // Returns false if pose is not yet available.
  bool laser_to_map(double lx, double ly, double & mx, double & my) const
  {
    if (!current_pose_) return false;
    // laser → base_link
    double c = std::cos(laser_tf_yaw_), s = std::sin(laser_tf_yaw_);
    double bx = c * lx - s * ly + laser_tf_x_;
    double by = s * lx + c * ly;
    // base_link → map
    const auto & p = current_pose_->pose;
    const auto & q = p.orientation;
    double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                            1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    double cy = std::cos(yaw), sy = std::sin(yaw);
    mx = p.position.x + cy * bx - sy * by;
    my = p.position.y + sy * bx + cy * by;
    return true;
  }

  // ── in_wall_zone update ───────────────────────────────────────────────────

  void update_in_wall_zone()
  {
    if (!current_pose_ || wall_boxes_.empty()) {
      if (in_wall_zone_) {
        in_wall_zone_ = false;
        publish_bool(pub_in_wall_zone_, false);
      }
      return;
    }
    double rx = current_pose_->pose.position.x;
    double ry = current_pose_->pose.position.y;
    bool in_zone = in_any_wall_box(rx, ry, inflation_m_);
    if (in_zone != in_wall_zone_) {
      in_wall_zone_ = in_zone;
      publish_bool(pub_in_wall_zone_, in_zone);
      RCLCPP_INFO(get_logger(), "Wall zone: robot %s detection zone",
        in_zone ? "ENTERED" : "LEFT");
    }
  }

  // ── Wall suppression check ────────────────────────────────────────────────

  // Returns true if every point in every cluster falls inside a wall box.
  bool all_clusters_are_wall(
    const pcl::PointCloud<pcl::PointXYZ> & cloud,
    const std::vector<pcl::PointIndices> & clusters) const
  {
    if (!current_pose_ || wall_boxes_.empty()) return false;
    for (const auto & ci : clusters) {
      for (int idx : ci.indices) {
        double mx, my;
        if (!laser_to_map(cloud.points[idx].x, cloud.points[idx].y, mx, my))
          return false;
        if (!in_any_wall_box(mx, my)) return false;
      }
    }
    return true;
  }

  // ── Scan callback ─────────────────────────────────────────────────────────

  void cb_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    // 1. Update in_wall_zone from latest pose
    update_in_wall_zone();

    // 2. Convert polar → Cartesian
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    double angle = msg->angle_min;
    for (float r : msg->ranges) {
      if (std::isfinite(r) && r >= msg->range_min && r <= msg->range_max) {
        cloud->emplace_back(
          static_cast<float>(r * std::cos(angle)),
          static_cast<float>(r * std::sin(angle)),
          0.0f);
      }
      angle += msg->angle_increment;
    }

    // 3. Box filter
    auto cloud_filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(cloud);
    pass.setFilterFieldName("x");
    pass.setFilterLimits(static_cast<float>(x_min_), static_cast<float>(x_max_));
    pass.filter(*cloud_filtered);
    pass.setInputCloud(cloud_filtered);
    pass.setFilterFieldName("y");
    pass.setFilterLimits(static_cast<float>(y_min_), static_cast<float>(y_max_));
    pass.filter(*cloud_filtered);

    // 4. Euclidean clustering
    int num_clusters = 0;
    std::vector<pcl::PointIndices> cluster_indices;
    if (!cloud_filtered->empty()) {
      auto tree = std::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
      tree->setInputCloud(cloud_filtered);
      pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
      ec.setClusterTolerance(static_cast<float>(cluster_dist_));
      ec.setMinClusterSize(min_cluster_sz_);
      ec.setMaxClusterSize(static_cast<int>(cloud_filtered->size()));
      ec.setSearchMethod(tree);
      ec.setInputCloud(cloud_filtered);
      ec.extract(cluster_indices);
      num_clusters = static_cast<int>(cluster_indices.size());
    }

    // 5. Publish raw obstacle signal
    bool obstacle = num_clusters >= min_clusters_;
    if (obstacle != obstacle_active_) {
      obstacle_active_ = obstacle;
      publish_bool(pub_obstacle_, obstacle);
      if (obstacle) {
        RCLCPP_WARN(get_logger(), "OBSTACLE DETECTED: %d cluster(s) in box", num_clusters);
      } else {
        RCLCPP_INFO(get_logger(), "Obstacle CLEARED");
      }
    }

    // 6. Publish filtered obstacle signal (suppressed when points are inside wall boxes)
    bool obstacle_filtered = obstacle;
    if (obstacle && in_wall_zone_ && !wall_boxes_.empty()) {
      if (all_clusters_are_wall(*cloud_filtered, cluster_indices)) {
        obstacle_filtered = false;
        RCLCPP_INFO(get_logger(), "Wall zone filter: obstacle SUPPRESSED (all points in wall boxes)");
      }
    }
    if (obstacle_filtered != obstacle_filtered_active_) {
      obstacle_filtered_active_ = obstacle_filtered;
      publish_bool(pub_obstacle_filtered_, obstacle_filtered);
      if (obstacle_filtered) {
        RCLCPP_WARN(get_logger(), "Wall zone filter: obstacle ACTIVE");
      }
    }

    // 7. Vicinity box
    auto cloud_vicinity = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pass.setInputCloud(cloud);
    pass.setFilterFieldName("x");
    pass.setFilterLimits(static_cast<float>(vx_min_), static_cast<float>(vx_max_));
    pass.filter(*cloud_vicinity);
    pass.setInputCloud(cloud_vicinity);
    pass.setFilterFieldName("y");
    pass.setFilterLimits(static_cast<float>(vy_min_), static_cast<float>(vy_max_));
    pass.filter(*cloud_vicinity);

    int vicinity_clusters = 0;
    std::vector<pcl::PointIndices> vic_indices;
    if (!cloud_vicinity->empty()) {
      auto tree_v = std::make_shared<pcl::search::KdTree<pcl::PointXYZ>>();
      tree_v->setInputCloud(cloud_vicinity);
      pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec_v;
      ec_v.setClusterTolerance(static_cast<float>(cluster_dist_));
      ec_v.setMinClusterSize(min_cluster_sz_);
      ec_v.setMaxClusterSize(static_cast<int>(cloud_vicinity->size()));
      ec_v.setSearchMethod(tree_v);
      ec_v.setInputCloud(cloud_vicinity);
      ec_v.extract(vic_indices);
      vicinity_clusters = static_cast<int>(vic_indices.size());
    }

    bool raw_vicinity = vicinity_clusters >= min_clusters_;
    vicinity_consec_ = raw_vicinity
      ? std::min(vicinity_consec_ + 1, vicinity_debounce_)
      : 0;
    bool in_vicinity = (vicinity_consec_ >= vicinity_debounce_);
    if (in_vicinity != vicinity_active_) {
      vicinity_active_ = in_vicinity;
      publish_bool(pub_vicinity_, in_vicinity);
      RCLCPP_INFO(get_logger(), "Vicinity: %s", in_vicinity ? "ENTERED" : "cleared");
    }

    // 8. RViz2 markers
    publish_markers(msg->header, *cloud_filtered, *cloud_vicinity, cluster_indices);
  }

  // ── Utilities ─────────────────────────────────────────────────────────────

  static void publish_bool(
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr & pub, bool val)
  {
    std_msgs::msg::Bool m; m.data = val; pub->publish(m);
  }

  static geometry_msgs::msg::Point make_point(double x, double y, double z = 0.0)
  {
    geometry_msgs::msg::Point p; p.x = x; p.y = y; p.z = z; return p;
  }

  void publish_markers(
    const std_msgs::msg::Header & header,
    const pcl::PointCloud<pcl::PointXYZ> & filtered,
    const pcl::PointCloud<pcl::PointXYZ> & vicinity,
    const std::vector<pcl::PointIndices> & cluster_indices)
  {
    visualization_msgs::msg::MarkerArray arr;

    // Obstacle box outline (yellow)
    {
      visualization_msgs::msg::Marker box;
      box.header = header; box.ns = "obstacle_detector"; box.id = 0;
      box.type   = visualization_msgs::msg::Marker::LINE_STRIP;
      box.action = visualization_msgs::msg::Marker::ADD;
      box.scale.x = 0.02;
      box.color.r = 1.0f; box.color.g = 1.0f; box.color.a = 0.8f;
      box.pose.orientation.w = 1.0;
      box.points = {
        make_point(x_min_, y_min_), make_point(x_max_, y_min_),
        make_point(x_max_, y_max_), make_point(x_min_, y_max_),
        make_point(x_min_, y_min_),
      };
      arr.markers.push_back(box);
    }

    // Vicinity box outline (cyan)
    {
      visualization_msgs::msg::Marker vbox;
      vbox.header = header; vbox.ns = "obstacle_detector"; vbox.id = 10;
      vbox.type   = visualization_msgs::msg::Marker::LINE_STRIP;
      vbox.action = visualization_msgs::msg::Marker::ADD;
      vbox.scale.x = 0.015;
      vbox.color.g = 0.9f; vbox.color.b = 0.9f; vbox.color.a = 0.6f;
      vbox.pose.orientation.w = 1.0;
      vbox.points = {
        make_point(vx_min_, vy_min_), make_point(vx_max_, vy_min_),
        make_point(vx_max_, vy_max_), make_point(vx_min_, vy_max_),
        make_point(vx_min_, vy_min_),
      };
      arr.markers.push_back(vbox);
    }

    // Vicinity-only points (cyan POINTS)
    {
      visualization_msgs::msg::Marker vpts;
      vpts.header = header; vpts.ns = "obstacle_detector"; vpts.id = 11;
      vpts.type   = visualization_msgs::msg::Marker::POINTS;
      vpts.action = visualization_msgs::msg::Marker::ADD;
      vpts.scale.x = vpts.scale.y = 0.04;
      vpts.color.g = 0.9f; vpts.color.b = 0.9f; vpts.color.a = 0.7f;
      vpts.pose.orientation.w = 1.0;
      for (const auto & p : vicinity) {
        if (p.x >= x_min_ && p.x <= x_max_ && p.y >= y_min_ && p.y <= y_max_) continue;
        vpts.points.push_back(make_point(p.x, p.y));
      }
      arr.markers.push_back(vpts);
    }

    // Noise points (grey)
    {
      std::vector<bool> in_cluster(filtered.size(), false);
      for (const auto & ci : cluster_indices)
        for (int idx : ci.indices) in_cluster[idx] = true;

      visualization_msgs::msg::Marker noise;
      noise.header = header; noise.ns = "obstacle_detector"; noise.id = 1;
      noise.type   = visualization_msgs::msg::Marker::POINTS;
      noise.action = visualization_msgs::msg::Marker::ADD;
      noise.scale.x = noise.scale.y = 0.04;
      noise.color.r = noise.color.g = noise.color.b = 0.6f; noise.color.a = 0.6f;
      noise.pose.orientation.w = 1.0;
      for (std::size_t i = 0; i < filtered.size(); ++i)
        if (!in_cluster[i])
          noise.points.push_back(make_point(filtered[i].x, filtered[i].y));
      arr.markers.push_back(noise);
    }

    // Per-cluster colour-coded POINTS
    static const std::array<std::array<float,3>, 6> kPalette = {{
      {1.0f,0.2f,0.2f},{0.2f,0.8f,0.2f},{0.2f,0.6f,1.0f},
      {1.0f,0.6f,0.0f},{0.8f,0.2f,0.8f},{0.0f,0.9f,0.9f},
    }};
    int cluster_id = 0;
    for (const auto & ci : cluster_indices) {
      const auto & col = kPalette[cluster_id % kPalette.size()];
      visualization_msgs::msg::Marker cpt;
      cpt.header = header; cpt.ns = "obstacle_detector"; cpt.id = 2 + cluster_id;
      cpt.type   = visualization_msgs::msg::Marker::POINTS;
      cpt.action = visualization_msgs::msg::Marker::ADD;
      cpt.scale.x = cpt.scale.y = 0.06;
      cpt.color.r = col[0]; cpt.color.g = col[1]; cpt.color.b = col[2]; cpt.color.a = 1.0f;
      cpt.pose.orientation.w = 1.0;
      for (int idx : ci.indices)
        cpt.points.push_back(make_point(filtered[idx].x, filtered[idx].y));
      arr.markers.push_back(cpt);
      ++cluster_id;
    }

    // Delete stale cluster markers
    for (int id = 2 + cluster_id; id < 2 + prev_num_clusters_; ++id) {
      visualization_msgs::msg::Marker del;
      del.header = header; del.ns = "obstacle_detector"; del.id = id;
      del.action = visualization_msgs::msg::Marker::DELETE;
      arr.markers.push_back(del);
    }
    prev_num_clusters_ = cluster_id;

    pub_markers_->publish(arr);
  }

  // ── Parameters ────────────────────────────────────────────────────────────
  double x_min_, x_max_, y_min_, y_max_;
  double cluster_dist_;
  int    min_cluster_sz_, min_clusters_;
  int    vicinity_debounce_;
  double vx_min_, vx_max_, vy_min_, vy_max_;
  double laser_tf_x_, laser_tf_yaw_;

  // ── Wall zone state ───────────────────────────────────────────────────────
  std::vector<WallBox> wall_boxes_;
  double               inflation_m_{0.20};
  geometry_msgs::msg::PoseStamped::SharedPtr current_pose_;
  bool                 in_wall_zone_{false};

  // ── Obstacle state ────────────────────────────────────────────────────────
  bool obstacle_active_{false};
  bool obstacle_filtered_active_{false};
  bool vicinity_active_{false};
  int  vicinity_consec_{0};
  int  prev_num_clusters_{0};

  // ── ROS interfaces ────────────────────────────────────────────────────────
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr           pub_obstacle_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr           pub_obstacle_filtered_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr           pub_in_wall_zone_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr           pub_vicinity_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr        sub_scan_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr    sub_pose_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr              sub_wall_zones_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
