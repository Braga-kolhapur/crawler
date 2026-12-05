#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <pcl/filters/passthrough.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

// Obstacle quadrants in base_link frame
// FL = forward-left, FR = forward-right, RL = rear-left, RR = rear-right
enum Quadrant : uint8_t { FL = 0, FR = 1, RL = 2, RR = 3 };

struct QuadrantHits {
  bool q[4] = {false, false, false, false};  // FL, FR, RL, RR
  bool any_left()    const { return q[FL] || q[RL]; }
  bool any_right()   const { return q[FR] || q[RR]; }
  bool any_forward() const { return q[FL] || q[FR]; }
  bool any_rear()    const { return q[RL] || q[RR]; }
  bool any()         const { return q[0] || q[1] || q[2] || q[3]; }
};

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
    // Laser TF (base_link → laser, static) for quadrant classification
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
    pub_vicinity_          = create_publisher<std_msgs::msg::Bool>("/obstacle_in_vicinity",       10);
    pub_obstacle_quadrant_ = create_publisher<std_msgs::msg::String>("/obstacle_quadrant",        10);
    pub_markers_           = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/obstacle_detector/markers", 10);

    // ── Subscribers ──────────────────────────────────────────────────────────
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, 10,
      std::bind(&ObstacleDetectorNode::cb_scan, this, std::placeholders::_1));

    sub_cmd_vel_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::SharedPtr msg) { last_cmd_vel_ = *msg; });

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
  // ── Quadrant helpers ──────────────────────────────────────────────────────

  // Transform laser frame → base_link frame (static TF, no pose needed)
  void laser_to_baselink(double lx, double ly, double & bx, double & by) const
  {
    double c = std::cos(laser_tf_yaw_), s = std::sin(laser_tf_yaw_);
    bx = c * lx - s * ly + laser_tf_x_;
    by = s * lx + c * ly;
  }

  // Classify obstacle cluster points into base_link quadrants
  QuadrantHits classify_quadrants(
    const pcl::PointCloud<pcl::PointXYZ> & cloud,
    const std::vector<pcl::PointIndices> & clusters) const
  {
    QuadrantHits hits;
    for (const auto & ci : clusters) {
      for (int idx : ci.indices) {
        double bx, by;
        laser_to_baselink(cloud.points[idx].x, cloud.points[idx].y, bx, by);
        // base_link: +X = forward, +Y = left
        if (bx >= 0 && by >= 0) hits.q[FL] = true;
        if (bx >= 0 && by <  0) hits.q[FR] = true;
        if (bx <  0 && by >= 0) hits.q[RL] = true;
        if (bx <  0 && by <  0) hits.q[RR] = true;
      }
    }
    return hits;
  }

  // Determine if the robot's current cmd_vel is turning/moving TOWARD the obstacle quadrants.
  // Returns true when motion is safe (moving away), false when heading into the obstacle.
  bool motion_is_safe(const QuadrantHits & hits) const
  {
    double vx = last_cmd_vel_.linear.x;   // +forward
    double wz = last_cmd_vel_.angular.z;   // +left (CCW)

    // Robot is stationary — no risk of collision from motion
    if (std::abs(vx) < 0.01 && std::abs(wz) < 0.01)
      return true;

    bool toward = false;

    // Lateral check: yaw rate turning into the obstacle side
    if (hits.any_left()  && wz > 0.05)   toward = true;  // turning left into left-side obstacle
    if (hits.any_right() && wz < -0.05)  toward = true;  // turning right into right-side obstacle

    // Longitudinal check: driving into front/rear obstacle
    if (hits.any_forward() && vx > 0.01) toward = true;  // driving forward into front obstacle
    if (hits.any_rear()    && vx < -0.01) toward = true;  // reversing into rear obstacle

    return !toward;
  }

  // ── Scan callback ─────────────────────────────────────────────────────────

  void cb_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    // 1. Convert polar → Cartesian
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

    // 2. Box filter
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

    // 3. Euclidean clustering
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

    // 4. Publish raw obstacle signal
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

    // 5. Quadrant-aware directional filtering
    //    Classify obstacle points into base_link quadrants, check cmd_vel to
    //    determine if robot is moving toward or away from the obstacle.
    //    Suppress only when the robot is moving away from all obstacle quadrants.
    bool obstacle_filtered = obstacle;
    QuadrantHits quad_hits;

    if (obstacle) {
      quad_hits = classify_quadrants(*cloud_filtered, cluster_indices);

      nlohmann::json qj;
      qj["fl"] = quad_hits.q[FL];
      qj["fr"] = quad_hits.q[FR];
      qj["rl"] = quad_hits.q[RL];
      qj["rr"] = quad_hits.q[RR];
      qj["cmd_vx"] = last_cmd_vel_.linear.x;
      qj["cmd_wz"] = last_cmd_vel_.angular.z;

      if (motion_is_safe(quad_hits)) {
        obstacle_filtered = false;
        qj["action"] = "allow";
        RCLCPP_INFO(get_logger(),
          "Quadrant filter: obstacle in [%s%s%s%s] — moving AWAY, SUPPRESSED",
          quad_hits.q[FL] ? "FL " : "", quad_hits.q[FR] ? "FR " : "",
          quad_hits.q[RL] ? "RL " : "", quad_hits.q[RR] ? "RR " : "");
      } else {
        qj["action"] = "stop";
        RCLCPP_WARN(get_logger(),
          "Quadrant filter: obstacle in [%s%s%s%s] — moving TOWARD, STOP",
          quad_hits.q[FL] ? "FL " : "", quad_hits.q[FR] ? "FR " : "",
          quad_hits.q[RL] ? "RL " : "", quad_hits.q[RR] ? "RR " : "");
      }

      std_msgs::msg::String qmsg;
      qmsg.data = qj.dump();
      pub_obstacle_quadrant_->publish(qmsg);
    }

    if (obstacle_filtered != obstacle_filtered_active_) {
      obstacle_filtered_active_ = obstacle_filtered;
      publish_bool(pub_obstacle_filtered_, obstacle_filtered);
    }

    // 6. Vicinity box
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

    // 7. RViz2 markers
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

  // ── Motion prediction state ────────────────────────────────────────────────
  geometry_msgs::msg::Twist last_cmd_vel_;

  // ── Obstacle state ────────────────────────────────────────────────────────
  bool obstacle_active_{false};
  bool obstacle_filtered_active_{false};
  bool vicinity_active_{false};
  int  vicinity_consec_{0};
  int  prev_num_clusters_{0};

  // ── ROS interfaces ────────────────────────────────────────────────────────
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr           pub_obstacle_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr           pub_obstacle_filtered_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr           pub_vicinity_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr         pub_obstacle_quadrant_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr        sub_scan_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr          sub_cmd_vel_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
