// backtrack_planner
//
// Records the robot's driven track (robot_frame pose in map_frame, from TF) and
// serves nav2_msgs/action/ComputePathToPose by returning that track, newest pose
// first, back to the track pose that is locally nearest to the goal.
//
// Planning, given goal G:
//   1. Walk the track from the most recent pose towards the oldest one and stop
//      at the first pose within `goal_radius` of G.
//   2. Keep walking while the poses still get closer to G; the "local nearest"
//      pose is the closest one before the distance starts growing again (by more
//      than `local_min_hysteresis`) or the track leaves the `goal_radius` ball.
//   3. Return the track from the most recent pose to that local nearest pose.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace backtrack_planner
{

using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
using GoalHandle = rclcpp_action::ServerGoalHandle<ComputePathToPose>;
using geometry_msgs::msg::Pose;
using geometry_msgs::msg::PoseStamped;

class BacktrackPlanner : public rclcpp::Node
{
public:
  explicit BacktrackPlanner(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("backtrack_planner", options)
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "FP_ENU0");
    robot_frame_ = declare_parameter<std::string>("robot_frame", "base_link");
    tracking_rate_ = declare_parameter<double>("tracking_rate", 10.0);
    min_translation_ = declare_parameter<double>("min_translation", 0.2);
    max_poses_ = declare_parameter<int>("max_poses", 100000);
    prune_reversals_ = declare_parameter<bool>("prune_reversals", true);
    jump_distance_ = declare_parameter<double>("jump_distance", 2.0);
    max_speed_ = declare_parameter<double>("max_speed", 3.0);
    clear_on_jump_ = declare_parameter<bool>("clear_on_jump", true);
    use_3d_ = declare_parameter<bool>("use_3d", false);
    goal_radius_ = declare_parameter<double>("goal_radius", 2.0);
    local_min_hysteresis_ = declare_parameter<double>("local_min_hysteresis", 0.1);
    include_current_pose_ = declare_parameter<bool>("include_current_pose", true);
    append_goal_ = declare_parameter<bool>("append_goal", false);
    orientation_mode_ = declare_parameter<std::string>("orientation_mode", "travel");
    track_publish_rate_ = declare_parameter<double>("track_publish_rate", 1.0);
    transform_tolerance_ = declare_parameter<double>("transform_tolerance", 0.2);

    if (orientation_mode_ != "travel" && orientation_mode_ != "recorded") {
      RCLCPP_WARN(get_logger(), "Unknown orientation_mode '%s', using 'travel'.",
        orientation_mode_.c_str());
      orientation_mode_ = "travel";
    }
    if (tracking_rate_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "tracking_rate must be > 0, using 10 Hz.");
      tracking_rate_ = 10.0;
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    track_pub_ = create_publisher<nav_msgs::msg::Path>("~/track", rclcpp::QoS(1));
    plan_pub_ = create_publisher<nav_msgs::msg::Path>(
      "~/plan", rclcpp::QoS(1).transient_local());

    clear_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/clear_track",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr res) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto n = track_.size();
        clearTrack();
        res->success = true;
        res->message = "Cleared " + std::to_string(n) + " track poses.";
        RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
      });

    action_server_ = rclcpp_action::create_server<ComputePathToPose>(
      this, "~/compute_path_to_pose",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const ComputePathToPose::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      // Planning is a single O(n) pass over the track, so it runs right here.
      [this](const std::shared_ptr<GoalHandle> gh) {execute(gh);});

    track_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / tracking_rate_), [this]() {trackOnce();});
    if (track_publish_rate_ > 0.0) {
      publish_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / track_publish_rate_), [this]() {publishTrack();});
    }

    RCLCPP_INFO(get_logger(),
      "Tracking %s in %s at %.1f Hz (min step %.2f m); goal radius %.2f m.",
      robot_frame_.c_str(), map_frame_.c_str(), tracking_rate_, min_translation_, goal_radius_);
  }

private:
  // ---------------------------------------------------------------- geometry

  double dist(const Pose & a, const Pose & b) const
  {
    const double dx = a.position.x - b.position.x;
    const double dy = a.position.y - b.position.y;
    const double dz = use_3d_ ? a.position.z - b.position.z : 0.0;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  }

  static Pose toPose(const geometry_msgs::msg::TransformStamped & tf)
  {
    Pose p;
    p.position.x = tf.transform.translation.x;
    p.position.y = tf.transform.translation.y;
    p.position.z = tf.transform.translation.z;
    p.orientation = tf.transform.rotation;
    return p;
  }

  std::optional<PoseStamped> lookupRobotPose()
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
      PoseStamped p;
      p.header = tf.header;
      p.pose = toPose(tf);
      return p;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Cannot look up %s -> %s: %s", map_frame_.c_str(), robot_frame_.c_str(), ex.what());
      return std::nullopt;
    }
  }

  // ---------------------------------------------------------------- tracking

  void clearTrack()
  {
    track_.clear();
    last_sample_.reset();
    track_changed_ = true;
  }

  void trackOnce()
  {
    const auto sample = lookupRobotPose();
    if (!sample) {
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    if (last_sample_) {
      const rclcpp::Time t(sample->header.stamp, RCL_ROS_TIME);
      const rclcpp::Time t_prev(last_sample_->header.stamp, RCL_ROS_TIME);
      if (t == t_prev) {
        return;  // No new TF data since the last sample.
      }
      // Localization discontinuity: a displacement that is both large and not
      // explainable by driving at max_speed over the elapsed (TF) time.
      const double jump = dist(sample->pose, last_sample_->pose);
      const double dt = std::abs((t - t_prev).seconds());
      if (jump_distance_ > 0.0 && jump > jump_distance_ &&
        (max_speed_ <= 0.0 || jump > max_speed_ * dt))
      {
        if (clear_on_jump_) {
          RCLCPP_WARN(get_logger(),
            "Robot pose jumped %.2f m in %.2f s: clearing the track (%zu poses).",
            jump, dt, track_.size());
          clearTrack();
        } else {
          RCLCPP_WARN(get_logger(), "Robot pose jumped %.2f m in %.2f s.", jump, dt);
        }
      }
    }
    last_sample_ = *sample;

    if (track_.empty()) {
      track_.push_back(*sample);
      track_changed_ = true;
      return;
    }

    if (dist(sample->pose, track_.back().pose) < min_translation_) {
      return;  // Has not moved enough.
    }

    // The robot came back to the pose before the last one (drove back along its
    // own track, e.g. reversing out of a dead end): drop the dead-end spur
    // instead of recording it twice, so a backtrack does not drive into it.
    if (prune_reversals_) {
      bool pruned = false;
      while (track_.size() >= 2 &&
        dist(sample->pose, track_[track_.size() - 2].pose) < min_translation_)
      {
        track_.pop_back();
        pruned = true;
      }
      if (pruned) {
        track_changed_ = true;
        return;
      }
    }

    track_.push_back(*sample);
    while (max_poses_ > 0 && track_.size() > static_cast<size_t>(max_poses_)) {
      track_.pop_front();
    }
    track_changed_ = true;
  }

  void publishTrack()
  {
    if (track_pub_->get_subscription_count() == 0) {
      return;
    }
    nav_msgs::msg::Path msg;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!track_changed_) {
        return;
      }
      track_changed_ = false;
      msg.poses.assign(track_.begin(), track_.end());
    }
    msg.header.frame_id = map_frame_;
    msg.header.stamp = now();
    track_pub_->publish(msg);
  }

  // ---------------------------------------------------------------- planning

  void execute(const std::shared_ptr<GoalHandle> gh)
  {
    const auto start_time = now();
    const auto goal = gh->get_goal();
    auto result = std::make_shared<ComputePathToPose::Result>();

    auto fail = [&](uint16_t code, const std::string & msg) {
        result->error_code = code;
        result->error_msg = msg;
        result->planning_time = now() - start_time;
        RCLCPP_WARN(get_logger(), "Backtrack planning failed: %s", msg.c_str());
        gh->abort(result);
      };

    if (goal->use_start) {
      RCLCPP_WARN_ONCE(get_logger(),
        "use_start is ignored: a backtrack always starts at the current robot pose.");
    }

    // Goal in map_frame (latest transform; the goal is assumed static).
    PoseStamped goal_map = goal->goal;
    if (!goal_map.header.frame_id.empty() && goal_map.header.frame_id != map_frame_) {
      try {
        const auto tf = tf_buffer_->lookupTransform(
          map_frame_, goal_map.header.frame_id, tf2::TimePointZero,
          tf2::durationFromSec(transform_tolerance_));
        tf2::doTransform(goal->goal, goal_map, tf);
      } catch (const tf2::TransformException & ex) {
        fail(ComputePathToPose::Result::TF_ERROR,
          "Cannot transform goal from " + goal->goal.header.frame_id + " to " + map_frame_ +
          ": " + ex.what());
        return;
      }
    }
    goal_map.header.frame_id = map_frame_;

    std::optional<PoseStamped> current;
    if (include_current_pose_) {
      current = lookupRobotPose();
      if (!current) {
        fail(ComputePathToPose::Result::TF_ERROR,
          "Cannot look up the current robot pose " + map_frame_ + " -> " + robot_frame_);
        return;
      }
    }

    std::vector<Pose> poses;
    {
      std::lock_guard<std::mutex> lock(mutex_);

      // Backtrack sequence, newest first: [current pose,] track newest..oldest.
      // seq(k) indexes it without copying the whole track.
      const bool use_current = current &&
        (track_.empty() || dist(current->pose, track_.back().pose) > 1e-3);
      const size_t offset = use_current ? 1 : 0;
      const size_t n = track_.size() + offset;
      auto seq = [&](size_t k) -> const Pose & {
          return k < offset ? current->pose : track_[track_.size() - 1 - (k - offset)].pose;
        };

      if (n == 0) {
        fail(ComputePathToPose::Result::NO_VALID_PATH, "The track is empty.");
        return;
      }

      // 1. First pose (from the newest) within goal_radius of the goal.
      size_t first = n;
      double closest = std::numeric_limits<double>::infinity();
      for (size_t k = 0; k < n; ++k) {
        const double d = dist(seq(k), goal_map.pose);
        closest = std::min(closest, d);
        if (d <= goal_radius_) {
          first = k;
          break;
        }
      }
      if (first == n) {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
          "No track pose within %.2f m of the goal (closest is %.2f m, %zu poses).",
          goal_radius_, closest, n);
        fail(ComputePathToPose::Result::NO_VALID_PATH, buf);
        return;
      }

      // 2. Continue to the local nearest pose.
      size_t best = first;
      double best_d = dist(seq(first), goal_map.pose);
      for (size_t k = first + 1; k < n; ++k) {
        const double d = dist(seq(k), goal_map.pose);
        if (d < best_d) {
          best = k;
          best_d = d;
        } else if (d > best_d + local_min_hysteresis_ || d > goal_radius_) {
          break;
        }
      }

      // 3. Newest .. local nearest.
      poses.reserve(best + 2);
      for (size_t k = 0; k <= best; ++k) {
        poses.push_back(seq(k));
      }
      RCLCPP_INFO(get_logger(),
        "Backtrack: %zu poses, ends %.2f m from goal (%zu track poses available).",
        poses.size(), best_d, n);
    }

    if (append_goal_) {
      poses.push_back(goal_map.pose);
    }

    if (orientation_mode_ == "travel" && poses.size() >= 2) {
      // Heading along the backtrack direction; a pose takes the heading of the
      // segment leaving it, the last track pose that of the segment entering it.
      double yaw = 0.0;
      for (size_t i = 0; i + 1 < poses.size(); ++i) {
        const double dx = poses[i + 1].position.x - poses[i].position.x;
        const double dy = poses[i + 1].position.y - poses[i].position.y;
        if (dx * dx + dy * dy > 1e-12) {
          yaw = std::atan2(dy, dx);
        }
        poses[i].orientation = yawToQuat(yaw);
      }
      if (!append_goal_) {
        poses.back().orientation = yawToQuat(yaw);
      }
    }

    auto & path = result->path;
    path.header.frame_id = map_frame_;
    path.header.stamp = now();
    path.poses.resize(poses.size());
    for (size_t i = 0; i < poses.size(); ++i) {
      path.poses[i].header = path.header;
      path.poses[i].pose = poses[i];
    }

    result->error_code = ComputePathToPose::Result::NONE;
    result->planning_time = now() - start_time;
    plan_pub_->publish(path);

    if (gh->is_canceling()) {
      gh->canceled(result);
    } else {
      gh->succeed(result);
    }
  }

  static geometry_msgs::msg::Quaternion yawToQuat(double yaw)
  {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    return tf2::toMsg(q);
  }

  // ---------------------------------------------------------------- members

  std::string map_frame_;
  std::string robot_frame_;
  double tracking_rate_;
  double min_translation_;
  int64_t max_poses_;
  bool prune_reversals_;
  double jump_distance_;
  double max_speed_;
  bool clear_on_jump_;
  bool use_3d_;
  double goal_radius_;
  double local_min_hysteresis_;
  bool include_current_pose_;
  bool append_goal_;
  std::string orientation_mode_;
  double track_publish_rate_;
  double transform_tolerance_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr track_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_srv_;
  rclcpp_action::Server<ComputePathToPose>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr track_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;

  std::mutex mutex_;                     // Guards everything below.
  std::deque<PoseStamped> track_;        // Oldest first.
  std::optional<PoseStamped> last_sample_;
  bool track_changed_ = false;
};

}  // namespace backtrack_planner

RCLCPP_COMPONENTS_REGISTER_NODE(backtrack_planner::BacktrackPlanner)
