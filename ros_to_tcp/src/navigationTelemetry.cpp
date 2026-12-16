#include "ros_to_tcp/ros_to_tcp_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
constexpr size_t max_path_points = 2048;

Json::Value mapPoint(const tf2::Transform &transform, const geometry_msgs::msg::Point &position)
{
    const auto point = transform * tf2::Vector3(position.x, position.y, position.z);
    Json::Value coordinates(Json::arrayValue);
    coordinates.append(point.x());
    coordinates.append(point.y());
    return coordinates;
}
}  // namespace

void RosToTcpBridge::initializeNavigationTelemetry()
{
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, node_, false);

    auto topic = [this](const char *parameter, const char *fallback) {
        return node_->declare_parameter<std::string>(std::string("nav_telemetry.") + parameter, fallback);
    };
    const auto live = rclcpp::QoS(1).best_effort();
    global_path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
        topic("global_path_topic", "/plan"), live,
        [this](nav_msgs::msg::Path::ConstSharedPtr msg) { global_path_.set(msg); });
    local_path_sub_ = node_->create_subscription<visualization_msgs::msg::MarkerArray>(
        topic("mppi_markers_topic", "/trajectories"), live,
        [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr msg) { local_path_.set(msg); });
    const auto velocity_topic = topic("cmd_vel_topic", "/orin/navigation/cmd_vel");
    command_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        velocity_topic, live,
        [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) { command_.set(msg); });
    velocity_topic_ = command_sub_->get_topic_name();
}

bool RosToTcpBridge::mapTransform(const std_msgs::msg::Header &header, tf2::Transform &transform)
{
    transform.setIdentity();
    if (header.frame_id == "map") return true;
    if (!tf_buffer_ || header.frame_id.empty()) return false;

    try {
        // Humble MPPI uses zero-stamped markers, for which TF returns the latest transform.
        const auto &buffer = static_cast<const tf2::BufferCore &>(*tf_buffer_);
        tf2::fromMsg(buffer.lookupTransform("map", header.frame_id,
            tf2_ros::fromMsg(header.stamp)).transform, transform);
        return true;
    } catch (const tf2::TransformException &) {
        RCLCPP_DEBUG(node_->get_logger(), "Waiting for TF from %s to map", header.frame_id.c_str());
        return false;
    }
}

void RosToTcpBridge::sendNavigationTelemetry()
{
    const auto now = Clock::now();
    // Replace pending samples in the subscriptions while the TCP link is backlogged.
    if (!netstatus || !tcpSocket->CanSendTelemetry()) return;

    Json::Value content;
    content["frame_id"] = "map";
    tf2::Transform transform;
    if (global_path_.msg && now - global_path_.received > 2500ms) global_path_.msg.reset();
    if (global_path_.msg && mapTransform(global_path_.msg->header, transform)) {
        Json::Value points(Json::arrayValue);
        const auto &poses = global_path_.msg->poses;
        const size_t count = std::min(poses.size(), max_path_points);
        for (size_t i = 0; i < count; ++i) {
            const auto &pose = poses[count <= 1 ? 0 : i * (poses.size() - 1) / (count - 1)];
            points.append(mapPoint(transform, pose.pose.position));
        }
        content["global"] = std::move(points);
        global_path_.msg.reset();
    }

    if (local_path_.msg && now - local_path_.received > 700ms) local_path_.msg.reset();
    if (local_path_.msg) {
        using Marker = visualization_msgs::msg::Marker;
        std::vector<const Marker *> optimal;
        for (const auto &marker : local_path_.msg->markers) {
            if (marker.ns == "Optimal Trajectory" && marker.action == Marker::ADD) optimal.push_back(&marker);
        }
        if (optimal.empty() || mapTransform(optimal.front()->header, transform)) {
            std::sort(optimal.begin(), optimal.end(),
                [](const Marker *a, const Marker *b) { return a->id < b->id; });
            Json::Value points(Json::arrayValue);
            for (size_t i = 0; i < std::min(optimal.size(), max_path_points); ++i) {
                points.append(mapPoint(transform, optimal[i]->pose.position));
            }
            content["local"] = std::move(points);
            local_path_.msg.reset();
        }
    }

    if (command_.msg && now - command_.received < 550ms) {
        const auto &twist = *command_.msg;
        if (std::isfinite(twist.linear.x) && std::isfinite(twist.linear.y) && std::isfinite(twist.angular.z)) {
            content["velocity"]["x"] = twist.linear.x;
            content["velocity"]["y"] = twist.linear.y;
            content["velocity"]["yaw"] = twist.angular.z;
            content["velocity"]["topic"] = velocity_topic_;
        }
    }
    command_.msg.reset();

    if (content.size() == 1) return;
    Json::Value message;
    message["type"] = "NAV_TELEMETRY";
    message["content"] = std::move(content);
    Json::StreamWriterBuilder writer;
    writer["indentation"] = "";
    tcpSocket->SendJson(Json::writeString(writer, message));
}
