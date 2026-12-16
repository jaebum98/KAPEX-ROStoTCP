#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <atomic>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <jsoncpp/json/json.h>
#include <jsoncpp/json/writer.h>
#include <ros_to_tcp/robotStatus.hpp>
#include "tcpsocket.hpp"

#include <map>
#include <string>
#include <vector>
#include <memory>

using namespace std;

class RosToTcpBridge {
public:
    RosToTcpBridge(shared_ptr<rclcpp::Node> node);
    ~RosToTcpBridge();

    int loadConfig(string filename);
    int setRobotName(string name);
    int setRobotID(string robotID);

    void ServerConnectCallback();
    int connectToServer(string host, uint16_t port);

    void initializeTimers();
    void initializeSubscribers();
    void initializePublishers();
    void initializeServiceClients();

    void absolPoseCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void NavStatusCallback(const std_msgs::msg::String::SharedPtr msg);
    // KAPEX_TOPIC_GOAL_VISUAL: /goal_pose 토픽으로 들어온 목적지를 RMS 맵에도 표시하기 위한 callback입니다.
    void goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    // ROS image topic을 Janus로 보내기 위한 callback입니다.
    // sensor_msgs/Image -> cv::Mat(BGR) -> GStreamer H264 RTP 순서로 처리합니다.
    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg);
    
    int onMessageRequestStatus(TCPSocket* tcpSocket);
    int onMessageRequestGoal(Json::Value &rMessage);
    // KAPEX_CANCEL_GOAL: RMS Cancel Goal 버튼 요청을 Nav2 NavigateToPose action cancel service로 전달합니다.
    int onMessageRequestCancelGoal();
    // KAPEX_CLICK_POSE: RMS 3D 맵에서 클릭한 localization initial pose를 /initialpose로 publish합니다.
    int onMessageRequestInitialPose(Json::Value &rMessage);

    int onSendConnect(TCPSocket* tcpSocket);
    void sendStatusToServerCallback();
    int sendStatusToServer();
    // KAPEX_TOPIC_GOAL_VISUAL: ROS /goal_pose를 TCP JSON으로 RMS 서버에 전달합니다.
    int sendGoalPoseToServer(const geometry_msgs::msg::PoseStamped &msg);
    void update();

private:
    // config.json의 janus_stream.enabled가 true일 때 image topic subscriber를 생성합니다.
    // 생성 시점은 loadConfig() 이후입니다. 그래야 image_topic_, host, port 설정을 먼저 읽을 수 있습니다.
    void initializeImageStreamer();

    // 첫 이미지 frame 크기를 기준으로 OpenCV VideoWriter를 엽니다.
    // 내부적으로 GStreamer pipeline 후보를 순서대로 시도하고, 성공하면 이후 frame부터 write()만 수행합니다.
    bool openJanusVideoWriter(const cv::Size &frameSize);

    // Janus Streaming plugin이 받을 수 있는 H264 RTP pipeline 문자열들을 만듭니다.
    // PC마다 설치된 GStreamer H264 encoder가 다를 수 있어 x264enc, openh264enc, avenc_h264를 순서대로 준비합니다.
    std::vector<std::string> makeJanusGStreamerPipelines(const cv::Size &frameSize) const;

    std::shared_ptr<rclcpp::Node> node_;

    std::string serverAddress;
    geometry_msgs::msg::PoseStamped goal_msg;
    geometry_msgs::msg::PoseWithCovarianceStamped initial_pose_msg_;
    uint16_t serverPort;
    std::atomic<bool> netstatus{false};
    std::atomic<bool> status_requested_{false};
    std::string pending_tcp_bytes_;
    bool pose_valid_ = false;
    std::chrono::steady_clock::time_point last_pose_{};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    void initializeNavigationTelemetry();
    bool mapTransform(const std_msgs::msg::Header &header, tf2::Transform &transform);
    void sendNavigationTelemetry();

    template<class Message>
    struct Latest {
        typename Message::ConstSharedPtr msg;
        std::chrono::steady_clock::time_point received;
        void set(typename Message::ConstSharedPtr value) {
            msg = std::move(value);
            received = std::chrono::steady_clock::now();
        }
    };

    Latest<nav_msgs::msg::Path> global_path_;
    Latest<visualization_msgs::msg::MarkerArray> local_path_;
    Latest<geometry_msgs::msg::Twist> command_;
    std::string velocity_topic_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr local_path_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_sub_;

    robotStatus currentStatus;

    std::unique_ptr<TCPSocket> tcpSocket;

    rclcpp::TimerBase::SharedPtr send_status_timer_;
    rclcpp::TimerBase::SharedPtr serverconnect_timer_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr abs_pose_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr nav_status_sub_;
    // KAPEX_TOPIC_GOAL_VISUAL: 외부 노드/RViz/CLI가 publish한 /goal_pose도 관제 화면에 표시하기 위한 subscriber입니다.
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr nav_goal_pub_;
    // KAPEX_CLICK_POSE: Nav2/LIORF 계열 localization 초기 위치 설정용 publisher입니다.
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
    // KAPEX_CANCEL_GOAL: ros2 service call /navigate_to_pose/_action/cancel_goal 과 같은 요청을 보내는 client입니다.
    rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr cancel_goal_client_;

    // Janus 송출 기능 전체 on/off입니다. src/config.json의 janus_stream.enabled에서 읽습니다.
    bool janus_stream_enabled_ = false;

    // VideoWriter가 한 번 정상 open되었는지 나타냅니다.
    // false이면 imageCallback에서 openJanusVideoWriter()를 다시 시도합니다.
    bool janus_writer_ready_ = false;

    // 구독할 ROS 이미지 토픽 이름입니다. 예: /isaac/camera/internal/color/image
    std::string image_topic_ = "/camera/image_raw";

    // Janus가 실행 중인 host입니다.
    // ROStoTCP와 Janus가 같은 PC에서 돌면 127.0.0.1이 가장 안전합니다.
    std::string janus_host_ = "127.0.0.1";

    // Janus Streaming plugin이 RTP/H264를 받을 UDP port입니다.
    // /etc/janus/janus.plugin.streaming.jcfg의 videoport와 반드시 같아야 합니다.
    int janus_rtp_port_ = 5004;

    // ROS image topic이 더 빠르게 들어와도 이 FPS까지만 Janus로 보냅니다.
    int janus_fps_ = 10;

    // Janus로 보내기 전에 resize할 영상 크기입니다.
    // 0 이하로 설정하면 원본 크기를 그대로 쓰도록 imageCallback에서 처리할 수 있습니다.
    int janus_width_ = 640;
    int janus_height_ = 360;

    // H264 인코딩 bitrate입니다. x264enc는 kbps 단위, 일부 encoder는 bps 단위라 cpp에서 변환합니다.
    int janus_bitrate_kbps_ = 1500;

    // FPS throttle을 위해 마지막으로 Janus에 frame을 보낸 시간을 저장합니다.
    rclcpp::Time last_image_sent_;

    // OpenCV가 GStreamer pipeline을 감싼 writer입니다.
    // janus_writer_.write(frame)을 호출하면 pipeline 끝의 udpsink가 Janus videoport로 RTP를 보냅니다.
    cv::VideoWriter janus_writer_;
};
