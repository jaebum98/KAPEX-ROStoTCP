#include "ros_to_tcp/ros_to_tcp_bridge.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.h>
#include <thread>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>

std::string serverAddress;
uint16_t serverPort;

RosToTcpBridge::RosToTcpBridge(std::shared_ptr<rclcpp::Node> node) : node_(node) {
    cout << "RosToTcpBridge::RosToTcpBridge"  << endl;

    tcpSocket = std::make_unique<TCPSocket>([](int code, std::string errorMessage) {
        std::cout << "Socket creation error: " << code << " - " << errorMessage << std::endl;
    });

    tcpSocket->onMessageReceived = [this](std::string bytes) {
        auto &pending = pending_tcp_bytes_;
        pending += bytes;
        while (pending.size() >= 6) {
            uint32_t length = 0;
            for (unsigned i = 0; i < 4; ++i)
                length |= static_cast<uint32_t>(static_cast<uint8_t>(pending[i + 2])) << (8 * i);
            if (static_cast<uint8_t>(pending[0]) != 206 || pending[1] != 0 || length > 65536) {
                pending.clear();
                tcpSocket->Close();
                return;
            }
            if (pending.size() < length + 6) return;
            Json::Value message;
            Json::Reader reader;
            const bool parsed = reader.parse(pending.substr(6, length), message);
            pending.erase(0, length + 6);
            if (!parsed || !message.isObject()) continue;
            if (message["command"] == "reqStatus") status_requested_ = true;
            else if (message["command"] == "reqGoal") onMessageRequestGoal(message);
            else if (message["command"] == "reqCancelGoal") onMessageRequestCancelGoal();
            else if (message["command"] == "reqInitialPose") onMessageRequestInitialPose(message);
        }
    };

    tcpSocket->onSocketClosed = [this](int errorCode) {
        RCLCPP_INFO(node_->get_logger(), "Connection closed: %d", errorCode);
        pending_tcp_bytes_.clear();
        netstatus = false;
    };

    initializeSubscribers();
    initializeTimers();
    initializePublishers();
    initializeServiceClients();
}

RosToTcpBridge::~RosToTcpBridge() {
    tcpSocket->Stop();
}

void RosToTcpBridge::initializeSubscribers() {
    abs_pose_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>("/liorf_localization/mapping/odometry", rclcpp::SensorDataQoS(), std::bind(&RosToTcpBridge::absolPoseCallback, this, std::placeholders::_1));
    nav_status_sub_ = node_->create_subscription<std_msgs::msg::String>("/nav_status", 10,std::bind(&RosToTcpBridge::NavStatusCallback, this, std::placeholders::_1));
    goal_pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>("/goal_vis", 10, std::bind(&RosToTcpBridge::goalPoseCallback, this, std::placeholders::_1));
}

void RosToTcpBridge::initializeImageStreamer() {
    if (janus_stream_enabled_) {
        image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(image_topic_, 10, std::bind(&RosToTcpBridge::imageCallback, this, std::placeholders::_1));
        RCLCPP_INFO(node_->get_logger(), "Janus image stream enabled: topic=%s host=%s port=%d",
            image_topic_.c_str(), janus_host_.c_str(), janus_rtp_port_);
    }
}

void RosToTcpBridge::initializeTimers() {
    send_status_timer_ = node_->create_wall_timer(std::chrono::milliseconds(300), std::bind(&RosToTcpBridge::sendStatusToServerCallback, this));
    serverconnect_timer_ = node_->create_wall_timer(std::chrono::seconds(1), std::bind(&RosToTcpBridge::ServerConnectCallback, this));
}

void RosToTcpBridge::initializePublishers() {
    nav_goal_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
    // KAPEX_CLICK_POSE
    initial_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);
}

void RosToTcpBridge::initializeServiceClients() {
    // KAPEX_CANCEL_GOAL
    cancel_goal_client_ = node_->create_client<action_msgs::srv::CancelGoal>("/navigate_to_pose/_action/cancel_goal");
}

void RosToTcpBridge::absolPoseCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    tf2::Transform frame_to_map;
    if (!mapTransform(msg->header, frame_to_map)) return;
    tf2::Transform pose;
    tf2::fromMsg(msg->pose.pose, pose);
    const auto mapped = frame_to_map * pose;
    const auto &position = mapped.getOrigin();
    const double yaw = tf2::getYaw(mapped.getRotation());
    if (!std::isfinite(position.x()) || !std::isfinite(position.y()) ||
        !std::isfinite(position.z()) || !std::isfinite(yaw)) return;

    currentStatus.setPosition(position.x(), position.y(), position.z());
    currentStatus.setOrientation(yaw);
    last_pose_ = std::chrono::steady_clock::now();
    pose_valid_ = true;
}

void RosToTcpBridge::NavStatusCallback(const std_msgs::msg::String::SharedPtr msg) {
    currentStatus.setNavStatus(msg->data);
}

void RosToTcpBridge::goalPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    // KAPEX_TOPIC_GOAL_VISUAL: topic으로 들어온 goal pose를 바로 RMS 서버에 전달
    if (!msg) return;
    sendGoalPoseToServer(*msg);
}

void RosToTcpBridge::imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
    if (!janus_stream_enabled_) return;

    // ROS 카메라 토픽이 30fps/60fps처럼 빠르게 들어와도 Janus 송출 FPS를 제한
    const rclcpp::Time now = node_->now();
    if (last_image_sent_.nanoseconds() != 0 && janus_fps_ > 0) {
        const double elapsed = (now - last_image_sent_).seconds();
        if (elapsed < (1.0 / static_cast<double>(janus_fps_))) return;
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception &e) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
            "Failed to convert image for Janus stream: %s", e.what());
        return;
    }

    cv::Mat frame = cv_ptr->image;
    if (frame.empty()) return;

    // 기본값은 640x360. config.json의 width/height로 조절가능
    if (janus_width_ > 0 && janus_height_ > 0 &&
        (frame.cols != janus_width_ || frame.rows != janus_height_)) {
        cv::resize(frame, frame, cv::Size(janus_width_, janus_height_));
    }

    if (!janus_writer_ready_ && !openJanusVideoWriter(frame.size())) return;

    // frame -> appsrc -> videoconvert -> H264 encoder -> rtph264pay -> udpsink -> Janus UDP 5004
    janus_writer_.write(frame);
    last_image_sent_ = now;
}

bool RosToTcpBridge::openJanusVideoWriter(const cv::Size &frameSize) {
    const std::vector<std::string> pipelines = makeJanusGStreamerPipelines(frameSize);

    for (const auto &pipeline : pipelines) {
        janus_writer_.open(pipeline, cv::CAP_GSTREAMER, 0, janus_fps_, frameSize, true);
        if (janus_writer_.isOpened()) {
            janus_writer_ready_ = true;
            RCLCPP_INFO(node_->get_logger(), "Janus GStreamer pipeline opened: %s", pipeline.c_str());
            return true;
        }

        janus_writer_.release();
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
            "Failed Janus GStreamer pipeline candidate: %s", pipeline.c_str());
    }

    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
        "Failed to open every Janus H264 pipeline. Install a GStreamer H264 encoder such as x264enc, openh264enc, or avenc_h264.");
    return false;
}

std::vector<std::string> RosToTcpBridge::makeJanusGStreamerPipelines(const cv::Size &frameSize) const {
    std::ostringstream base;
    base
        << "appsrc is-live=true block=false format=time "
        << "! video/x-raw,format=BGR,width=" << frameSize.width
        << ",height=" << frameSize.height
        << ",framerate=" << janus_fps_ << "/1 "
        << "! videoconvert "
        << "! video/x-raw,format=I420 ";

    std::ostringstream sink;
    sink
        << "! rtph264pay config-interval=1 pt=96 "
        << "! udpsink host=" << janus_host_
        << " port=" << janus_rtp_port_
        << " sync=false async=false";

    const int keyFrameInterval = std::max(1, janus_fps_);
    std::vector<std::string> pipelines;
    {
        std::ostringstream pipeline;
        pipeline << base.str()
            << "! x264enc tune=zerolatency speed-preset=ultrafast bitrate=" << janus_bitrate_kbps_
            << " key-int-max=" << keyFrameInterval << " "
            << sink.str();
        pipelines.push_back(pipeline.str());
    }
    {
        std::ostringstream pipeline;
        pipeline << base.str()
            << "! openh264enc bitrate=" << (janus_bitrate_kbps_ * 1000)
            << " gop-size=" << keyFrameInterval << " "
            << sink.str();
        pipelines.push_back(pipeline.str());
    }
    {
        std::ostringstream pipeline;
        pipeline << base.str()
            << "! avenc_h264 bitrate=" << (janus_bitrate_kbps_ * 1000)
            << " g=" << keyFrameInterval << " "
            << sink.str();
        pipelines.push_back(pipeline.str());
    }

    return pipelines;
}

void RosToTcpBridge::sendStatusToServerCallback() {
    if (netstatus)
        sendStatusToServer();
}

void RosToTcpBridge::ServerConnectCallback() {
    if (!netstatus) connectToServer(serverAddress, serverPort);
}

int RosToTcpBridge::sendStatusToServer() {
    Json::Value sendbuffer;
    currentStatus.writeRobotStatus(sendbuffer);
    sendbuffer["pose_valid"] = pose_valid_ &&
        std::chrono::steady_clock::now() - last_pose_ < std::chrono::seconds(2);
    // cout << sendbuffer << endl;
    Json::Value jsonData;
    jsonData["type"] = "STATUS";
    jsonData["content"] = sendbuffer;

    Json::StreamWriterBuilder writer;
    std::string jsonstring = Json::writeString(writer, jsonData);
    tcpSocket->SendJson(jsonstring);
    return 0;
}

int RosToTcpBridge::sendGoalPoseToServer(const geometry_msgs::msg::PoseStamped &msg) {
    // KAPEX_TOPIC_GOAL_VISUAL: /goal_pose topic 내용을 RMS 백엔드가 이해하기 쉬운 JSON으로 바꿉니다.
    // 단위는 ROS map 좌표계 그대로 meter/radian quaternion입니다.
    if (!netstatus) return 1;

    Json::Value pose;
    pose["x"] = msg.pose.position.x;
    pose["y"] = msg.pose.position.y;
    pose["z"] = msg.pose.position.z;
    pose["orix"] = msg.pose.orientation.x;
    pose["oriy"] = msg.pose.orientation.y;
    pose["oriz"] = msg.pose.orientation.z;
    pose["oriw"] = msg.pose.orientation.w;
    pose["frame_id"] = msg.header.frame_id;

    Json::Value jsonData;
    jsonData["type"] = "GOAL_POSE";
    jsonData["content"] = pose;

    Json::StreamWriterBuilder writer;
    std::string jsonstring = Json::writeString(writer, jsonData);
    tcpSocket->SendJson(jsonstring);

    RCLCPP_INFO(node_->get_logger(), "Forwarded /goal_pose to RMS: x=%.3f y=%.3f z=%.3f",
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z);
    return 0;
}

int RosToTcpBridge::loadConfig(std::string filename) {
    std::ifstream cfgfile(filename);
    Json::Value root;
    cout << "filename =" << filename << endl;

    if (!cfgfile.is_open()) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to open config file: %s", filename.c_str());
        return 1;
    }

    Json::CharReaderBuilder builder;
    std::string errs;
    if (!Json::parseFromStream(builder, cfgfile, &root, &errs)) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to parse config file %s: %s", filename.c_str(), errs.c_str());
        return 1;
    }

    std::string name = root["robotName"].asString();
    serverAddress = root["server"].asString();
    serverPort = root["port"].asUInt();
    std::string robotID = root["robotID"].asString();

    // Janus 송출 설정을 config.json에서 읽음
    // 이 값들은 image subscriber 생성과 GStreamer RTP 송출 pipeline 구성에 사용
    //
    // enabled: true이면 ROS image topic을 Janus로 송출
    //
    // image_topic: 구독할 ROS 이미지 토픽
    //
    // host / rtp_port:
    //   Janus Streaming plugin이 RTP를 받을 주소와 UDP 포트
    //   같은 PC에서 Janus가 돌면 host는 127.0.0.1이 가장 안전
    //
    // fps / width / height / bitrate_kbps: 관제 화면용 영상 품질과 지연을 조절하는 값
    const Json::Value janus = root["janus_stream"];
    janus_stream_enabled_ = janus.get("enabled", false).asBool();
    image_topic_ = janus.get("image_topic", image_topic_).asString();
    janus_host_ = janus.get("host", janus_host_).asString();
    janus_rtp_port_ = janus.get("rtp_port", janus_rtp_port_).asInt();
    janus_fps_ = janus.get("fps", janus_fps_).asInt();
    janus_width_ = janus.get("width", janus_width_).asInt();
    janus_height_ = janus.get("height", janus_height_).asInt();
    janus_bitrate_kbps_ = janus.get("bitrate_kbps", janus_bitrate_kbps_).asInt();

    cout << "int RosToTcpBridge::loadConfig(string filename)" << endl << "===========================" << endl;
    cout << "RobotName = " << name << endl;
    cout << "robotID = " << robotID << endl;
    cout << "serverAddress = " << serverAddress << ", port = " << serverPort << endl;
    cout << "janus_stream.enabled = " << janus_stream_enabled_ << endl;
    cout << "janus_stream.topic = " << image_topic_ << ", host = " << janus_host_ << ", rtp_port = " << janus_rtp_port_ << endl;

    setRobotName(name);
    setRobotID(robotID);
    initializeImageStreamer();
    initializeNavigationTelemetry();
    return 0;
}

int RosToTcpBridge::setRobotName(string name)
{
    return currentStatus.setRobotName(name);
}

int RosToTcpBridge::setRobotID(string robotID)
{
    return currentStatus.setRobotID(robotID);
}

int RosToTcpBridge::onMessageRequestStatus(TCPSocket* tcpSocket) {
    sendStatusToServer();
    return 0;
}

int RosToTcpBridge::onMessageRequestGoal(Json::Value &rMessage) {

    // KAPEX_CLICK_POSE
    double position_x= rMessage["goalpoint"]["goal_posx"].asDouble();
    double position_y= rMessage["goalpoint"]["goal_posy"].asDouble();
    double position_z= rMessage["goalpoint"]["goal_posz"].asDouble();
    double orientation_x= rMessage["goalpoint"]["goal_orix"].asDouble();
    double orientation_y= rMessage["goalpoint"]["goal_oriy"].asDouble();
    double orientation_z= rMessage["goalpoint"]["goal_oriz"].asDouble();
    double orientation_w= rMessage["goalpoint"]["goal_oriw"].asDouble();

    goal_msg.header.stamp = node_->now(); 
    goal_msg.header.frame_id = "map"; 

    goal_msg.pose.position.x = position_x;
    goal_msg.pose.position.y = position_y; 
    goal_msg.pose.position.z = position_z;

    goal_msg.pose.orientation.x = orientation_x;
    goal_msg.pose.orientation.y = orientation_y;
    goal_msg.pose.orientation.z = orientation_z;
    goal_msg.pose.orientation.w = orientation_w; 
    
    nav_goal_pub_->publish(goal_msg);
    return 0;
}

int RosToTcpBridge::onMessageRequestCancelGoal() {

    // KAPEX_CANCEL_GOAL
    if (!cancel_goal_client_) {
        RCLCPP_ERROR(node_->get_logger(), "Cancel goal client is not initialized");
        return -1;
    }

    if (!cancel_goal_client_->wait_for_service(std::chrono::milliseconds(500))) {
        RCLCPP_WARN(node_->get_logger(), "Cancel goal service is not available: /navigate_to_pose/_action/cancel_goal");
        return -1;
    }

    auto request = std::make_shared<action_msgs::srv::CancelGoal::Request>();
    request->goal_info.goal_id.uuid.fill(0);
    request->goal_info.stamp.sec = 0;
    request->goal_info.stamp.nanosec = 0;

    cancel_goal_client_->async_send_request(
        request,
        [this](rclcpp::Client<action_msgs::srv::CancelGoal>::SharedFuture future) {
            const auto response = future.get();
            RCLCPP_INFO(node_->get_logger(), "Cancel goal response: return_code=%d, goals_canceling=%zu",
                response->return_code, response->goals_canceling.size());
        }
    );

    RCLCPP_INFO(node_->get_logger(), "Requested Nav2 cancel goal from RMS");
    return 0;
}

int RosToTcpBridge::onMessageRequestInitialPose(Json::Value &rMessage) {

    // KAPEX_CLICK_POSE: RMS 3D 맵에서 클릭한 localization 초기 pose
    // Nav2/RViz의 /initialpose는 covariance가 포함된 PoseWithCovarianceStamped를 사용
    double position_x = rMessage["initialpose"]["posx"].asDouble();
    double position_y = rMessage["initialpose"]["posy"].asDouble();
    double position_z = rMessage["initialpose"]["posz"].asDouble();
    double orientation_x = rMessage["initialpose"]["orix"].asDouble();
    double orientation_y = rMessage["initialpose"]["oriy"].asDouble();
    double orientation_z = rMessage["initialpose"]["oriz"].asDouble();
    double orientation_w = rMessage["initialpose"]["oriw"].asDouble();

    initial_pose_msg_.header.stamp = node_->now();
    initial_pose_msg_.header.frame_id = "map";

    initial_pose_msg_.pose.pose.position.x = position_x;
    initial_pose_msg_.pose.pose.position.y = position_y;
    initial_pose_msg_.pose.pose.position.z = position_z;

    initial_pose_msg_.pose.pose.orientation.x = orientation_x;
    initial_pose_msg_.pose.pose.orientation.y = orientation_y;
    initial_pose_msg_.pose.pose.orientation.z = orientation_z;
    initial_pose_msg_.pose.pose.orientation.w = orientation_w;

    // KAPEX_CLICK_POSE: RViz/Nav2에서 흔히 쓰는 2D initial pose covariance 값
    // x/y와 yaw에만 의미 있는 불확실성을 두고, 나머지는 0
    initial_pose_msg_.pose.covariance.fill(0.0);
    initial_pose_msg_.pose.covariance[0] = 0.25;    // x variance
    initial_pose_msg_.pose.covariance[7] = 0.25;    // y variance
    initial_pose_msg_.pose.covariance[35] = 0.0685; // yaw variance

    initial_pose_pub_->publish(initial_pose_msg_);
    RCLCPP_INFO(node_->get_logger(), "Published /initialpose from RMS click: x=%.3f y=%.3f yaw_z=%.3f yaw_w=%.3f",
        position_x, position_y, orientation_z, orientation_w);
    return 0;
}

int RosToTcpBridge::onSendConnect(TCPSocket* tcpSocket) {
    cout << "Connected to the server successfully." << endl;
    Json::Value sendbuffer;
    currentStatus.writeRobotinitdata(sendbuffer);

    Json::Value jsonData;
    jsonData["type"] = "CONNECT";
    jsonData["content"] = sendbuffer;

    Json::StreamWriterBuilder writer;
    std::string jsonstring = Json::writeString(writer, jsonData);
    return tcpSocket->SendJson(jsonstring);
}

int RosToTcpBridge::connectToServer(std::string host, uint16_t port) {
    int ret = 0;
    tcpSocket->Connect(host, port,
        [&]() {
            cout << "connect 443" << endl;
            netstatus = onSendConnect(tcpSocket.get()) >= 0;
        },
        [&](int errorCode, std::string errorMessage) {
            cout << errorCode << " : " << errorMessage << endl;
            netstatus = 0;
            ret = 1;
        });

    return ret;
}

void RosToTcpBridge::update() {
    if (status_requested_.exchange(false) && netstatus) sendStatusToServer();
    sendNavigationTelemetry();
} 
