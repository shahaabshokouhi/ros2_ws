// ORB-SLAM3 multi-agent ROS 2 node.
//
// Inter-agent messages: orbslam3_msgs, on the shared topics /orb_slam3/...
// (mappoints, single_mappoint, kf_bow, agent_request, camera_calib, kf_data,
// owner_update, back_observations). Per-agent topics are /<agent>/orb_slam3/...
// (until 15 Oct 2026 the shared topics and messages were named orb_slam2 /
// orbslam2_msgs, from the ORB-SLAM2 node they were first written for).
//
// Main-map policy (implemented in the ORB_SLAM3 library): only points from
// the agent's qualified MAIN map are popped for sharing; while the robot is
// lost in a temporary map, nothing new is shared until it merges into main.

#include <cstring>
#include <array>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <opencv2/opencv.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "ImuTypes.h"
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/multi_array_dimension.hpp>

#include <orbslam3_msgs/msg/map_point.hpp>
#include <orbslam3_msgs/msg/map_point_array.hpp>
#include <orbslam3_msgs/msg/key_frame_bo_w.hpp>
#include <execinfo.h>
#include <csignal>
#include <unistd.h>
#include <orbslam3_msgs/msg/agent_request.hpp>
#include <orbslam3_msgs/msg/camera_calib.hpp>
#include <orbslam3_msgs/msg/key_frame_data.hpp>
#include <orbslam3_msgs/msg/owner_update.hpp>
#include <rclcpp/serialization.hpp>
#include <fstream>
#include <orbslam3_msgs/msg/back_observations.hpp>

#include <MapPoint.h>
#include <System.h>
#include <KeyFrame.h>
#include <Tracking.h>
#include "occupancy_mapper.hpp"

#include <atomic>
#include <unordered_map>
#include <mutex>
#include <queue>
#include <deque>
#include <thread>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <cmath>
#include <vector>
#include <array>
#include <algorithm>
#include <pthread.h>
#include <sched.h>


class ORBSLAM3Node : public rclcpp::Node {
public:
    ORBSLAM3Node(const rclcpp::NodeOptions &options)
        : Node("orb_slam3_node", options)
        {
            RCLCPP_INFO(this->get_logger(), "Node initialized as '%s' (ORB-SLAM3)", this->get_name());

            std::string vocab_file = this->declare_parameter<std::string>("vocab_file");
            std::string settings_file = this->declare_parameter<std::string>("settings_file");
            output_dir_ = this->declare_parameter<std::string>("output_dir", ".");

            // Offline neural-SDF dataset saving: when enabled, every tracked
            // frame's RGB + raw depth is written to a slam_00N folder, and at
            // shutdown the optimized keyframe poses are exported so the folder
            // matches the neural-sdf-lab/rgbd_pipeline dataset format.
            save_keyframes_    = this->declare_parameter<bool>("save_keyframes", false);
            result_dir_param_  = this->declare_parameter<std::string>("result_dir", "");

            agent_name_ = this->get_name();
            // Several robots on one /tf (multi-robot simulation): frame_prefix
            // "sim_1" makes every frame this node and its grid publish
            // sim_1/map, sim_1/map_nav, sim_1/odom, ... Empty (the robots): unchanged.
            {
                const std::string fp = this->declare_parameter<std::string>("frame_prefix", "");
                frame_prefix_ = fp.empty() ? "" : fp + "/";
                map_frame_ = frame_prefix_ + "map";
                camera_frame_ = frame_prefix_ + "camera_color_optical_frame";
            }
            ma_method_ = this->declare_parameter<std::string>("ma_method", "new");
            // The two multi-agent methods share different things, and sharing
            // both at once is not just wasted bandwidth: ImportHighQualityMapPoints
            // maintains its own per-keyframe HQ-BoW for the hq-mpshare matcher,
            // so streaming map points while running "new" also churns state the
            // KF-sharing matcher has no use for. Map points are therefore only
            // published for hq-mpshare; "new" shares BoWs and full keyframes.
            if (ma_method_ == "new") {
                publish_mappoints = false;
                publish_single_mappoint = false;
            }
            // sensor: "rgbd" (default: the robots, Isaac) or "stereo" (rectified
            // stereo pairs, e.g. KITTI replays). Stereo takes the left image on
            // /<agent>/stereo/left/image_raw and the right on .../right/image_raw;
            // they go through the same synchronizer as color + depth.
            const std::string sensor = this->declare_parameter<std::string>("sensor", "rgbd");
            stereo_ = (sensor == "stereo");
            if (!stereo_ && sensor != "rgbd")
                throw std::runtime_error("sensor must be 'rgbd' or 'stereo', got '" + sensor + "'");
            const std::string color_topic = std::string("/") + agent_name_ + (stereo_
                ? std::string("/stereo/left/image_raw") : std::string("/camera/realsense2_camera/color/image_raw"));
            const std::string depth_topic = std::string("/") + agent_name_ + (stereo_
                ? std::string("/stereo/right/image_raw") : std::string("/camera/realsense2_camera/depth/image_rect_raw"));
            const std::string imu_topic   = std::string("/") + agent_name_ + std::string("/camera/realsense2_camera/imu");

            // --- RGBD-Inertial vs plain RGBD -----------------------------------
            // use_imu param: "auto" (default) uses IMU iff the settings file has
            // IMU calibration (IMU.T_b_c1); "true"/"false" force it. IMU requires
            // that calibration, so gating on it makes "auto" deterministic and
            // safe — a camera/settings without IMU calibration runs plain RGBD
            // exactly as before.
            // Default "false" (plain RGBD). Opt into inertial with use_imu:=true
            // (or run_slam3.sh --imu); "auto" enables IMU iff settings have
            // IMU.T_b_c1. Default is visual-only because inertial init drifts when
            // the camera sits still.
            const std::string use_imu_param = this->declare_parameter<std::string>("use_imu", "false");
            bool settings_have_imu = false;
            {
                cv::FileStorage fs_imu(settings_file, cv::FileStorage::READ);
                settings_have_imu = fs_imu.isOpened() && !fs_imu["IMU.T_b_c1"].empty();
            }
            if (use_imu_param == "true")       use_imu_ = settings_have_imu;
            else if (use_imu_param == "false") use_imu_ = false;
            else /* auto */                    use_imu_ = settings_have_imu;

            if (stereo_ && use_imu_) {
                RCLCPP_WARN(this->get_logger(), "use_imu is not supported with sensor:=stereo; running plain stereo.");
                use_imu_ = false;
            }
            if (use_imu_param == "true" && !settings_have_imu)
                RCLCPP_WARN(this->get_logger(),
                    "use_imu:=true but settings '%s' has no IMU.T_b_c1 calibration; "
                    "falling back to plain RGBD.", settings_file.c_str());
            RCLCPP_INFO(this->get_logger(), "SLAM sensor mode: %s",
                        stereo_ ? "Stereo" : use_imu_ ? "RGBD-Inertial (IMU_RGBD)" : "RGBD");

            slam_ = std::make_unique<ORB_SLAM3::System>(
                vocab_file,
                settings_file,
                stereo_ ? ORB_SLAM3::System::STEREO : use_imu_ ? ORB_SLAM3::System::IMU_RGBD : ORB_SLAM3::System::RGBD,
                /*bUseViewer=*/false,
                /*initFr=*/0,
                /*strSequence=*/std::string(),
                agent_name_,
                ma_method_);

            // ORB-SLAM3 settings use the Camera1.* keys; fall back to the
            // ORB-SLAM2 Camera.* names so either file format works here.
            cv::FileStorage fsettings(settings_file, cv::FileStorage::READ);
            fx_ = readIntrinsic(fsettings, "Camera1.fx", "Camera.fx");
            fy_ = readIntrinsic(fsettings, "Camera1.fy", "Camera.fy");
            cx_ = readIntrinsic(fsettings, "Camera1.cx", "Camera.cx");
            cy_ = readIntrinsic(fsettings, "Camera1.cy", "Camera.cy");
            expected_width_  = (int)fsettings["Camera.width"];
            expected_height_ = (int)fsettings["Camera.height"];

            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

            // Small grayscale view of what the robot sees, for driving it from
            // another computer (teleop). Off by default: a 320x240 mono image
            // at 5 Hz is ~0.4 MB/s on the network, which multi-agent runs
            // should not pay.
            if (this->declare_parameter<bool>("publish_gray", false)) {
                gray_rate_hz_ = this->declare_parameter<double>("gray_rate_hz", 5.0);
                gray_width_   = this->declare_parameter<int>("gray_width", 320);
                gray_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
                    agent_name_ + "/orb_slam3/gray", rclcpp::QoS(1).reliable());
            }

            // Occupancy grid for Nav2 from the depth images (occupancy_mapper.hpp).
            // Off by default: it adds the map_nav / base_link frames and a
            // per-frame depth pass that multi-agent runs do not need.
            // nav_frames (needs occupancy_grid): REP-105 frames for Nav2 --
            // map -> map_nav -> odom -> base_footprint -> camera, with the base
            // driver's wheel odometry for odom -> base_footprint. The SLAM pose
            // is then published as the map_nav -> odom correction instead of
            // map -> camera (a TF frame has one parent). Everything else,
            // multi-agent sharing included, is unchanged.
            nav_frames_ = this->declare_parameter<bool>("nav_frames", false);
            if (this->declare_parameter<bool>("occupancy_grid", false) || nav_frames_) {
                auto gp = orbslam3_nav::GridParams::declare(this);
                gp.navFrames = nav_frames_;
                for (std::string* f : {&gp.globalFrame, &gp.baseFrame, &gp.scanFrame, &gp.odomFrame,
                                       &gp.cameraFrame, &gp.slamFrame})
                    *f = frame_prefix_ + *f;
                grid_ = std::make_unique<orbslam3_nav::OccupancyMapper>(
                    this, slam_.get(), fx_, fy_, cx_, cy_, gp, agent_name_);
                RCLCPP_INFO(this->get_logger(),
                            "[grid] occupancy grid on: /%s/map in frame %s, obstacles %.2f-%.2f m "
                            "above the floor within %.1f m", agent_name_.c_str(),
                            gp.globalFrame.c_str(), gp.minHeight, gp.maxHeight, gp.maxRange);
            }

            auto qos = rclcpp::QoS(rclcpp::KeepLast(5000)).reliable().durability_volatile();

            hq_pointcloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
                agent_name_ + "/orb_slam3/hq_pointcloud", 10);
            merged_map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
                agent_name_ + "/orb_slam3/merged_map", 10);
            merge_tf_pub_ = this->create_publisher<geometry_msgs::msg::TransformStamped>(
                agent_name_ + "/orb_slam3/merge_transform", 10);
            pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
                agent_name_ + "/orb_slam3/pose", 10);
            // Inter-agent topics: identical to the ORB-SLAM2 node for wire
            // compatibility in a mixed fleet — do not rename.
            mappoint_pub_ = this->create_publisher<orbslam3_msgs::msg::MapPointArray>(
                "orb_slam3/mappoints", 10);
            single_mappoint_pub_ = this->create_publisher<orbslam3_msgs::msg::MapPoint>(
                "orb_slam3/single_mappoint", qos);
            kf_bow_pub_ = this->create_publisher<orbslam3_msgs::msg::KeyFrameBoW>(
                "orb_slam3/kf_bow", qos);
            // On-demand KF exchange ("new" method). Global topics so every
            // agent both requests and answers — distributed & symmetric.
            // `qos` is reliable + deep, so requests/replies are not dropped.
            agent_req_pub_ = this->create_publisher<orbslam3_msgs::msg::AgentRequest>(
                "orb_slam3/agent_request", qos);
            calib_pub_ = this->create_publisher<orbslam3_msgs::msg::CameraCalib>(
                "orb_slam3/camera_calib", qos);
            kf_data_pub_ = this->create_publisher<orbslam3_msgs::msg::KeyFrameData>(
                "orb_slam3/kf_data", qos);
            // Ownership ("new" method): owners broadcast what moved; copy
            // holders send their sightings of an owner's landmarks back to it.
            owner_update_pub_ = this->create_publisher<orbslam3_msgs::msg::OwnerUpdate>(
                "orb_slam3/owner_update", qos);
            back_obs_pub_ = this->create_publisher<orbslam3_msgs::msg::BackObservations>(
                "orb_slam3/back_observations", qos);
            // The whole trajectory, republished every frame: for RViz on one
            // robot only. With prefixed frames (several robots) it is neither
            // kept nor published -- it grows without bound and nothing uses it.
            if (frame_prefix_.empty())
                path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
                    agent_name_ + "/orb_slam3/path", 10);
            // image_plane_pub_ disabled — image-plane point-cloud publishing
            // was commented out (user request). Re-enable by uncommenting both
            // this and the image_plane_pub_ member + publish block in syncCallback.
            // image_plane_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            //     agent_name_ + "/orb_slam3/image_plane", 10);
            slam_metrics_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
                agent_name_ + "/orb_slam3/slam_metrics", 10);
            // Graph links per peer ("sim_2:12 sim_3:4": fused inter-agent
            // measurements behind each peer's alignment), every 2 s.
            ma_links_pub_ = this->create_publisher<std_msgs::msg::String>(
                agent_name_ + "/orb_slam3/ma_links", 10);
            path_msg_.header.frame_id = map_frame_;

            // Tracking (image sync) gets its own callback group so it can be
            // spun on a dedicated thread, isolated from the inter-agent
            // map-point receive callback and the merged-map timer. In a
            // single-threaded executor those all share one thread with
            // TrackRGBD, so in multi-agent runs the flood of incoming map
            // points serializes ahead of tracking and delays frames — which is
            // why tracking loss is far rarer in single-agent runs. Created with
            // automatically_add_to_executor_with_node=false so main() can hand
            // it to a separate executor.
            tracking_cpu_    = this->declare_parameter<int>("tracking_cpu", -1);
            tracking_rtprio_ = this->declare_parameter<int>("tracking_rtprio", 0);
            tracking_cbg_ = this->create_callback_group(
                rclcpp::CallbackGroupType::MutuallyExclusive,
                /*automatically_add_to_executor_with_node=*/false);

            rclcpp::SubscriptionOptions track_opts;
            track_opts.callback_group = tracking_cbg_;
            // image_queue: frames each camera subscription keeps while tracking
            // is busy. Tracking runs inside the sync callback, so with the
            // default depth 10 a robot tracking at 6-12 Hz from a 30 Hz camera
            // always took the OLDEST of up to 10 waiting frames: the pose was
            // 0.47 s old on the robots (lab, 8 and 11 Dec 2026: frames.csv wall
            // minus stamp) while tracking itself took 35-55 ms. Depth 1 keeps
            // only the newest frame, so tracking always works on the present.
            // Replays that must process every frame pass image_queue:=10.
            image_queue_ = this->declare_parameter<int>("image_queue", 1);
            rmw_qos_profile_t img_qos = rmw_qos_profile_default;
            img_qos.depth = (size_t)std::max(1, image_queue_);
            color_sub_.subscribe(this, color_topic, img_qos, track_opts);
            depth_sub_.subscribe(this, depth_topic, img_qos, track_opts);

            using std::placeholders::_1;
            // Left in the node's default callback group -> handled by the
            // auxiliary executor, never on the tracking thread.
            mappoint_sub_ = this->create_subscription<orbslam3_msgs::msg::MapPoint>(
                "/orb_slam3/single_mappoint", qos,
                std::bind(&ORBSLAM3Node::importMapPointCallback, this, _1));
            // Batched sharing channel (default). All updated agents publish and
            // consume MapPointArray; the single-point sub above stays for a
            // mixed fleet with legacy publishers.
            mappoint_array_sub_ = this->create_subscription<orbslam3_msgs::msg::MapPointArray>(
                "/orb_slam3/mappoints", qos,
                std::bind(&ORBSLAM3Node::importMapPointArrayCallback, this, _1));
            kf_bow_sub_ = this->create_subscription<orbslam3_msgs::msg::KeyFrameBoW>(
                "/orb_slam3/kf_bow", qos,
                std::bind(&ORBSLAM3Node::importKeyFrameBoWCallback, this, _1));
            agent_req_sub_ = this->create_subscription<orbslam3_msgs::msg::AgentRequest>(
                "/orb_slam3/agent_request", qos,
                std::bind(&ORBSLAM3Node::agentRequestCallback, this, _1));
            calib_sub_ = this->create_subscription<orbslam3_msgs::msg::CameraCalib>(
                "/orb_slam3/camera_calib", qos,
                std::bind(&ORBSLAM3Node::cameraCalibCallback, this, _1));
            kf_data_sub_ = this->create_subscription<orbslam3_msgs::msg::KeyFrameData>(
                "/orb_slam3/kf_data", qos,
                std::bind(&ORBSLAM3Node::keyFrameDataCallback, this, _1));
            owner_update_sub_ = this->create_subscription<orbslam3_msgs::msg::OwnerUpdate>(
                "/orb_slam3/owner_update", qos,
                std::bind(&ORBSLAM3Node::ownerUpdateCallback, this, _1));
            back_obs_sub_ = this->create_subscription<orbslam3_msgs::msg::BackObservations>(
                "/orb_slam3/back_observations", qos,
                std::bind(&ORBSLAM3Node::backObservationsCallback, this, _1));

            // Background worker thread: processes ImportHighQualityMapPoints
            // batches so the ROS callback thread is never blocked.
            import_worker_ = std::thread(&ORBSLAM3Node::importWorkerLoop, this);

            merged_map_timer_ = this->create_wall_timer(
                std::chrono::milliseconds(2000),
                std::bind(&ORBSLAM3Node::publishMergedMap, this));

            sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), color_sub_, depth_sub_);
            sync_->registerCallback(std::bind(&ORBSLAM3Node::syncCallback, this, std::placeholders::_1, std::placeholders::_2));

            // Test switch: true on /<agent>/orb_slam3/test_blind feeds black
            // frames (no features, no depth) until false -- a tracking loss on
            // demand, to test what follows it (simulation or robot).
            blind_sub_ = this->create_subscription<std_msgs::msg::Bool>(
                agent_name_ + "/orb_slam3/test_blind", 10,
                [this](std_msgs::msg::Bool::ConstSharedPtr m) {
                    if (m->data != test_blind_.exchange(m->data))
                        RCLCPP_WARN(this->get_logger(), "[test] camera %s",
                                    m->data ? "BLINDED (black frames, no depth)" : "back");
                });

            // IMU stream (RGBD-Inertial only). SensorDataQoS gives a deep,
            // best-effort queue so 200 Hz samples are not dropped while the
            // tracking thread is busy. Buffered here (default callback group /
            // aux executor) and drained per-frame in syncCallback. Requires the
            // launch to enable the united /imu topic (unite_imu_method).
            if (use_imu_) {
                imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
                    imu_topic, rclcpp::SensorDataQoS(),
                    std::bind(&ORBSLAM3Node::imuCallback, this, std::placeholders::_1));
            }

            // fx_/expected_width_ are set above, so the dataset (and its
            // metadata.json intrinsics) can be created now.
            if (save_keyframes_) {
                setupKeyframeDataset();
                save_worker_ = std::thread(&ORBSLAM3Node::saveWorkerLoop, this);
            }
        }


private:

    static float readIntrinsic(const cv::FileStorage& fs,
                               const char* primary, const char* fallback) {
        cv::FileNode n = fs[primary];
        if (!n.empty()) return (float)n;
        return (float)fs[fallback];
    }

    // Buffer one IMU sample. The united /imu message carries both accelerometer
    // (linear_acceleration) and gyroscope (angular_velocity) for one timestamp.
    void imuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
        ORB_SLAM3::IMU::Point p(
            msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z,
            msg->angular_velocity.x,    msg->angular_velocity.y,    msg->angular_velocity.z,
            rclcpp::Time(msg->header.stamp).seconds());
        std::lock_guard<std::mutex> lk(imu_mutex_);
        imu_buffer_.push_back(p);
    }

    // Pop all buffered IMU samples up to (and including) the frame timestamp.
    // ORB-SLAM3 expects the measurements between the previous and current image.
    std::vector<ORB_SLAM3::IMU::Point> drainImuUpTo(double frame_time) {
        std::vector<ORB_SLAM3::IMU::Point> out;
        std::lock_guard<std::mutex> lk(imu_mutex_);
        while (!imu_buffer_.empty() && imu_buffer_.front().t <= frame_time) {
            out.push_back(imu_buffer_.front());
            imu_buffer_.pop_front();
        }
        return out;
    }

    void syncCallback(const sensor_msgs::msg::Image::ConstSharedPtr& color_msg,
                     const sensor_msgs::msg::Image::ConstSharedPtr& depth_msg) {

        cv::Mat depth_normalized;
        cv::Mat depth_raw16;   // original 16UC1 depth in millimeters (for saving)
        cv::Mat bgr_image;
        cv::Mat right_image;   // stereo: the right image arrives in depth_msg
        std::vector<ORB_SLAM3::MapPoint*> vpHighQualityMapPoints;

        // Process color image
        try {
            auto cv_ptr = cv_bridge::toCvShare(color_msg, sensor_msgs::image_encodings::RGB8);
            cv::cvtColor(cv_ptr->image, bgr_image, cv::COLOR_RGB2BGR);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception (color): %s", e.what());
        } catch (cv::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "OpenCV exception (color): %s", e.what());
        }

        // Process depth image: 16UC1 millimetres from the RealSense, or 32FC1
        // metres (e.g. Isaac Sim through jetracer_sim); invalid depth -> 0.
        // Stereo: the second image is the right camera's, converted like the left.
        if (stereo_) {
            try {
                auto cv_ptr = cv_bridge::toCvShare(depth_msg, sensor_msgs::image_encodings::RGB8);
                cv::cvtColor(cv_ptr->image, right_image, cv::COLOR_RGB2BGR);
            } catch (cv_bridge::Exception& e) {
                RCLCPP_ERROR(this->get_logger(), "cv_bridge exception (right): %s", e.what());
            }
        } else try {
            if (depth_msg->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
                auto cv_ptr = cv_bridge::toCvShare(depth_msg);
                depth_normalized = cv_ptr->image.clone();
                cv::patchNaNs(depth_normalized, 0.0);
                depth_normalized.setTo(0.0f, (depth_normalized > 65.0f) | (depth_normalized < 0.0f));
                if (save_keyframes_) depth_normalized.convertTo(depth_raw16, CV_16UC1, 1000.0);
            } else {
                auto cv_ptr = cv_bridge::toCvShare(depth_msg, sensor_msgs::image_encodings::TYPE_16UC1);

                if (save_keyframes_) depth_raw16 = cv_ptr->image.clone();
                cv_ptr->image.convertTo(depth_normalized, CV_32FC1, 1.0 / 1000.0);
                depth_normalized.setTo(0.0f, cv_ptr->image == 0);
            }
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception (depth): %s", e.what());
        }

        if (test_blind_.load()) {          // test switch (see blind_sub_)
            if (!bgr_image.empty()) bgr_image = cv::Mat::zeros(bgr_image.size(), bgr_image.type());
            if (!stereo_ && !depth_normalized.empty())
                depth_normalized = cv::Mat::zeros(depth_normalized.size(), depth_normalized.type());
        }

        double timestamp = rclcpp::Time(color_msg->header.stamp).seconds();

        // Process images with ORB-SLAM3
        Sophus::SE3f Tcw;
        bool trackingOk = false;
        if (slam_) {

            const cv::Mat& second = stereo_ ? right_image : depth_normalized;
            if (bgr_image.empty() || second.empty()) {
                RCLCPP_WARN_ONCE(this->get_logger(), "Skipping frame: empty %s image",
                                 stereo_ ? "left or right" : "color or depth");
                return;
            }

            // The camera MUST stream the resolution the calibration was made
            // for. Newer realsense2_camera drivers ignore the old
            // color_width/height params and silently stream 1280x720, which
            // corrupts all SLAM geometry (wrong fx/cx for every unprojection).
            if (expected_width_ > 0 &&
                (bgr_image.cols != expected_width_ || bgr_image.rows != expected_height_)) {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "Image resolution %dx%d does NOT match settings %dx%d — SLAM geometry "
                    "will be wrong! Fix the camera profile (rgb_camera.color_profile) "
                    "in the launch file. Dropping frames.",
                    bgr_image.cols, bgr_image.rows, expected_width_, expected_height_);
                return;
            }
            if (second.cols != bgr_image.cols || second.rows != bgr_image.rows) {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "%s resolution %dx%d does not match %s %dx%d — is the %s topic being "
                    "remapped correctly? Dropping frames.", stereo_ ? "Right" : "Depth",
                    second.cols, second.rows, stereo_ ? "left" : "color", bgr_image.cols, bgr_image.rows,
                    stereo_ ? "right" : "aligned depth");
                return;
            }

            try {
                const auto t0 = std::chrono::steady_clock::now();
                if (stereo_) {
                    Tcw = slam_->TrackStereo(bgr_image, right_image, timestamp);
                } else if (use_imu_) {
                    // IMU samples accumulated since the previous frame.
                    std::vector<ORB_SLAM3::IMU::Point> vImuMeas = drainImuUpTo(timestamp);
                    Tcw = slam_->TrackRGBD(bgr_image, depth_normalized, timestamp, vImuMeas);
                } else {
                    Tcw = slam_->TrackRGBD(bgr_image, depth_normalized, timestamp);
                }
                last_track_ms_ = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t0).count();
                trackingOk = (slam_->GetTrackingState() == ORB_SLAM3::Tracking::OK);
                vpHighQualityMapPoints = slam_->PopNewHighQualityMapPoints();
            } catch (const cv::Exception& e) {
                RCLCPP_ERROR(this->get_logger(), "[TrackRGBD] cv::Exception: %s", e.what());
                return;
            } catch (const std::exception& e) {
                RCLCPP_ERROR(this->get_logger(), "[TrackRGBD] exception: %s", e.what());
                return;
            }
        }

        if (grid_ && !depth_normalized.empty())
            grid_->addFrame(depth_normalized, Tcw, trackingOk, color_msg->header.stamp);
        if (gray_pub_ && !bgr_image.empty())
            publishGray(bgr_image, trackingOk, color_msg->header);

        if (!trackingOk && !trackingFailed) {
            RCLCPP_WARN(this->get_logger(), "Tracking failed");
            trackingFailed = true;
        }

        // Stage the frame for the offline dataset. Only frames tracked OK can
        // become keyframes; non-keyframe frames are pruned at shutdown, so the
        // final slam_00N folder holds only keyframe RGB/depth + poses.
        if (save_keyframes_ && trackingOk &&
            !bgr_image.empty() && !depth_raw16.empty()) {
            enqueueFrameSave(bgr_image, depth_raw16, timestamp);
        }

        // Create MapPointArray message
        orbslam3_msgs::msg::MapPointArray mappoints_msg;
        mappoints_msg.header.stamp = color_msg->header.stamp;
        mappoints_msg.header.frame_id = camera_frame_;
        mappoints_msg.agent_name = agent_name_;

        if (trackingOk) {
            trackingFailed = false;

            const Sophus::SE3f Twc = Tcw.inverse();
            const Eigen::Matrix3f Rwc = Twc.rotationMatrix();
            const Eigen::Vector3f twc = Twc.translation();

            // pose and path message
            tf2::Matrix3x3 tf_rot(
                Rwc(0, 0), Rwc(0, 1), Rwc(0, 2),
                Rwc(1, 0), Rwc(1, 1), Rwc(1, 2),
                Rwc(2, 0), Rwc(2, 1), Rwc(2, 2));

            // Convert from ORB-SLAM world frame (Z-forward, X-right, Y-down)
            // to ROS map frame (X-forward, Y-left, Z-up).
            // Axis mapping: x_ros = z_orb, y_ros = -x_orb, z_ros = -y_orb
            tf2::Matrix3x3 R_orb_to_ros(
                 0,  0,  1,
                -1,  0,  0,
                 0, -1,  0);
            tf2::Matrix3x3 R_map_cam = R_orb_to_ros * tf_rot;
            tf2::Quaternion q_map_cam;
            R_map_cam.getRotation(q_map_cam);

            const float tx =  twc(2);
            const float ty = -twc(0);
            const float tz = -twc(1);

            geometry_msgs::msg::PoseStamped pose_msg;
            pose_msg.header.stamp = color_msg->header.stamp;
            pose_msg.header.frame_id = map_frame_;
            pose_msg.pose.position.x = tx;
            pose_msg.pose.position.y = ty;
            pose_msg.pose.position.z = tz;
            pose_msg.pose.orientation.x = q_map_cam.x();
            pose_msg.pose.orientation.y = q_map_cam.y();
            pose_msg.pose.orientation.z = q_map_cam.z();
            pose_msg.pose.orientation.w = q_map_cam.w();

            if (path_pub_) {
                path_msg_.header.stamp = color_msg->header.stamp;
                path_msg_.poses.push_back(pose_msg);
            }
            pose_pub_->publish(pose_msg);

            geometry_msgs::msg::TransformStamped tf_stamped;
            tf_stamped.header.stamp = color_msg->header.stamp;
            tf_stamped.header.frame_id = map_frame_;
            tf_stamped.child_frame_id = camera_frame_;
            tf_stamped.transform.translation.x = tx;
            tf_stamped.transform.translation.y = ty;
            tf_stamped.transform.translation.z = tz;
            tf_stamped.transform.rotation.x = q_map_cam.x();
            tf_stamped.transform.rotation.y = q_map_cam.y();
            tf_stamped.transform.rotation.z = q_map_cam.z();
            tf_stamped.transform.rotation.w = q_map_cam.w();
            if (!nav_frames_)   // in nav_frames the camera hangs under base_footprint
                tf_broadcaster_->sendTransform(tf_stamped);

            // ---- Image plane point-cloud (commented out — user request) ----
            // Projects sampled image pixels to a fixed-depth plane in the camera
            // frame for RViz visualization. Re-enable by uncommenting the block
            // below AND the image_plane_pub_ publisher creation in the constructor.
            //
            // if (!bgr_image.empty() && image_plane_pub_->get_subscription_count() > 0) {
            //     constexpr int STEP = 8;
            //     constexpr float PLANE_DEPTH = 0.5f;
            //     const int rows = bgr_image.rows;
            //     const int cols = bgr_image.cols;
            //     sensor_msgs::msg::PointCloud2 plane_msg;
            //     plane_msg.header.stamp = color_msg->header.stamp;
            //     plane_msg.header.frame_id = "camera_color_optical_frame";
            //     plane_msg.height = 1;
            //     plane_msg.is_dense = true;
            //     sensor_msgs::PointCloud2Modifier mod(plane_msg);
            //     mod.setPointCloud2FieldsByString(2, "xyz", "rgb");
            //     mod.resize(((rows + STEP - 1) / STEP) * ((cols + STEP - 1) / STEP));
            //     sensor_msgs::PointCloud2Iterator<float> it_x(plane_msg, "x");
            //     sensor_msgs::PointCloud2Iterator<float> it_y(plane_msg, "y");
            //     sensor_msgs::PointCloud2Iterator<float> it_z(plane_msg, "z");
            //     sensor_msgs::PointCloud2Iterator<float> it_rgb(plane_msg, "rgb");
            //     size_t count = 0;
            //     for (int v = 0; v < rows; v += STEP) {
            //         for (int u = 0; u < cols; u += STEP) {
            //             *it_x = (u - cx_) / fx_ * PLANE_DEPTH;
            //             *it_y = (v - cy_) / fy_ * PLANE_DEPTH;
            //             *it_z = PLANE_DEPTH;
            //             const cv::Vec3b& px = bgr_image.at<cv::Vec3b>(v, u);
            //             uint32_t rgb = ((uint32_t)px[2] << 16) |
            //                            ((uint32_t)px[1] << 8)  | (uint32_t)px[0];
            //             std::memcpy(&(*it_rgb), &rgb, sizeof(float));
            //             ++it_x; ++it_y; ++it_z; ++it_rgb;
            //             ++count;
            //         }
            //     }
            //     plane_msg.width = static_cast<uint32_t>(count);
            //     mod.resize(count);
            //     image_plane_pub_->publish(plane_msg);
            // }

            // Batched inter-agent sharing: publish this frame's high-quality
            // points as ONE MapPointArray instead of one message per point.
            // Each landmark record is only ~200 B, so per-message ROS/DDS
            // overhead (headers + reliable-QoS acknowledgements) otherwise
            // dominates the payload and congests the shared link; batching
            // amortizes that overhead across the whole update.
            if (publish_mappoints && !vpHighQualityMapPoints.empty()) {
                mappoints_msg.points.reserve(vpHighQualityMapPoints.size());
                for (auto* pMP : vpHighQualityMapPoints) {
                    if (!pMP) continue;
                    // Do NOT skip bad points here: Map::EraseMapPoint /
                    // RemoveHighQaulityMapPoints deliberately re-queues a point
                    // that already went bad so it is popped again with
                    // is_bad=true -- that is how peers learn to purge it
                    // (see MultiAgentManager::ImportHighQualityMapPoints). Dropping it
                    // here silently breaks bad-point propagation.
                    mappoints_msg.points.push_back(toMsg(pMP));
                    pMP->SentToOther(true);
                }
                if (!mappoints_msg.points.empty()) {
                    mappoint_pub_->publish(mappoints_msg);
                    countSent("mappoints", mappoints_msg);
                    publishedCount_ += mappoints_msg.points.size();
                }
            }

            // Legacy per-point path (kept for a mixed fleet; off by default).
            if (publish_single_mappoint && !vpHighQualityMapPoints.empty()) {
                for (auto* pMP : vpHighQualityMapPoints) {
                    if (!pMP) continue;
                    { auto smsg = toMsg(pMP); single_mappoint_pub_->publish(smsg); countSent("single_mappoint", smsg); }
                    publishedCount_++;
                    pMP->SentToOther(true);
                }
            }

        }

        // Publish the path
        if (path_pub_) path_pub_->publish(path_msg_);

        // Publish SLAM-internal metrics for the scheduler.
        // Indices: 0=track_ms, 1=tracking_state, 2=map_points,
        //          3=hq_map_points, 4=import_queue_depth,
        //          5=published_total, 6=imported_total,
        //          7=frame_lag_ms (wall clock now - image stamp),
        //          8=lm_queue (keyframes waiting for LocalMapping),
        //          9=ma_cycle_ms (how long the multi-agent manager's last cycle worked),
        //          10=dist_since_correction_m (camera path since the map was last
        //             corrected: loop closure / merge / global BA, or a new
        //             inter-agent link), 11=corrections (main map's big-change count),
        //          12=inter_links (fused inter-agent measurements, all peers),
        //          13=aligned_peers. Indices 0-6 never move.
        {
            if (trackingOk) {
                const Eigen::Vector3f c = Tcw.inverse().translation();
                if (have_center_) dist_since_corr_ += (c - last_center_).norm();
                last_center_ = c;
                have_center_ = true;
            }
            int big_change = 0, links = 0, peers = 0;
            if (slam_ && slam_->GetMainMap()) big_change = slam_->GetMainMap()->GetLastBigChangeIdx();
            if (slam_ && slam_->mpMA)
                for (const auto& pr : slam_->mpMA->AlignedPeers()) { links += pr.second; ++peers; }
            if (big_change != last_big_change_ || links > last_links_) dist_since_corr_ = 0.0;
            last_big_change_ = big_change;
            last_links_ = links;

            std_msgs::msg::Float64MultiArray m;
            std_msgs::msg::MultiArrayDimension dim;
            dim.label  = "track_ms,tracking_state,map_points,hq_map_points,"
                         "import_queue_depth,published_total,imported_total,"
                         "frame_lag_ms,lm_queue,ma_cycle_ms,dist_since_correction_m,"
                         "corrections,inter_links,aligned_peers";
            dim.size   = 14;
            dim.stride = 14;
            m.layout.dim.push_back(dim);

            int tracking_state = slam_ ? static_cast<int>(slam_->GetTrackingState()) : -1;
            size_t n_mp = 0, n_hq = 0;
            if (slam_) {
                auto* pMap = slam_->GetMainMap();
                if (pMap) {
                    n_mp = pMap->GetAllMapPoints().size();
                    n_hq = static_cast<size_t>(pMap->GetSizeHighQualityMapPoints());
                }
            }
            size_t q_depth = 0;
            { std::lock_guard<std::mutex> lk(import_queue_mtx_); q_depth = import_queue_.size(); }

            m.data = {
                last_track_ms_,
                static_cast<double>(tracking_state),
                static_cast<double>(n_mp),
                static_cast<double>(n_hq),
                static_cast<double>(q_depth),
                static_cast<double>(publishedCount_.load()),
                static_cast<double>(importedCount_.load()),
                (this->now().seconds() - timestamp) * 1000.0,
                static_cast<double>(slam_ && slam_->mpMA ? slam_->mpMA->LocalMappingQueue() : -1),
                slam_ && slam_->mpMA ? slam_->mpMA->LastCycleMs() : 0.0,
                dist_since_corr_,
                static_cast<double>(big_change),
                static_cast<double>(links),
                static_cast<double>(peers),
            };
            slam_metrics_pub_->publish(m);

            // Evaluation only: the same numbers, one row per frame, plus the
            // LocalMapping backlog, so busy periods can be lined up with what
            // the multi-agent manager was doing (its cycle.csv).
            if (slam_ && slam_->mpMA && !slam_->mpMA->EvalDir().empty()) {
                if (!frames_out_.is_open()) {
                    frames_out_.open(slam_->mpMA->EvalDir() + "/frames.csv", std::ios::trunc);
                    frames_out_ << "wall,stamp,track_ms,tracking_state,map_points,lm_queue\n";
                }
                const double wall = std::chrono::duration<double>(
                    std::chrono::system_clock::now().time_since_epoch()).count();
                frames_out_ << std::fixed << std::setprecision(3) << wall << ','
                            << std::setprecision(6) << timestamp << ','
                            << std::setprecision(2) << last_track_ms_ << ','
                            << tracking_state << ',' << n_mp << ','
                            << slam_->mpMA->LocalMappingQueue() << '\n';
                // Flush about once a second, so a crash (the runs this log is
                // for) loses at most the last second.
                if (++frames_since_flush_ >= 30) { frames_out_.flush(); frames_since_flush_ = 0; }
            }
        }
    }

    orbslam3_msgs::msg::MapPoint toMsg(ORB_SLAM3::MapPoint* pMP) {
        orbslam3_msgs::msg::MapPoint m;
        // ID
        m.agent_name = agent_name_;
        m.id = static_cast<uint64_t>(pMP->mnId);

        // position (main-map frame — the agent's stable shared frame)
        const Eigen::Vector3f X = pMP->GetWorldPos();
        m.position.x = static_cast<double>(X(0));
        m.position.y = static_cast<double>(X(1));
        m.position.z = static_cast<double>(X(2));

        // normal and distance invariance range
        const Eigen::Vector3f n = pMP->GetNormal();
        m.normal.x = static_cast<double>(n(0));
        m.normal.y = static_cast<double>(n(1));
        m.normal.z = static_cast<double>(n(2));
        m.min_distance = pMP->GetMinDistanceInvariance();
        m.max_distance = pMP->GetMaxDistanceInvariance();

        // orb descriptors (1x32 CV_8U)
        const cv::Mat d = pMP->GetDescriptor();
        if (d.cols != 32 || d.type() != CV_8U) {
            RCLCPP_ERROR(this->get_logger(), "Invalid descriptor size or type");
        } else {
            std::memcpy(m.descriptor.data(), d.ptr<uint8_t>(), 32);
        }
        m.is_bad = pMP->isBad();
        m.is_high_quality = pMP->mbHighQaulity;
        m.stamp = this->get_clock()->now();

        const std::map<ORB_SLAM3::KeyFrame*, std::tuple<int,int>> obs = pMP->GetObservations();
        m.keyframe_ids.reserve(obs.size());
        for (auto it = obs.begin(); it != obs.end(); ++it)
        {
            ORB_SLAM3::KeyFrame* pKF = it->first;
            if (!pKF || pKF->isBad()) continue;
            m.keyframe_ids.push_back(static_cast<uint64_t>(pKF->mnId));
        }

        return m;
    }

    void publishMergedMap() {
        if (!slam_ || !slam_->mpMA) return;

        std::vector<cv::Point3f> pts = slam_->mpMA->ExportMergedMap();
        if (pts.empty()) return;

        sensor_msgs::msg::PointCloud2 cloud_msg;
        cloud_msg.header.stamp = this->get_clock()->now();
        cloud_msg.header.frame_id = map_frame_;
        cloud_msg.height = 1;
        cloud_msg.is_dense = false;

        sensor_msgs::PointCloud2Modifier modifier(cloud_msg);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(pts.size());

        sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg, "z");

        for (const auto& p : pts) {
            *iter_x =  p.z; *iter_y = -p.x; *iter_z = -p.y;
            ++iter_x; ++iter_y; ++iter_z;
        }

        cloud_msg.width = static_cast<uint32_t>(pts.size());
        merged_map_pub_->publish(cloud_msg);

        // Publish inter-agent transforms (T_me_from_other) converted to ROS frame.
        // ORB-SLAM uses (x-right, y-down, z-forward); ROS uses (x-forward, y-left, z-up).
        // Coordinate change matrix C maps ORB→ROS:
        //   x_ros =  z_orb,  y_ros = -x_orb,  z_ros = -y_orb
        // R_ros = C * R_orb * C^T,  t_ros = C * t_orb
        {
            std_msgs::msg::String lm;
            for (const auto& pr : slam_->mpMA->AlignedPeers())
                lm.data += (lm.data.empty() ? "" : " ") + pr.first + ":" + std::to_string(pr.second);
            ma_links_pub_->publish(lm);
        }
        auto tfs = slam_->mpMA->GetCurrentTransforms();
        auto now = this->get_clock()->now();
        for (const auto& [other_name, R_orb, t_orb] : tfs) {
            // C * R_orb * C^T
            // C = [[0,0,1],[-1,0,0],[0,-1,0]]
            // C^T = [[0,-1,0],[0,0,-1],[1,0,0]]
            cv::Matx33d R_ros;
            for (int i = 0; i < 3; ++i) {
                // C * row of R_orb: map column j through C^T
                // R_ros(i,j) = sum_k sum_l C(i,k)*R_orb(k,l)*C^T(l,j)
                // Shortcut using C structure:
                // row0_C = [0,0,1], row1_C = [-1,0,0], row2_C = [0,-1,0]
                // col0_CT = [0,-1,0], col1_CT = [0,0,-1], col2_CT = [1,0,0]
            }
            // Direct computation:
            // R_ros = C * R * C^T where C maps (x,y,z)→(z,-x,-y)
            R_ros(0,0) =  R_orb(2,2);  R_ros(0,1) = -R_orb(2,0);  R_ros(0,2) = -R_orb(2,1);
            R_ros(1,0) = -R_orb(0,2);  R_ros(1,1) =  R_orb(0,0);  R_ros(1,2) =  R_orb(0,1);
            R_ros(2,0) = -R_orb(1,2);  R_ros(2,1) =  R_orb(1,0);  R_ros(2,2) =  R_orb(1,1);

            // t_ros = C * t_orb
            double tx =  t_orb[2];
            double ty = -t_orb[0];
            double tz = -t_orb[1];

            // Convert rotation to quaternion via tf2
            tf2::Matrix3x3 m(
                R_ros(0,0), R_ros(0,1), R_ros(0,2),
                R_ros(1,0), R_ros(1,1), R_ros(1,2),
                R_ros(2,0), R_ros(2,1), R_ros(2,2));
            tf2::Quaternion q;
            m.getRotation(q);

            geometry_msgs::msg::TransformStamped tf_msg;
            tf_msg.header.stamp = now;
            tf_msg.header.frame_id = agent_name_;
            tf_msg.child_frame_id = other_name;
            tf_msg.transform.translation.x = tx;
            tf_msg.transform.translation.y = ty;
            tf_msg.transform.translation.z = tz;
            tf_msg.transform.rotation.x = q.x();
            tf_msg.transform.rotation.y = q.y();
            tf_msg.transform.rotation.z = q.z();
            tf_msg.transform.rotation.w = q.w();
            merge_tf_pub_->publish(tf_msg);
        }

        // Publish pending KF BoWs when using "new" method
        if (slam_->mpMA->GetMAMethod() == "new") {
            auto pendingBows = slam_->mpMA->GetPendingBoWs();
            for (const auto& entry : pendingBows) {
                orbslam3_msgs::msg::KeyFrameBoW msg;
                msg.keyframe_id = entry.kf_id;
                msg.agent_name = agent_name_;
                msg.stamp = now;

                msg.bow_min_score = entry.min_score;
                // Where it sits in our map, for a peer copying our map.
                msg.in_main_map = entry.in_main_map;
                msg.has_pose    = entry.has_pose && !entry.Tcw.empty();
                if (msg.has_pose) {
                    const cv::Mat& T = entry.Tcw;
                    Eigen::Matrix3f R;
                    for (int r = 0; r < 3; ++r)
                        for (int c = 0; c < 3; ++c) R(r, c) = T.at<float>(r, c);
                    Eigen::Quaternionf q(R);
                    q.normalize();
                    msg.pose = {T.at<float>(0, 3), T.at<float>(1, 3), T.at<float>(2, 3),
                                q.x(), q.y(), q.z(), q.w()};
                }
                msg.has_parent = entry.has_parent;
                msg.parent_id  = entry.parent_id;
                msg.neighbour_ids.assign(entry.neighbours.begin(), entry.neighbours.end());
                msg.word_ids.reserve(entry.bow.size());
                msg.word_values.reserve(entry.bow.size());
                for (const auto& [wordId, wordVal] : entry.bow) {
                    msg.word_ids.push_back(static_cast<uint32_t>(wordId));
                    msg.word_values.push_back(wordVal);
                }
                kf_bow_pub_->publish(msg);
                countSent("kf_bow", msg);
            }

            // Publish whatever the MA thread queued this cycle (calibration
            // pulls and full-KF pulls share one message type).
            for (const auto& r : slam_->mpMA->GetPendingRequests()) {
                orbslam3_msgs::msg::AgentRequest req;
                req.request_type =
                    (r.type == ORB_SLAM3::MultiAgentManager::PendingRequest::Calibration)
                        ? orbslam3_msgs::msg::AgentRequest::CALIBRATION
                        : orbslam3_msgs::msg::AgentRequest::KEYFRAME;
                req.requester_agent = agent_name_;
                req.target_agent    = r.target_agent;
                req.keyframe_id     = r.kf_id;
                req.stamp           = now;
                agent_req_pub_->publish(req);
                countSent("agent_request", req);
            }

            // Owner side: what moved among the keyframes and landmarks we
            // have handed out.
            ORB_SLAM3::MultiAgentManager::OwnerUpdate ou;
            if (slam_->mpMA->GetOwnerUpdate(ou)) {
                orbslam3_msgs::msg::OwnerUpdate m;
                m.source_agent = agent_name_;
                m.stamp = now;
                m.keyframe_id.reserve(ou.kfIds.size());
                m.keyframe_pose.reserve(ou.kfIds.size() * 7);
                for (size_t i = 0; i < ou.kfIds.size() && i < ou.kfTcw.size(); ++i) {
                    const cv::Mat& T = ou.kfTcw[i];
                    Eigen::Matrix3f R;
                    for (int r = 0; r < 3; ++r)
                        for (int c = 0; c < 3; ++c) R(r, c) = T.at<float>(r, c);
                    Eigen::Quaternionf q(R);
                    q.normalize();
                    m.keyframe_id.push_back(ou.kfIds[i]);
                    m.keyframe_pose.insert(m.keyframe_pose.end(),
                        {T.at<float>(0, 3), T.at<float>(1, 3), T.at<float>(2, 3),
                         q.x(), q.y(), q.z(), q.w()});
                }
                for (const auto& u : ou.landmarks) {
                    m.landmark_id.push_back(static_cast<uint64_t>(u.mpId));
                    m.landmark_anchor_kf.push_back(u.kfId);
                    m.landmark_xc.insert(m.landmark_xc.end(), {u.Xc.x, u.Xc.y, u.Xc.z});
                }
                for (long long id : ou.removed)
                    m.removed_landmark_id.push_back(static_cast<uint64_t>(id));
                owner_update_pub_->publish(m);
                countSent("owner_update", m);
                RCLCPP_DEBUG(this->get_logger(),
                    "[own] broadcast %zu keyframe pose(s), %zu landmark update(s), "
                    "%zu removal(s)", m.keyframe_id.size(), m.landmark_id.size(),
                    m.removed_landmark_id.size());
            }

            // Copy side: our sightings of each owner's landmarks.
            for (const auto& b : slam_->mpMA->GetPendingBackObservations()) {
                orbslam3_msgs::msg::BackObservations m;
                m.observer_agent = agent_name_;
                m.owner_agent    = b.owner;
                m.stamp          = now;
                m.owner_landmark_id.reserve(b.obs.size());
                m.observer_keyframe_id.reserve(b.obs.size());
                m.keypoint_index.reserve(b.obs.size());
                for (const auto& o : b.obs) {
                    m.owner_landmark_id.push_back(static_cast<uint64_t>(o.ownerMpId));
                    m.observer_keyframe_id.push_back(o.observerKfId);
                    m.keypoint_index.push_back(static_cast<uint32_t>(o.kpIndex));
                }
                back_obs_pub_->publish(m);
                countSent("back_observations", m);
            }
        }
    }

    // Build a received map point and stage it for the background import
    // worker, flushing a batch once enough have accumulated for this agent.
    void stageImportedPoint(const orbslam3_msgs::msg::MapPoint& msg)
    {
        cv::Mat pos = (cv::Mat_<float>(3,1) <<
            msg.position.x, msg.position.y, msg.position.z);
        cv::Mat n = (cv::Mat_<float>(3,1) <<
            msg.normal.x, msg.normal.y, msg.normal.z);
        cv::Mat desc(1, 32, CV_8U);
        std::memcpy(desc.ptr<uint8_t>(), msg.descriptor.data(), 32);
        std::vector<int> keyframe_ids(msg.keyframe_ids.begin(), msg.keyframe_ids.end());

        auto* pMP = new ORB_SLAM3::MapPoint(
            msg.id, pos, n, desc,
            msg.min_distance, msg.max_distance, msg.is_bad, keyframe_ids);
        pMP->mbHighQaulity = msg.is_high_quality;

        auto &agentVec = mImportedPointsByAgent[msg.agent_name];
        agentVec.push_back(pMP);
        if (agentVec.size() >= kBatchSize)
            flushImportedBatch(msg.agent_name);
    }

    void flushImportedBatch(const std::string& agent_name)
    {
        auto &agentVec = mImportedPointsByAgent[agent_name];
        if (agentVec.empty()) return;
        {
            std::lock_guard<std::mutex> lk(import_queue_mtx_);
            import_queue_.push({agent_name, std::move(agentVec)});
        }
        import_queue_cv_.notify_one();
    }

    // Legacy per-point receive path (mixed fleet / backward compatibility).
    void importMapPointCallback(const orbslam3_msgs::msg::MapPoint::SharedPtr msg)
    {
        if (msg->agent_name == agent_name_) return;  // ignore our own echo
        receivedCount_++;
        stageImportedPoint(*msg);
    }

    // Batched receive path: one MapPointArray carries many landmarks.
    void importMapPointArrayCallback(const orbslam3_msgs::msg::MapPointArray::SharedPtr msg)
    {
        if (msg->agent_name == agent_name_) return;  // ignore our own echo
        for (const auto& pt : msg->points) {
            receivedCount_++;
            stageImportedPoint(pt);
        }
        // An array is already a batch; flush the remainder so its points do
        // not wait behind the per-agent accumulation threshold.
        flushImportedBatch(msg->agent_name);
    }

    void importKeyFrameBoWCallback(const orbslam3_msgs::msg::KeyFrameBoW::SharedPtr msg)
    {
        if (msg->agent_name == agent_name_) return;  // ignore our own echo
        DBoW2::BowVector bow;
        for (size_t i = 0; i < msg->word_ids.size() && i < msg->word_values.size(); ++i) {
            bow.addWeight(msg->word_ids[i], msg->word_values[i]);
        }
        if (slam_ && slam_->mpMA) {
            slam_->mpMA->ImportKeyFrameBoW(msg->agent_name, msg->keyframe_id, bow,
                                           msg->bow_min_score);
            cv::Mat T;
            if (msg->has_pose) {
                const auto& v = msg->pose;
                Eigen::Quaternionf q(v[6], v[3], v[4], v[5]);
                q.normalize();
                const Eigen::Matrix3f R = q.toRotationMatrix();
                T = cv::Mat::eye(4, 4, CV_32F);
                for (int r = 0; r < 3; ++r) {
                    for (int c = 0; c < 3; ++c) T.at<float>(r, c) = R(r, c);
                    T.at<float>(r, 3) = v[r];
                }
            }
            slam_->mpMA->ImportKeyFrameGraph(
                msg->agent_name, msg->keyframe_id, msg->in_main_map, msg->has_pose, T,
                msg->has_parent, msg->parent_id,
                std::vector<long unsigned int>(msg->neighbour_ids.begin(),
                                               msg->neighbour_ids.end()));
        }
    }

    // A peer asked us for something. One entry point for every request type;
    // the same code runs on every agent, so the protocol is symmetric.
    void agentRequestCallback(const orbslam3_msgs::msg::AgentRequest::SharedPtr msg)
    {
        if (msg->target_agent != agent_name_) return;   // not for us
        if (!slam_ || !slam_->mpMA) return;

        if (msg->request_type == orbslam3_msgs::msg::AgentRequest::CALIBRATION) {
            ORB_SLAM3::MultiAgentManager::AgentCalib c;
            if (!slam_->mpMA->GetOwnCalib(c)) return;   // no keyframes yet

            orbslam3_msgs::msg::CameraCalib out;
            out.source_agent   = agent_name_;
            out.model_type     = static_cast<uint8_t>(c.model_type);
            out.intrinsics     = c.intrinsics;
            out.bf             = c.bf;
            out.th_depth       = c.th_depth;
            out.width          = c.width;
            out.height         = c.height;
            out.n_scale_levels = c.n_scale_levels;
            out.scale_factor   = c.scale_factor;
            out.stamp          = this->now();
            calib_pub_->publish(out);
                countSent("camera_calib", out);
            RCLCPP_INFO(this->get_logger(),
                "[kf-share] sent calibration to %s", msg->requester_agent.c_str());
            return;
        }

        if (msg->request_type == orbslam3_msgs::msg::AgentRequest::KEYFRAME) {
            ORB_SLAM3::MultiAgentManager::ForeignKeyFrame kf;
            if (!slam_->mpMA->GetOwnKeyFrameFeatures(msg->keyframe_id, kf)) {
                // Our map cleanup culled it after we advertised it. Say so,
                // or the requester keeps asking for it forever.
                orbslam3_msgs::msg::KeyFrameData gone;
                gone.source_agent    = agent_name_;
                gone.requester_agent = msg->requester_agent;
                gone.keyframe_id     = msg->keyframe_id;
                gone.gone            = true;
                gone.num_keypoints   = 0;
                gone.stamp           = this->now();
                kf_data_pub_->publish(gone);
                countSent("kf_data_gone", gone);
                RCLCPP_DEBUG(this->get_logger(),
                    "[kf-share] KF %lu requested by %s no longer exists; told it so",
                    (unsigned long)msg->keyframe_id, msg->requester_agent.c_str());
                return;
            }

            const size_t N = kf.u.size();
            orbslam3_msgs::msg::KeyFrameData out;
            out.source_agent    = agent_name_;
            out.requester_agent = msg->requester_agent;
            out.keyframe_id     = msg->keyframe_id;
            out.num_keypoints   = static_cast<uint32_t>(N);
            out.kp_u            = kf.u;
            out.kp_v            = kf.v;
            out.kp_octave       = kf.octave;
            out.kp_depth        = kf.depth;
            out.descriptors.resize(N * 32);
            for (size_t i = 0; i < N; ++i)
                std::memcpy(&out.descriptors[i * 32],
                            kf.descriptors.ptr<uint8_t>((int)i), 32);

            // Our own landmarks for this keyframe: the sender's map points,
            // each with its observation count and its position in this
            // keyframe's camera frame. The receiver uses these instead of the
            // raw depth readings, so it inherits geometry we already
            // bundle-adjusted and probation we already ran.
            const size_t M = kf.mpKpIndex.size();
            out.num_landmarks = static_cast<uint32_t>(M);
            out.mp_kp_index.resize(M);
            out.mp_id.resize(M);
            out.mp_num_obs.resize(M);
            out.mp_cam_x.resize(M);
            out.mp_cam_y.resize(M);
            out.mp_cam_z.resize(M);
            for (size_t i = 0; i < M; ++i) {
                out.mp_kp_index[i] = static_cast<uint32_t>(kf.mpKpIndex[i]);
                out.mp_id[i]       = static_cast<uint64_t>(kf.mpId[i]);
                out.mp_num_obs[i]  = static_cast<uint16_t>(
                                        std::min(kf.mpNumObs[i], 65535));
                out.mp_cam_x[i]    = kf.mpCam[i].x;
                out.mp_cam_y[i]    = kf.mpCam[i].y;
                out.mp_cam_z[i]    = kf.mpCam[i].z;
            }

            // Our own pose for this keyframe, so the receiver can later check
            // whether several inter-agent matches agree with each other.
            out.has_pose = kf.has_pose;
            if (kf.has_pose) {
                Eigen::Matrix3f R;
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c)
                        R(r,c) = kf.foreignTcw.at<float>(r,c);
                Eigen::Quaternionf q(R); q.normalize();
                out.pose.translation.x = kf.foreignTcw.at<float>(0,3);
                out.pose.translation.y = kf.foreignTcw.at<float>(1,3);
                out.pose.translation.z = kf.foreignTcw.at<float>(2,3);
                out.pose.rotation.x = q.x();
                out.pose.rotation.y = q.y();
                out.pose.rotation.z = q.z();
                out.pose.rotation.w = q.w();
            }
            out.stamp = this->now();
            kf_data_pub_->publish(out);
                countSent("kf_data", out);
            RCLCPP_DEBUG(this->get_logger(),
                "[kf-share] sent KF %lu (%zu keypoints, %zu landmarks) to %s",
                (unsigned long)msg->keyframe_id, N, M,
                msg->requester_agent.c_str());
        }
    }

    // An owner told us what moved among the keyframes and landmarks we copied.
    void ownerUpdateCallback(const orbslam3_msgs::msg::OwnerUpdate::SharedPtr msg)
    {
        if (msg->source_agent == agent_name_) return;    // our own echo
        if (!slam_ || !slam_->mpMA) return;
        const size_t K = msg->keyframe_id.size();
        const size_t L = msg->landmark_id.size();
        if (msg->keyframe_pose.size() != K * 7 ||
            msg->landmark_anchor_kf.size() != L || msg->landmark_xc.size() != L * 3) {
            RCLCPP_WARN(this->get_logger(),
                "[own] malformed owner update from %s; dropping",
                msg->source_agent.c_str());
            return;
        }
        ORB_SLAM3::MultiAgentManager::OwnerUpdate u;
        u.kfIds.reserve(K);
        u.kfTcw.reserve(K);
        for (size_t i = 0; i < K; ++i) {
            const float* v = &msg->keyframe_pose[i * 7];
            Eigen::Quaternionf q(v[6], v[3], v[4], v[5]);
            q.normalize();
            const Eigen::Matrix3f R = q.toRotationMatrix();
            cv::Mat T = cv::Mat::eye(4, 4, CV_32F);
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) T.at<float>(r, c) = R(r, c);
                T.at<float>(r, 3) = v[r];
            }
            u.kfIds.push_back(msg->keyframe_id[i]);
            u.kfTcw.push_back(T);
        }
        u.landmarks.reserve(L);
        for (size_t i = 0; i < L; ++i) {
            ORB_SLAM3::MultiAgentManager::LandmarkUpdate lu;
            lu.mpId = static_cast<long long>(msg->landmark_id[i]);
            lu.kfId = msg->landmark_anchor_kf[i];
            lu.Xc   = cv::Point3f(msg->landmark_xc[i * 3], msg->landmark_xc[i * 3 + 1],
                                  msg->landmark_xc[i * 3 + 2]);
            u.landmarks.push_back(lu);
        }
        for (uint64_t id : msg->removed_landmark_id)
            u.removed.push_back(static_cast<long long>(id));
        slam_->mpMA->ImportOwnerUpdate(msg->source_agent, u);
    }

    // A peer saw some of OUR landmarks; its sightings go into our BA.
    void backObservationsCallback(const orbslam3_msgs::msg::BackObservations::SharedPtr msg)
    {
        if (msg->owner_agent != agent_name_) return;     // not addressed to us
        if (msg->observer_agent == agent_name_) return;
        if (!slam_ || !slam_->mpMA) return;
        const size_t n = msg->owner_landmark_id.size();
        if (msg->observer_keyframe_id.size() != n || msg->keypoint_index.size() != n) {
            RCLCPP_WARN(this->get_logger(),
                "[own] malformed back-observations from %s; dropping",
                msg->observer_agent.c_str());
            return;
        }
        std::vector<ORB_SLAM3::MultiAgentManager::BackObservation> obs(n);
        for (size_t i = 0; i < n; ++i) {
            obs[i].ownerMpId    = static_cast<long long>(msg->owner_landmark_id[i]);
            obs[i].observerKfId = msg->observer_keyframe_id[i];
            obs[i].kpIndex      = static_cast<int>(msg->keypoint_index[i]);
        }
        slam_->mpMA->ImportBackObservations(msg->observer_agent, obs);
        RCLCPP_DEBUG(this->get_logger(),
            "[own] received %zu sighting(s) of our landmarks from %s",
            n, msg->observer_agent.c_str());
    }

    // Calibration is broadcast, not addressed: every agent caches every peer's
    // config, so one agent's request also serves the others.
    void cameraCalibCallback(const orbslam3_msgs::msg::CameraCalib::SharedPtr msg)
    {
        if (msg->source_agent == agent_name_) return;   // our own echo
        if (!slam_ || !slam_->mpMA) return;

        ORB_SLAM3::MultiAgentManager::AgentCalib c;
        c.model_type     = static_cast<int>(msg->model_type);
        c.intrinsics     = msg->intrinsics;
        c.bf             = msg->bf;
        c.th_depth       = msg->th_depth;
        c.width          = msg->width;
        c.height         = msg->height;
        c.n_scale_levels = msg->n_scale_levels;
        c.scale_factor   = msg->scale_factor;
        c.valid          = !c.intrinsics.empty();
        slam_->mpMA->ImportAgentCalib(msg->source_agent, c);
        RCLCPP_INFO(this->get_logger(),
            "[kf-share] cached calibration of %s (model=%d, %zu params)",
            msg->source_agent.c_str(), c.model_type, c.intrinsics.size());
    }

    // A peer replied with a full keyframe. If it's addressed to us, stage it
    // for tracking against our own map.
    void keyFrameDataCallback(const orbslam3_msgs::msg::KeyFrameData::SharedPtr msg)
    {
        if (msg->requester_agent != agent_name_) return;  // not our reply
        if (msg->source_agent == agent_name_) return;     // ignore our own echo
        if (!slam_ || !slam_->mpMA) return;

        if (msg->gone) {                                   // culled by its owner
            slam_->mpMA->ForgetForeignKeyFrame(msg->source_agent, msg->keyframe_id);
            RCLCPP_DEBUG(this->get_logger(),
                "[kf-share] %s no longer has KF %lu; forgetting it",
                msg->source_agent.c_str(), (unsigned long)msg->keyframe_id);
            return;
        }

        const size_t N = msg->num_keypoints;
        if (N == 0 || msg->kp_u.size() != N || msg->kp_v.size() != N ||
            msg->kp_octave.size() != N || msg->kp_depth.size() != N ||
            msg->descriptors.size() != N * 32) {
            RCLCPP_WARN(this->get_logger(),
                "[kf-share] malformed KF %lu from %s (N=%zu); dropping",
                (unsigned long)msg->keyframe_id, msg->source_agent.c_str(), N);
            return;
        }

        ORB_SLAM3::MultiAgentManager::ForeignKeyFrame kf;
        kf.source_agent = msg->source_agent;
        kf.kf_id        = msg->keyframe_id;
        kf.u            = msg->kp_u;
        kf.v            = msg->kp_v;
        kf.depth        = msg->kp_depth;
        kf.octave       = msg->kp_octave;
        kf.descriptors  = cv::Mat((int)N, 32, CV_8U);
        std::memcpy(kf.descriptors.data, msg->descriptors.data(), N * 32);

        // The sender's own landmarks. Malformed or mismatched arrays are simply
        // dropped: a keyframe with no landmark list still fuses, it just
        // contributes no new points, which is safer than trusting ragged data.
        const size_t M = msg->num_landmarks;
        if (M > 0 && msg->mp_kp_index.size() == M && msg->mp_id.size() == M &&
            msg->mp_num_obs.size() == M && msg->mp_cam_x.size() == M &&
            msg->mp_cam_y.size() == M && msg->mp_cam_z.size() == M) {
            kf.mpKpIndex.reserve(M);
            kf.mpId.reserve(M);
            kf.mpNumObs.reserve(M);
            kf.mpCam.reserve(M);
            for (size_t i = 0; i < M; ++i) {
                if (msg->mp_kp_index[i] >= N) continue;   // out of range; skip
                kf.mpKpIndex.push_back(static_cast<int>(msg->mp_kp_index[i]));
                kf.mpId.push_back(static_cast<long long>(msg->mp_id[i]));
                kf.mpNumObs.push_back(static_cast<int>(msg->mp_num_obs[i]));
                kf.mpCam.emplace_back(msg->mp_cam_x[i], msg->mp_cam_y[i],
                                      msg->mp_cam_z[i]);
            }
        } else if (M > 0) {
            RCLCPP_WARN(this->get_logger(),
                "[kf-share] KF %lu from %s has a ragged landmark list (M=%zu); "
                "ignoring its landmarks",
                (unsigned long)msg->keyframe_id, msg->source_agent.c_str(), M);
        }

        kf.has_pose = msg->has_pose;
        if (msg->has_pose) {
            Eigen::Quaternionf q(msg->pose.rotation.w, msg->pose.rotation.x,
                                 msg->pose.rotation.y, msg->pose.rotation.z);
            q.normalize();
            const Eigen::Matrix3f R = q.toRotationMatrix();
            kf.foreignTcw = cv::Mat::eye(4, 4, CV_32F);
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    kf.foreignTcw.at<float>(r,c) = R(r,c);
            kf.foreignTcw.at<float>(0,3) = msg->pose.translation.x;
            kf.foreignTcw.at<float>(1,3) = msg->pose.translation.y;
            kf.foreignTcw.at<float>(2,3) = msg->pose.translation.z;
        }

        slam_->mpMA->ImportForeignKeyFrame(kf);
        RCLCPP_DEBUG(this->get_logger(),
            "[kf-share] received KF %lu (%zu keypoints, %zu landmarks) from %s",
            (unsigned long)msg->keyframe_id, N, kf.mpKpIndex.size(),
            msg->source_agent.c_str());
    }

    void importWorkerLoop() {
        while (true) {
            ImportBatch batch;
            {
                std::unique_lock<std::mutex> lk(import_queue_mtx_);
                import_queue_cv_.wait(lk, [this] {
                    return import_worker_stop_.load() || !import_queue_.empty();
                });
                if (import_worker_stop_.load() && import_queue_.empty()) break;
                batch = std::move(import_queue_.front());
                import_queue_.pop();
            }
            if (slam_ && slam_->mpMA) {
                try {
                    slam_->mpMA->ImportHighQualityMapPoints(batch.agent_name, batch.points);
                    importedCount_ += batch.points.size();
                } catch (const cv::Exception& e) {
                    std::cerr << "[importWorker] cv::Exception in ImportHighQualityMapPoints: "
                              << e.what() << "\n";
                } catch (const std::exception& e) {
                    std::cerr << "[importWorker] exception: " << e.what() << "\n";
                }
            }
        }
    }

    // ================= Offline neural-SDF dataset saving =================
    // Produces a dataset directory in the exact layout consumed by
    // neural-sdf-lab/rgbd_pipeline (rgbd_dataset.py): metadata.json,
    // timestamps.csv, rgb/NNNNNN.png (RGB8), depth/NNNNNN.png (raw Z16, mm),
    // and poses.json (camera_to_world, meters). Only ORB-SLAM3 keyframes,
    // with globally-optimized poses, survive in the final folder.

    struct SavedFrame {
        int frame_id;
        double timestamp;
        std::string host_utc;
        std::string rgb_rel;
        std::string depth_rel;
    };

    struct PoseRecord {
        int frame_id;
        double timestamp;
        std::array<double, 16> matrix;  // row-major camera_to_world
    };

    struct SaveJob {
        std::string rgb_path;
        std::string depth_path;
        cv::Mat rgb_bgr;
        cv::Mat depth16;
    };

    static std::string utcNow() {
        auto now = std::chrono::system_clock::now();
        std::time_t t = std::chrono::system_clock::to_time_t(now);
        std::tm tm_utc{};
        gmtime_r(&t, &tm_utc);
        char buf[32];
        std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S+00:00", &tm_utc);
        return std::string(buf);
    }

    // Pick the next unused slam_00N directory under the result root.
    void setupKeyframeDataset() {
        namespace fs = std::filesystem;
        std::string root = result_dir_param_;
        if (root.empty()) {
            const char* home = std::getenv("HOME");
            root = std::string(home ? home : ".") + "/result";
        }
        fs::path result_root(root);
        std::error_code ec;
        fs::create_directories(result_root, ec);

        int next = 1;
        if (fs::exists(result_root)) {
            for (const auto& entry : fs::directory_iterator(result_root, ec)) {
                if (!entry.is_directory()) continue;
                const std::string name = entry.path().filename().string();
                if (name.rfind("slam_", 0) != 0) continue;
                try {
                    int n = std::stoi(name.substr(5));
                    if (n >= next) next = n + 1;
                } catch (const std::exception&) { /* ignore non-numeric */ }
            }
        }

        std::ostringstream folder;
        folder << "slam_" << std::setw(3) << std::setfill('0') << next;
        dataset_dir_ = result_root / folder.str();
        fs::create_directories(dataset_dir_ / "rgb", ec);
        fs::create_directories(dataset_dir_ / "depth", ec);

        dataset_created_utc_ = utcNow();
        writeMetadata(/*frame_count=*/0, /*finished=*/false);

        RCLCPP_INFO(this->get_logger(),
            "Keyframe saving ENABLED. Writing dataset to: %s",
            dataset_dir_.c_str());
    }

    void writeMetadata(int frame_count, bool finished) {
        std::ofstream f(dataset_dir_ / "metadata.json");
        f << std::setprecision(10);
        f << "{\n";
        f << "  \"schema_version\": 1,\n";
        f << "  \"created_utc\": \"" << dataset_created_utc_ << "\",\n";
        f << "  \"finished_utc\": " <<
            (finished ? "\"" + utcNow() + "\"" : std::string("null")) << ",\n";
        f << "  \"frame_count\": " << frame_count << ",\n";
        f << "  \"source\": \"orb_slam3_keyframes\",\n";
        f << "  \"agent\": \"" << agent_name_ << "\",\n";
        f << "  \"camera_backend\": \"ros2_realsense\",\n";
        f << "  \"width\": " << expected_width_ << ",\n";
        f << "  \"height\": " << expected_height_ << ",\n";
        f << "  \"color_format\": \"RGB8_PNG\",\n";
        f << "  \"depth_format\": \"Z16_PNG\",\n";
        f << "  \"depth_aligned_to\": \"color\",\n";
        // The node divides the incoming 16UC1 depth (millimeters) by 1000, so
        // one raw depth unit is one millimeter.
        f << "  \"depth_scale_m_per_unit\": 0.001,\n";
        f << "  \"intrinsics\": {\n";
        f << "    \"fx\": " << fx_ << ",\n";
        f << "    \"fy\": " << fy_ << ",\n";
        f << "    \"cx\": " << cx_ << ",\n";
        f << "    \"cy\": " << cy_ << ",\n";
        f << "    \"width\": " << expected_width_ << ",\n";
        f << "    \"height\": " << expected_height_ << "\n";
        f << "  }\n";
        f << "}\n";
    }

    // Called from the sync (tracking) thread. Records the frame and hands the
    // heavy PNG encoding to the writer thread so tracking stays real-time.
    void enqueueFrameSave(const cv::Mat& bgr, const cv::Mat& depth16, double ts) {
        char stem[16];
        std::snprintf(stem, sizeof(stem), "%06d", next_frame_id_);

        SavedFrame rec;
        rec.frame_id  = next_frame_id_;
        rec.timestamp = ts;
        rec.host_utc  = utcNow();
        rec.rgb_rel   = std::string("rgb/")   + stem + ".png";
        rec.depth_rel = std::string("depth/") + stem + ".png";
        saved_frames_.push_back(rec);
        ++next_frame_id_;

        SaveJob job;
        job.rgb_path   = (dataset_dir_ / rec.rgb_rel).string();
        job.depth_path = (dataset_dir_ / rec.depth_rel).string();
        job.rgb_bgr    = bgr.clone();
        job.depth16    = depth16.clone();
        {
            std::unique_lock<std::mutex> lk(save_queue_mtx_);
            // Backpressure: block briefly if the disk cannot keep up rather
            // than growing memory without bound.
            save_queue_cv_.wait(lk, [this] {
                return save_queue_.size() < kSaveQueueMax ||
                       save_worker_stop_.load();
            });
            save_queue_.push(std::move(job));
        }
        save_queue_cv_.notify_one();
    }

    void saveWorkerLoop() {
        const std::vector<int> png_params = {cv::IMWRITE_PNG_COMPRESSION, 1};
        while (true) {
            SaveJob job;
            {
                std::unique_lock<std::mutex> lk(save_queue_mtx_);
                save_queue_cv_.wait(lk, [this] {
                    return save_worker_stop_.load() || !save_queue_.empty();
                });
                if (save_queue_.empty()) break;  // empty + notified => stopping
                job = std::move(save_queue_.front());
                save_queue_.pop();
            }
            save_queue_cv_.notify_one();  // wake a producer waiting for space
            try {
                cv::imwrite(job.rgb_path, job.rgb_bgr, png_params);
                cv::imwrite(job.depth_path, job.depth16, png_params);
            } catch (const cv::Exception& e) {
                RCLCPP_ERROR(this->get_logger(),
                    "Failed to write dataset frame: %s", e.what());
            }
        }
    }

    // Runs at shutdown, after final bundle adjustment. Exports the optimized
    // keyframe trajectory, writes poses.json, prunes non-keyframe frames, and
    // rewrites the manifests so the folder is a keyframe-only rgbd dataset.
    void finalizeKeyframeDataset() {
        namespace fs = std::filesystem;

        // 1. Drain and stop the writer so every staged PNG is on disk.
        {
            std::lock_guard<std::mutex> lk(save_queue_mtx_);
            save_worker_stop_.store(true);
        }
        save_queue_cv_.notify_all();
        if (save_worker_.joinable()) save_worker_.join();

        // 2. Collect the globally-optimized poses of the MAIN map's keyframes.
        //    The active (current) map can be a small temporary map created
        //    after a tracking loss; the main map is the qualified, stable
        //    shared frame the agent broadcasts. Exporting the main map keeps
        //    poses.json in that shared frame and drops orphan temp-map frames.
        std::vector<ORB_SLAM3::KeyFrame*> vpKFs = slam_->GetMainMapKeyFrames();
        std::sort(vpKFs.begin(), vpKFs.end(),
                  [](ORB_SLAM3::KeyFrame* a, ORB_SLAM3::KeyFrame* b) {
                      return a->mnId < b->mnId;
                  });

        const std::string tum_path =
            (dataset_dir_ / "keyframe_trajectory_tum.txt").string();
        std::ofstream tum(tum_path);
        tum << std::fixed;

        std::vector<std::pair<double, std::array<double, 16>>> kf_poses;
        for (ORB_SLAM3::KeyFrame* pKF : vpKFs) {
            if (!pKF || pKF->isBad()) continue;
            const Sophus::SE3f Twc = pKF->GetPoseInverse();
            const Eigen::Matrix3f R = Twc.rotationMatrix();
            const Eigen::Vector3f t = Twc.translation();
            kf_poses.emplace_back(
                pKF->mTimeStamp,
                std::array<double, 16>{
                    R(0, 0), R(0, 1), R(0, 2), t(0),
                    R(1, 0), R(1, 1), R(1, 2), t(1),
                    R(2, 0), R(2, 1), R(2, 2), t(2),
                    0.0,     0.0,     0.0,     1.0});
            const Eigen::Quaternionf q = Twc.unit_quaternion();
            tum << std::setprecision(6) << pKF->mTimeStamp
                << std::setprecision(7)
                << ' ' << t(0) << ' ' << t(1) << ' ' << t(2)
                << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' '
                << q.w() << '\n';
        }
        if (kf_poses.empty()) {
            RCLCPP_WARN(this->get_logger(),
                "No MAIN map keyframes to export: no map reached the main-map "
                "quality gate this session, so poses.json will be empty.");
        }

        // 3. Match each keyframe timestamp to a staged frame_id. The keyframe
        //    stores the exact TrackRGBD timestamp we recorded, so matching is
        //    effectively exact; a small tolerance guards float round-trips.
        constexpr double kTol = 1e-3;
        std::vector<PoseRecord> records;
        std::vector<bool> keep(saved_frames_.size(), false);
        for (const auto& [ts, matrix] : kf_poses) {
            int best = -1;
            double best_dt = kTol;
            for (size_t i = 0; i < saved_frames_.size(); ++i) {
                double dt = std::fabs(saved_frames_[i].timestamp - ts);
                if (dt <= best_dt) { best_dt = dt; best = static_cast<int>(i); }
            }
            if (best >= 0) {
                keep[best] = true;
                records.push_back(
                    {saved_frames_[best].frame_id,
                     saved_frames_[best].timestamp, matrix});
            }
        }
        std::sort(records.begin(), records.end(),
                  [](const PoseRecord& a, const PoseRecord& b) {
                      return a.frame_id < b.frame_id;
                  });

        // 4. poses.json (schema mirrors rgbd_dataset.write_poses).
        writePosesJson(records);

        // 5. Prune every non-keyframe image and rewrite the manifests so the
        //    folder holds only keyframes.
        std::error_code ec;
        std::vector<SavedFrame> kept;
        for (size_t i = 0; i < saved_frames_.size(); ++i) {
            if (keep[i]) { kept.push_back(saved_frames_[i]); continue; }
            fs::remove(dataset_dir_ / saved_frames_[i].rgb_rel, ec);
            fs::remove(dataset_dir_ / saved_frames_[i].depth_rel, ec);
        }
        writeManifests(kept);
        writeMetadata(static_cast<int>(kept.size()), /*finished=*/true);

        RCLCPP_INFO(this->get_logger(),
            "Saved %zu keyframes (from %zu tracked frames) to %s",
            kept.size(), saved_frames_.size(), dataset_dir_.c_str());
    }

    void writePosesJson(const std::vector<PoseRecord>& records) {
        std::ofstream f(dataset_dir_ / "poses.json");
        f << std::setprecision(12);
        f << "{\n";
        f << "  \"schema_version\": 1,\n";
        f << "  \"convention\": \"camera_to_world\",\n";
        f << "  \"units\": \"meters\",\n";
        f << "  \"source\": \"orb_slam3_keyframes:" << agent_name_ << "\",\n";
        f << "  \"frames\": [\n";
        for (size_t r = 0; r < records.size(); ++r) {
            const PoseRecord& rec = records[r];
            f << "    {\n";
            f << "      \"frame_id\": " << rec.frame_id << ",\n";
            f << "      \"camera_timestamp_s\": " << rec.timestamp << ",\n";
            f << "      \"matrix\": [\n";
            for (int row = 0; row < 4; ++row) {
                f << "        [";
                for (int col = 0; col < 4; ++col) {
                    f << rec.matrix[row * 4 + col];
                    if (col < 3) f << ", ";
                }
                f << "]" << (row < 3 ? "," : "") << "\n";
            }
            f << "      ]\n";
            f << "    }" << (r + 1 < records.size() ? "," : "") << "\n";
        }
        f << "  ]\n";
        f << "}\n";
    }

    void writeManifests(const std::vector<SavedFrame>& frames) {
        std::ofstream csv(dataset_dir_ / "timestamps.csv");
        std::ofstream rgb(dataset_dir_ / "rgb.txt");
        std::ofstream depth(dataset_dir_ / "depth.txt");
        std::ofstream assoc(dataset_dir_ / "associations.txt");
        csv << "frame_id,camera_timestamp_s,host_timestamp_utc,rgb_file,depth_file\n";
        rgb << "# timestamp rgb_filename\n";
        depth << "# timestamp depth_filename\n";
        assoc << "# rgb_timestamp rgb_filename depth_timestamp depth_filename\n";
        csv << std::setprecision(6) << std::fixed;
        rgb << std::setprecision(6) << std::fixed;
        depth << std::setprecision(6) << std::fixed;
        assoc << std::setprecision(6) << std::fixed;
        for (const auto& fr : frames) {
            csv << fr.frame_id << ',' << fr.timestamp << ',' << fr.host_utc
                << ',' << fr.rgb_rel << ',' << fr.depth_rel << '\n';
            rgb << fr.timestamp << ' ' << fr.rgb_rel << '\n';
            depth << fr.timestamp << ' ' << fr.depth_rel << '\n';
            assoc << fr.timestamp << ' ' << fr.rgb_rel << ' '
                  << fr.timestamp << ' ' << fr.depth_rel << '\n';
        }
    }

    std::atomic<uint64_t> publishedCount_{0};
    std::atomic<uint64_t> receivedCount_{0};
    std::atomic<uint64_t> importedCount_{0};
    double last_track_ms_ = 0.0;
    // slam_metrics 10-12: path since the last map correction (see the publisher)
    Eigen::Vector3f last_center_ = Eigen::Vector3f::Zero();
    bool   have_center_ = false;
    double dist_since_corr_ = 0.0;
    int    last_big_change_ = 0, last_links_ = 0;
    std::ofstream frames_out_;   // evaluation only: frames.csv
    int frames_since_flush_ = 0;

    std::unique_ptr<ORB_SLAM3::System> slam_;
    std::unique_ptr<orbslam3_nav::OccupancyMapper> grid_;   // null unless occupancy_grid:=true
    bool nav_frames_ = false;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr gray_pub_;   // null unless publish_gray:=true
    double gray_rate_hz_ = 5.0;
    int gray_width_ = 320;
    rclcpp::Time gray_last_{0, 0, RCL_ROS_TIME};
    nav_msgs::msg::Path path_msg_;

public:
    // Accessors used by main() to run tracking on its own executor/thread.
    rclcpp::CallbackGroup::SharedPtr trackingCallbackGroup() const { return tracking_cbg_; }
    int trackingCpu() const { return tracking_cpu_; }
    int trackingRtPrio() const { return tracking_rtprio_; }

    // Downscaled grayscale frame with the tracking state written on it.
    void publishGray(const cv::Mat& bgr, bool trackingOk, const std_msgs::msg::Header& header) {
        const rclcpp::Time now = this->now();
        if (gray_rate_hz_ > 0.0 && gray_last_.nanoseconds() > 0 &&
            (now - gray_last_).seconds() < 1.0 / gray_rate_hz_) return;
        gray_last_ = now;
        cv::Mat gray, small;
        cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
        const int w = std::max(80, std::min(gray_width_, gray.cols));
        cv::resize(gray, small, cv::Size(w, gray.rows * w / gray.cols), 0, 0, cv::INTER_AREA);
        cv::putText(small, trackingOk ? "TRACKING" : "LOST", cv::Point(6, 18),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255), 2);
        sensor_msgs::msg::Image m;
        m.header = header;
        m.height = small.rows;
        m.width = small.cols;
        m.encoding = "mono8";
        m.is_bigendian = 0;
        m.step = small.cols;
        m.data.assign(small.data, small.data + (size_t)small.rows * small.cols);
        gray_pub_->publish(m);
    }

    void onShutdown() {
        grid_.reset();   // stops the grid thread before SLAM shuts down
        // Stop the background import worker before touching SLAM internals
        {
            std::lock_guard<std::mutex> lk(import_queue_mtx_);
            import_worker_stop_.store(true);
        }
        import_queue_cv_.notify_one();
        if (import_worker_.joinable()) import_worker_.join();

        if (slam_) {
            std::cout << "[ORBSLAM3Node] Shutting down SLAM (waiting for final BA)...\n";
            slam_->Shutdown();
            std::cout << "[ORBSLAM3Node] SLAM shutdown complete.\n";

            if (slam_->mpMA) {
                std::string dir = output_dir_;
                if (!dir.empty() && dir.back() != '/') dir += '/';
                const std::string csv_path = dir + "mappoint_descriptors.csv";
                slam_->mpMA->ExportMapPointDescriptorsCSV(csv_path);
            }

            // Evaluation run: final keyframes (with origin and timestamps) and
            // what this agent sent over the network.
            if (slam_->mpMA && !slam_->mpMA->EvalDir().empty()) {
                slam_->mpMA->ExportEvalKeyFrames();
                writeCosts(slam_->mpMA->EvalDir() + "/costs.csv");
            }

            // Finalize the offline dataset using the now-optimized keyframe
            // poses (must run while slam_ is still alive for the Atlas export).
            if (save_keyframes_) {
                finalizeKeyframeDataset();
            }
        }
    }

private:

    // ── Network cost accounting (evaluation runs only) ───────────────────
    // Exact serialized size of every inter-agent message this agent sends,
    // per message type. Summed over agents this is the total network load.
    std::mutex cost_mtx_;
    std::map<std::string, std::pair<uint64_t, uint64_t>> costs_;   // type -> (count, bytes)

    template <class M>
    void countSent(const char* type, const M& msg)
    {
        if (!slam_ || !slam_->mpMA || slam_->mpMA->EvalDir().empty()) return;
        rclcpp::Serialization<M> ser;
        rclcpp::SerializedMessage sm;
        ser.serialize_message(&msg, &sm);
        std::lock_guard<std::mutex> lk(cost_mtx_);
        auto& c = costs_[type];
        c.first  += 1;
        c.second += sm.size();
    }

    void writeCosts(const std::string& path)
    {
        std::lock_guard<std::mutex> lk(cost_mtx_);
        std::ofstream out(path, std::ios::trunc);
        if (!out) return;
        out << "type,count,bytes\n";
        uint64_t total = 0;
        for (const auto& kv : costs_) {
            out << kv.first << ',' << kv.second.first << ',' << kv.second.second << '\n';
            total += kv.second.second;
        }
        std::cout << "[ORBSLAM3Node] sent " << std::fixed << std::setprecision(2)
                  << total / 1e6 << " MB over " << costs_.size()
                  << " message types; costs in " << path << "\n";
    }

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    // image_plane_pub_ commented out — see publisher creation and publish block
    // rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr image_plane_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr slam_metrics_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ma_links_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr hq_pointcloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr merged_map_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr merge_tf_pub_;
    rclcpp::TimerBase::SharedPtr merged_map_timer_;
    rclcpp::Publisher<orbslam3_msgs::msg::MapPointArray>::SharedPtr mappoint_pub_;
    rclcpp::Publisher<orbslam3_msgs::msg::MapPoint>::SharedPtr single_mappoint_pub_;

    int image_queue_ = 1;                                               // camera subscription depth
    message_filters::Subscriber<sensor_msgs::msg::Image> color_sub_;
    message_filters::Subscriber<sensor_msgs::msg::Image> depth_sub_;   // stereo: the right image
    bool stereo_ = false;
    rclcpp::Subscription<orbslam3_msgs::msg::MapPoint>::SharedPtr mappoint_sub_;
    rclcpp::Subscription<orbslam3_msgs::msg::MapPointArray>::SharedPtr mappoint_array_sub_;
    rclcpp::Publisher<orbslam3_msgs::msg::KeyFrameBoW>::SharedPtr kf_bow_pub_;
    rclcpp::Subscription<orbslam3_msgs::msg::KeyFrameBoW>::SharedPtr kf_bow_sub_;
    // KF-sharing ("new" method): unified request + calibration + full-KF reply
    rclcpp::Publisher<orbslam3_msgs::msg::AgentRequest>::SharedPtr agent_req_pub_;
    rclcpp::Subscription<orbslam3_msgs::msg::AgentRequest>::SharedPtr agent_req_sub_;
    rclcpp::Publisher<orbslam3_msgs::msg::CameraCalib>::SharedPtr calib_pub_;
    rclcpp::Subscription<orbslam3_msgs::msg::CameraCalib>::SharedPtr calib_sub_;
    rclcpp::Publisher<orbslam3_msgs::msg::KeyFrameData>::SharedPtr kf_data_pub_;
    rclcpp::Subscription<orbslam3_msgs::msg::KeyFrameData>::SharedPtr kf_data_sub_;
    rclcpp::Publisher<orbslam3_msgs::msg::OwnerUpdate>::SharedPtr owner_update_pub_;
    rclcpp::Subscription<orbslam3_msgs::msg::OwnerUpdate>::SharedPtr owner_update_sub_;
    rclcpp::Publisher<orbslam3_msgs::msg::BackObservations>::SharedPtr back_obs_pub_;
    rclcpp::Subscription<orbslam3_msgs::msg::BackObservations>::SharedPtr back_obs_sub_;
    std::string ma_method_;
    std::string frame_prefix_;                                   // "" or "<prefix>/"
    std::string map_frame_ = "map", camera_frame_ = "camera_color_optical_frame";

    // RGBD-Inertial support (only active when use_imu_)
    bool use_imu_ = false;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    std::deque<ORB_SLAM3::IMU::Point> imu_buffer_;
    std::mutex imu_mutex_;

    using SyncPolicy = message_filters::sync_policies::ApproximateTime<
        sensor_msgs::msg::Image, sensor_msgs::msg::Image>;

    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

    // Dedicated tracking executor plumbing (set in the constructor, consumed
    // by main()).
    rclcpp::CallbackGroup::SharedPtr tracking_cbg_;
    int tracking_cpu_ = -1;      // pin tracking thread to this CPU; -1 = don't
    int tracking_rtprio_ = 0;    // SCHED_FIFO priority; 0 = normal scheduling

    float fx_ = 0.0f;
    float fy_ = 0.0f;
    float cx_ = 0.0f;
    float cy_ = 0.0f;
    int expected_width_ = 0;
    int expected_height_ = 0;
    bool publish_mappoints = true;         // batched MapPointArray (default)
    bool publish_single_mappoint = false;  // legacy per-point path (mixed fleet)
    bool trackingFailed = false;
    std::string agent_name_;
    std::string output_dir_;

    // ---- Offline neural-SDF keyframe dataset saving ----
    bool save_keyframes_ = false;
    std::string result_dir_param_;
    std::filesystem::path dataset_dir_;
    std::string dataset_created_utc_;
    int next_frame_id_ = 0;

    std::vector<SavedFrame> saved_frames_;  // sync-thread only

    std::queue<SaveJob> save_queue_;
    std::mutex save_queue_mtx_;
    std::condition_variable save_queue_cv_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr blind_sub_;
    std::atomic<bool> test_blind_{false};
    std::atomic<bool> save_worker_stop_{false};
    std::thread save_worker_;
    size_t kSaveQueueMax = 64;

    std::map<std::string, std::vector<ORB_SLAM3::MapPoint*>> mImportedPointsByAgent;
    size_t kBatchSize = 50;

    // Background worker thread for ImportHighQualityMapPoints
    struct ImportBatch {
        std::string agent_name;
        std::vector<ORB_SLAM3::MapPoint*> points;
    };
    std::queue<ImportBatch> import_queue_;
    std::mutex import_queue_mtx_;
    std::condition_variable import_queue_cv_;
    std::atomic<bool> import_worker_stop_{false};
    std::thread import_worker_;
};

// Runs on the dedicated tracking thread before it starts spinning. Names the
// thread (so it is easy to find in `top -H`/`ps -T`) and, if requested via
// params, pins it to a CPU and raises it to real-time priority.
static void configureTrackingThread(const std::shared_ptr<ORBSLAM3Node>& node) {
    pthread_setname_np(pthread_self(), "orbslam_track");

    const int cpu = node->trackingCpu();
    if (cpu >= 0) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(cpu, &set);
        if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0)
            RCLCPP_WARN(node->get_logger(),
                "Could not pin tracking thread to CPU %d", cpu);
        else
            RCLCPP_INFO(node->get_logger(),
                "Tracking thread pinned to CPU %d", cpu);
    }

    const int prio = node->trackingRtPrio();
    if (prio > 0) {
        struct sched_param sp;
        sp.sched_priority = prio;
        if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0)
            RCLCPP_WARN(node->get_logger(),
                "Could not set SCHED_FIFO prio %d on tracking thread "
                "(need CAP_SYS_NICE or an rtprio ulimit)", prio);
        else
            RCLCPP_INFO(node->get_logger(),
                "Tracking thread set to SCHED_FIFO prio %d", prio);
    }
}

// ── Crash backtrace ─────────────────────────────────────────────────────
// The KF-sharing fusion path writes into the map from the MA thread, and a
// fault there surfaces as a bare "process has died ... exit code -11" from the
// launcher with nothing to go on. Print a symbolised stack straight to fd 2 so
// the trace lands in the launch log beside the SLAM output.
//
// Async-signal-safe only: backtrace() and backtrace_symbols_fd() are, printf
// and friends are not, so nothing else is called here. The handler then resets
// to the default and re-raises, so the exit status still reflects the real
// fault and a core file is still written.
extern "C" void orbslam3_crash_handler(int sig)
{
    static const char msg[] = "\n*** CRASH: fatal signal, backtrace follows ***\n";
    ssize_t rc = write(STDERR_FILENO, msg, sizeof(msg) - 1);
    (void)rc;

    void* frames[64];
    const int n = backtrace(frames, 64);
    backtrace_symbols_fd(frames, n, STDERR_FILENO);

    signal(sig, SIG_DFL);
    raise(sig);
}

int main(int argc, char** argv) {
    // Installed first so even an early fault is captured.
    signal(SIGSEGV, orbslam3_crash_handler);
    signal(SIGABRT, orbslam3_crash_handler);
    signal(SIGBUS,  orbslam3_crash_handler);
    signal(SIGFPE,  orbslam3_crash_handler);

    rclcpp::init(argc, argv);
    auto node = std::make_shared<ORBSLAM3Node>(rclcpp::NodeOptions());

    // Two executors so tracking never shares a thread with the inter-agent
    // map-point receive callback or the merged-map timer:
    //   * tracking_exec  -> only the tracking callback group (image sync),
    //                       spun on a dedicated, optionally CPU-pinned thread.
    //   * aux_exec       -> everything else (map-point rx, timer, params),
    //                       spun on the main thread.
    rclcpp::executors::SingleThreadedExecutor tracking_exec;
    tracking_exec.add_callback_group(
        node->trackingCallbackGroup(), node->get_node_base_interface());

    rclcpp::executors::SingleThreadedExecutor aux_exec;
    aux_exec.add_node(node);

    std::thread tracking_thread([&]() {
        configureTrackingThread(node);
        tracking_exec.spin();
    });

    aux_exec.spin();  // blocks until shutdown (Ctrl-C / rclcpp::shutdown)

    tracking_exec.cancel();
    if (tracking_thread.joinable()) tracking_thread.join();

    node->onShutdown();
    rclcpp::shutdown();
    return 0;
}
