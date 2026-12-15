#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "math3d.hpp"
#include "segmentation_and_planner.hpp"
#include "trajectory_physics_and_exporter.hpp"
#include <fstream>
#include <cstring>

using namespace bigboi;
using namespace std::chrono_literals;

static Mat4 parseJsonMat4(const std::string& jsonText, const std::string& key) {
    size_t kPos = jsonText.find("\"" + key + "\"");
    size_t openBr = jsonText.find('[', kPos);
    size_t closeBr = jsonText.find(']', openBr);
    std::string sub = jsonText.substr(openBr + 1, closeBr - openBr - 1);
    Mat4 T{};
    std::stringstream ss(sub);
    for (int i = 0; i < 16; ++i) {
        std::string item;
        if (!std::getline(ss, item, ',')) break;
        T.m[size_t(i)] = std::stod(item);
    }
    return T;
}

class BigBoiVizNode : public rclcpp::Node {
public:
    BigBoiVizNode() : Node("bigboi_viz_node") {
        std::string sceneDir = this->declare_parameter<std::string>("scene_dir", "test_data/02_stepped_bracket");
        std::string scenePrefix = this->declare_parameter<std::string>("scene_prefix", "02_stepped_bracket");

        std::string plyPath  = sceneDir + "/" + scenePrefix + "_scanner.ply";
        std::string jsonPath = sceneDir + "/" + scenePrefix + "_capture_pose.json";

        std::ifstream ifs(jsonPath);
        std::string meta((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        T_bf_ = parseJsonMat4(meta, "T_base_flange");
        T_fs_ = parseJsonMat4(meta, "T_flange_scanner");
        T_fl_ = parseJsonMat4(meta, "T_flange_laser");

        loadBinaryPly(plyPath, scan_);
        report_ = SurfaceSegmentationAndPlanner::runPipeline(scan_, T_bf_, T_fs_, T_fl_, -0.55, 0.035, 0.015, 0.800, RobotProfile{}, true);
        schedule_ = TrajectoryPhysicsEngine::compileSchedule(
            report_, getRecipeById("structural_steel"), false, T_fl_, T_fs_,
            report_.obstacleCloudSample, -0.55, 0.800, RobotProfile{});

        RCLCPP_INFO(this->get_logger(),
            "Loaded scene '%s': %zu pts, %zu target pts, %zu scheduled motion steps, maxJump=%.2f deg (allApproved=%d)",
            scenePrefix.c_str(), scan_.size(), report_.targetRustPoints, schedule_.waypoints.size(),
            schedule_.maxInPassJointJumpDeg, report_.allWaypointsApproved ? 1 : 0);

        cloudPub_  = this->create_publisher<sensor_msgs::msg::PointCloud2>("/bigboi/point_cloud", 10);
        markerPub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/bigboi/toolpath_markers", 10);
        jointPub_  = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

        buildPointCloudMsg();
        timer_ = this->create_wall_timer(200ms, [this]() { onTick(); });
    }

private:
    void buildPointCloudMsg() {
        Mat4 T_bs = T_bf_ * T_fs_;
        cloudMsg_.header.frame_id = "base_link";
        cloudMsg_.height = 1;
        cloudMsg_.width = uint32_t(scan_.size());
        cloudMsg_.is_bigendian = false;
        cloudMsg_.is_dense = true;
        cloudMsg_.point_step = 16; // x, y, z, rgb_float
        cloudMsg_.row_step = cloudMsg_.point_step * cloudMsg_.width;

        sensor_msgs::msg::PointField pf;
        pf.count = 1;
        pf.datatype = sensor_msgs::msg::PointField::FLOAT32;
        pf.name = "x"; pf.offset = 0; cloudMsg_.fields.push_back(pf);
        pf.name = "y"; pf.offset = 4; cloudMsg_.fields.push_back(pf);
        pf.name = "z"; pf.offset = 8; cloudMsg_.fields.push_back(pf);
        pf.name = "rgb"; pf.offset = 12; cloudMsg_.fields.push_back(pf);

        cloudMsg_.data.resize(cloudMsg_.row_step);
        for (size_t i = 0; i < scan_.size(); ++i) {
            Vec3 p = T_bs.transformPoint({scan_[i].x, scan_[i].y, scan_[i].z});
            float x = float(p.x), y = float(p.y), z = float(p.z);
            uint32_t rgbPack = (uint32_t(scan_[i].r) << 16) | (uint32_t(scan_[i].g) << 8) | uint32_t(scan_[i].b);
            float rgbF = 0.f;
            std::memcpy(&rgbF, &rgbPack, 4);
            size_t off = i * 16;
            std::memcpy(&cloudMsg_.data[off + 0], &x, 4);
            std::memcpy(&cloudMsg_.data[off + 4], &y, 4);
            std::memcpy(&cloudMsg_.data[off + 8], &z, 4);
            std::memcpy(&cloudMsg_.data[off + 12], &rgbF, 4);
        }
    }

    void onTick() {
        auto now = this->get_clock()->now();
        cloudMsg_.header.stamp = now;
        cloudPub_->publish(cloudMsg_);

        visualization_msgs::msg::MarkerArray ma;
        visualization_msgs::msg::Marker pathLine;
        pathLine.header.frame_id = "base_link";
        pathLine.header.stamp = now;
        pathLine.ns = "laser_surface_path";
        pathLine.id = 0;
        pathLine.type = visualization_msgs::msg::Marker::LINE_STRIP;
        pathLine.action = visualization_msgs::msg::Marker::ADD;
        pathLine.scale.x = 0.004;
        pathLine.color.a = 1.0f;
        pathLine.color.g = report_.allWaypointsApproved ? 1.0f : 0.2f;
        pathLine.color.r = report_.allWaypointsApproved ? 0.1f : 1.0f;

        for (const auto& wp : schedule_.waypoints) {
            geometry_msgs::msg::Point pt;
            pt.x = wp.targetPt.x; pt.y = wp.targetPt.y; pt.z = wp.targetPt.z;
            pathLine.points.push_back(pt);
        }
        ma.markers.push_back(pathLine);
        markerPub_->publish(ma);

        if (!schedule_.waypoints.empty()) {
            const auto& wp = schedule_.waypoints[wpIdx_ % schedule_.waypoints.size()];
            wpIdx_++;
            sensor_msgs::msg::JointState js;
            js.header.stamp = now;
            js.name = {"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                       "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
            js.position.assign(wp.verifiedJoints.q.begin(), wp.verifiedJoints.q.end());
            jointPub_->publish(js);
        }
    }

    Mat4 T_bf_, T_fs_, T_fl_;
    std::vector<PlyVertexRGBA> scan_;
    PlanningReport report_;
    ProductionSchedule schedule_;
    sensor_msgs::msg::PointCloud2 cloudMsg_;
    size_t wpIdx_ = 0;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloudPub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markerPub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr jointPub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BigBoiVizNode>());
    rclcpp::shutdown();
    return 0;
}
