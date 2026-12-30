#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <krac_interfaces/msg/target_error.hpp> // 커스텀 메시지
#include <std_srvs/srv/set_bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <algorithm>
#include <cmath>
#include <chrono>

using namespace std::chrono_literals;

class PrecisionLander : public rclcpp::Node {
public:
    PrecisionLander() : Node("precision_lander_node") {
        vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/precision_lander/cmd_vel", 10);
        vision_sub_ = this->create_subscription<krac_interfaces::msg::TargetError>("/vision/target_error", 10, std::bind(&PrecisionLander::vision_cb, this, std::placeholders::_1));
        
        range_sub_ = this->create_subscription<std_msgs::msg::Float32>("/vision/box_range", 10,
            [this](const std_msgs::msg::Float32::SharedPtr m) { range_ = m->data; range_t_ = this->now(); });
        auto qos = rclcpp::SensorDataQoS();
        pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/mavros/local_position/pose", qos, std::bind(&PrecisionLander::pose_cb, this, std::placeholders::_1));
        
        enable_srv_ = this->create_service<std_srvs::srv::SetBool>("/precision_lander/enable", std::bind(&PrecisionLander::enable_cb, this, std::placeholders::_1, std::placeholders::_2));
        timer_ = this->create_wall_timer(50ms, std::bind(&PrecisionLander::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "🛬 정밀 착륙 가동! (오프셋 15cm 보정 및 동적 하강 로직 적용)");
    }

private:
    bool enabled_ = false;
    krac_interfaces::msg::TargetError vision_err_;
    double current_alt_ = 0.0;
    double range_ = 0.0; rclcpp::Time range_t_{0, 0, RCL_ROS_TIME}; bool near_ = false; double alt_ref_ = NAN; int blind_ = 0;    // 화면 크기로 잰 높이
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr range_sub_;
    geometry_msgs::msg::Quaternion q_;    // 기울기 보정용

    // 실제 카메라 캘리브레이션 비율 (1024x1024 해상도 기준)
    const double fx_ = 432.0;    // 원본 582.5. Gazebo 카메라(1280x960, 화각 1.74 rad)를 1024x1024로 줄였을 때 
    const double fy_ = 576.0;    // 원본 1036.7

    // 📍 카메라 오프셋 (단위: m) - 그리퍼(기체 중심)보다 카메라가 15cm 앞에 있음
    const double CAMERA_OFFSET_X = 0.236;    // 원본 0.15. 모델: 카메라 -0.100, 집게 -0.336
    const double CAMERA_OFFSET_Y = 0.0;

    // PID 제어기 변수
    double prev_err_x_ = 0.0;
    double prev_err_y_ = 0.0;
    double sum_x_ = 0.0;
    double sum_y_ = 0.0;

    const double KP_XY = 0.35;    // 원본 0.25      
    const double KI_XY = 0.08;    // 원본 0.005. 속도 추정 오차(약 0.07 m/s)를 이겨낼 만큼 키움     
    const double KD_XY = 0.02;      
    const double MAX_XY_VEL = 0.5;  
    
    const double KP_YAW = 0.3;         
    const double MAX_YAW_VEL = 0.2;    

    const double SEARCH_ALTITUDE = 7.0;       
    const double BLIND_DESCENT_SPEED = -1.5;  

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
    rclcpp::Subscription<krac_interfaces::msg::TargetError>::SharedPtr vision_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;
    rclcpp::TimerBase::SharedPtr timer_;

    void vision_cb(const krac_interfaces::msg::TargetError::SharedPtr msg) {
        vision_err_ = *msg;
    }

    void pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        current_alt_ = msg->pose.position.z;
        q_ = msg->pose.orientation;
    }

    void enable_cb(const std_srvs::srv::SetBool::Request::SharedPtr req,
                   std_srvs::srv::SetBool::Response::SharedPtr res) {
        enabled_ = req->data;
        res->success = true;
        
        if (enabled_) {
            sum_x_ = 0.0; sum_y_ = 0.0; near_ = false; alt_ref_ = NAN; blind_ = 0;
            prev_err_x_ = 0.0; prev_err_y_ = 0.0;
            RCLCPP_INFO(this->get_logger(), "✅ Lander 상태: ON (동적 하강 제어 시작)");
        } else {
            RCLCPP_INFO(this->get_logger(), "⛔ Lander 상태: OFF");
        }
    }

    void control_loop() {
        if (!enabled_) return;

        geometry_msgs::msg::Twist vel_cmd;

        // =======================================================
        // 1. 타겟이 보이지 않을 때의 예외 처리
        // =======================================================
        // 상자가 화면 가장자리에 걸리면 중심이 틀어지므로 놓친 것으로 본다. 상자 위 약 0.4 m부터 해당한다
        bool fresh = range_t_.nanoseconds() > 0 && (this->now() - range_t_).seconds() < 0.3;
        double height = fresh ? range_ : current_alt_ + 0.06;    // 상자를 볼 때는 화면으로 잰 높이, 아니면(홈) 추정 고도
        if (fresh) near_ = range_ < 0.7;
        bool cut = near_ && std::abs(vision_err_.pixel_err_y) > 330.0;
        // 0.25초 넘게 안 보이면 착지까지 계속 내려간다. 바닥에서 상자 일부가 잠깐 잡혀 5 m 밖 목표로 읽고 옆으로 끌린 적이 있다
        if (blind_ < 5) blind_ = near_ && (!vision_err_.is_detected || cut || !fresh) ? blind_ + 1 : 0;
        if (blind_ > 0) {
            // 마지막까지 쌓아 둔 흐름 보정값을 유지한 채 곧게 내려간다 (원본은 수평 속도 0이라 옆으로 밀렸다)
            vel_cmd.linear.x = std::clamp(KI_XY * sum_x_, -0.15, 0.15);
            vel_cmd.linear.y = std::clamp(KI_XY * sum_y_, -0.15, 0.15);
            vel_cmd.linear.z = -0.2;
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "마지막 하강: 흐름 보정 (%.3f, %.3f) m/s 유지", vel_cmd.linear.x, vel_cmd.linear.y);
            vel_pub_->publish(vel_cmd);
            return;
        }

        if (!vision_err_.is_detected) {
            vel_cmd.linear.x = 0.0;
            vel_cmd.linear.y = 0.0;
            vel_cmd.angular.z = 0.0;

            if (current_alt_ > SEARCH_ALTITUDE) {
                vel_cmd.linear.z = BLIND_DESCENT_SPEED;
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                    "👀 [Target LOST] 고도 %.1fm -> %.1fm까지 고속 하강 중...", current_alt_, SEARCH_ALTITUDE);
            } else {
                vel_cmd.linear.z = -0.1; 
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                    "⚠️ [Target LOST] 타겟 수색 중...");
            }
            vel_pub_->publish(vel_cmd); 
            return;
        }

        // =======================================================
        // 🎯 2. 타겟 감지 시 기체(그리퍼) 중심 기반 정밀 정렬
        // =======================================================
        double alt_factor = std::max(height, 0.2);    // 원본 max(고도, 0.5). 착지 때 카메라가 상자 윗면보다 약 0.06 m 높다 
        
        // 픽셀 오차 -> 물리 미터(m) 오차 변환
        // 원본은 기체가 수평이라고 보고 계산했다. 고도 10 m에서 5도만 기울어도 0.9 m 틀리므로
        // 화면 방향을 자세(롤·피치)만큼 돌린 뒤 지면과 만나는 점을 구한다
        double bf = -vision_err_.pixel_err_y / fy_, bl = vision_err_.pixel_err_x / fx_;    // 앞, 왼쪽 (아래 = 1)
        double w = q_.w, x = q_.x, y = q_.y, z = q_.z;
        double e = (1-2*(y*y+z*z))*bf + 2*(x*y-w*z)*bl - 2*(x*z+w*y);
        double n = 2*(x*y+w*z)*bf + (1-2*(x*x+z*z))*bl - 2*(y*z-w*x);
        double d = -(2*(x*z-w*y)*bf + 2*(y*z+w*x)*bl - (1-2*(x*x+y*y)));
        double yaw = std::atan2(2*(w*z+x*y), 1-2*(y*y+z*z));
        d = std::max(d, 0.5);
        double cam_err_y_m = -(e*std::cos(yaw) + n*std::sin(yaw)) / d * alt_factor;
        double cam_err_x_m = (-e*std::sin(yaw) + n*std::cos(yaw)) / d * alt_factor;

        // 카메라 오프셋(15cm)을 반영하여 그리퍼 기준 오차로 변환
        double body_err_x = -cam_err_y_m + CAMERA_OFFSET_X; 
        double body_err_y = cam_err_x_m + CAMERA_OFFSET_Y;

        // 멀리서 다가올 때 쌓이지 않게 0.5 m 안에서만 누적한다
        if (std::hypot(body_err_x, body_err_y) < 0.5) {
        sum_x_ = std::clamp(sum_x_ + body_err_x * 0.05, -1.5, 1.5);
        sum_y_ = std::clamp(sum_y_ + body_err_y * 0.05, -1.5, 1.5);
        }

        double v_x = (KP_XY * body_err_x) + (KI_XY * sum_x_) + (KD_XY * (body_err_x - prev_err_x_) / 0.05);
        double v_y = (KP_XY * body_err_y) + (KI_XY * sum_y_) + (KD_XY * (body_err_y - prev_err_y_) / 0.05);

        prev_err_x_ = body_err_x; 
        prev_err_y_ = body_err_y;

        if (std::abs(body_err_x) < 0.03) v_x = KI_XY * sum_x_;
        if (std::abs(body_err_y) < 0.03) v_y = KI_XY * sum_y_;

        vel_cmd.linear.x = std::clamp(v_x, -MAX_XY_VEL, MAX_XY_VEL); 
        vel_cmd.linear.y = std::clamp(v_y, -MAX_XY_VEL, MAX_XY_VEL); 

        // =======================================================
        // 🔄 3. 헤딩(Yaw) 정렬
        // =======================================================
        // 원본은 yaw_err_rad를 그대로 썼다. 화면 각도는 시계 방향이 +이고 집게는 좌우에서 닫히므로,
        // 상자의 긴 변이 기체 앞뒤를 향하도록(화면에서 90도) 왼쪽 회전이 +인 오차로 바꾼다
        double target_yaw_err = M_PI / 2.0 - vision_err_.yaw_err_rad;
        while (target_yaw_err > M_PI / 2.0) target_yaw_err -= M_PI;
        while (target_yaw_err < -M_PI / 2.0) target_yaw_err += M_PI;

        double yaw_cmd = target_yaw_err * KP_YAW;
        if (std::abs(target_yaw_err) < 0.05) yaw_cmd = 0.0;
        vel_cmd.angular.z = std::clamp(yaw_cmd, -MAX_YAW_VEL, MAX_YAW_VEL);

        // =======================================================
        // ⬇️ 4. [NEW] 오차에 비례한 동적 하강(Dynamic Descent) 로직
        // =======================================================
        double dist_m = std::hypot(body_err_x, body_err_y);
        double yaw_deg = target_yaw_err * (180.0 / M_PI); 

        if (dist_m < 1.5) {
            // 그리퍼가 타겟과 0m 차이일 때 align_ratio = 1.0 (정중앙)
            // 1.5m 차이일 때 align_ratio = 0.0 (외곽)
            double align_ratio = std::clamp(1.0 - (dist_m / 1.5), 0.0, 1.0);
            
            // 비율에 따라 0.1 m/s (최소) ~ 0.6 m/s (최대) 사이에서 속도가 부드럽게 변함
            double dynamic_z_speed = 0.1 + (0.5 * align_ratio);
            
            // 아래로 내려가야 하므로 음수(-) 기호 부착
            // 상자 바로 위(1 m 아래)에서는 6 cm 안으로 맞춰질 때까지 거의 내려가지 않는다
            if (height < 1.0 && dist_m > 0.06) dynamic_z_speed = 0.03;
            vel_cmd.linear.z = -dynamic_z_speed; 
            // 수직 속도 추정이 0.2 m/s 가까이 틀려 -0.03을 명령해도 빨리 가라앉은 적이 있다.
            // 상자 위에서는 속도 대신 기준 높이(초당 3 cm씩 낮춤)를 붙잡고 정렬한다. -0.14는 착지 감지(-0.15)와 겹치지 않는 값
            if (fresh && height < 1.0 && dist_m > 0.06) {
                alt_ref_ = std::isnan(alt_ref_) ? current_alt_ : alt_ref_ - 0.03 * 0.05;
                vel_cmd.linear.z = std::clamp(1.5 * (alt_ref_ - current_alt_), -0.14, 0.3);
            } else alt_ref_ = NAN;

            if (dist_m < 0.2) {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                    "🎯 [Perfect Align] 쾌속 하강 중! (속도: %.2f m/s, 오차: %.2fm)", vel_cmd.linear.z, dist_m);
            } else {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                    "↘️ [Dynamic Descent] 동적 하강 중... (속도: %.2f m/s, 오차: %.2fm)", vel_cmd.linear.z, dist_m);
            }
        } else {
            // 거리가 1.5m 이상이면 X, Y 이동에 집중하기 위해 Z축 하강을 멈춤
            vel_cmd.linear.z = 0.0;
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                "🔄 [Aligning] 하강 정지, 수평 정렬 집중... (현재 오차: %.2fm)", dist_m);
        }

        vel_pub_->publish(vel_cmd);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PrecisionLander>());
    rclcpp::shutdown();
    return 0;
}
