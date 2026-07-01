#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <mutex>
#include <regex>
#include <stdexcept>
#include <string>
#include <thread>

#include "Dashboard.h"
#include "Feedback.h"

namespace py = pybind11;
using namespace Dobot;

namespace {

constexpr std::size_t kDof = 6;
constexpr int kDashboardPort = 29999;
constexpr int kFeedbackPort = 30004;
constexpr double kDefaultCommandHz = 100.0;

std::array<double, kDof> vector_to_array6(const std::vector<double>& values, const char* name)
{
    if (values.size() != kDof) {
        throw std::invalid_argument(std::string(name) + " must have 6 elements");
    }
    std::array<double, kDof> out{};
    for (std::size_t i = 0; i < kDof; ++i) {
        const double value = values[i];
        if (!std::isfinite(value)) {
            throw std::invalid_argument(std::string(name) + " contains NaN/Inf");
        }
        out[i] = value;
    }
    return out;
}

CJointPoint to_joint_point(const std::array<double, kDof>& q)
{
    CJointPoint point;
    point.j1 = q[0];
    point.j2 = q[1];
    point.j3 = q[2];
    point.j4 = q[3];
    point.j5 = q[4];
    point.j6 = q[5];
    return point;
}

CDescartesPoint to_cart_point(const std::array<double, kDof>& pose)
{
    CDescartesPoint point;
    point.x = pose[0];
    point.y = pose[1];
    point.z = pose[2];
    point.rx = pose[3];
    point.ry = pose[4];
    point.rz = pose[5];
    return point;
}

std::array<double, kDof> copy_array6(const double* values)
{
    std::array<double, kDof> out{};
    for (std::size_t i = 0; i < kDof; ++i) {
        out[i] = values[i];
    }
    return out;
}

int parse_error_id(const std::string& response)
{
    static const std::regex pattern(R"(^\s*(-?\d+)\s*,)");
    std::smatch match;
    if (!std::regex_search(response, match, pattern)) {
        throw std::runtime_error("Could not parse Dobot response: " + response);
    }
    return std::stoi(match[1].str());
}

void raise_if_error(const std::string& response, const std::string& command)
{
    if (response.find("Not Tcp") != std::string::npos) {
        throw std::runtime_error(command + " failed: robot is not in TCP control mode: " + response);
    }
    const int error_id = parse_error_id(response);
    if (error_id != 0) {
        throw std::runtime_error(command + " failed with ErrorID " + std::to_string(error_id) + ": " + response);
    }
}

struct ArmState {
    long robot_mode = -1;
    long message_size = -1;
    unsigned char tool = 0;
    std::array<double, kDof> q_actual{};
    std::array<double, kDof> tcp_actual{};
};

class DobotArm {
public:
    DobotArm(std::string ip, int dashboard_port = kDashboardPort, int feedback_port = kFeedbackPort)
        : ip_(std::move(ip)), dashboard_port_(dashboard_port), feedback_port_(feedback_port)
    {
    }

    ~DobotArm()
    {
        close();
    }

    void connect()
    {
        if (connected_.load()) {
            return;
        }
        if (!dashboard_.Connect(ip_, static_cast<unsigned short>(dashboard_port_))) {
            throw std::runtime_error("Failed to connect dashboard " + ip_ + ":" + std::to_string(dashboard_port_));
        }
        if (!feedback_.Connect(ip_, static_cast<unsigned short>(feedback_port_))) {
            dashboard_.Disconnect();
            throw std::runtime_error("Failed to connect feedback " + ip_ + ":" + std::to_string(feedback_port_));
        }
        connected_.store(true);
    }

    void close() noexcept
    {
        if (!connected_.exchange(false)) {
            return;
        }
        try {
            dashboard_.Stop();
        } catch (...) {
        }
        try {
            feedback_.Disconnect();
        } catch (...) {
        }
        try {
            dashboard_.Disconnect();
        } catch (...) {
        }
    }

    bool connected() const
    {
        return connected_.load() && dashboard_.IsConnected() && feedback_.IsConnected();
    }

    std::string request_control()
    {
        auto response = dashboard_.RequestControl();
        raise_if_error(response, "RequestControl");
        return response;
    }

    std::string clear_error()
    {
        auto response = dashboard_.ClearError();
        raise_if_error(response, "ClearError");
        return response;
    }

    std::string enable_robot()
    {
        auto response = dashboard_.EnableRobot();
        raise_if_error(response, "EnableRobot");
        return response;
    }

    std::string disable_robot()
    {
        auto response = dashboard_.DisableRobot();
        raise_if_error(response, "DisableRobot");
        return response;
    }

    std::string stop()
    {
        auto response = dashboard_.Stop();
        raise_if_error(response, "Stop");
        return response;
    }

    std::string tool(int index)
    {
        auto response = dashboard_.Tool(index);
        raise_if_error(response, "Tool");
        return response;
    }

    std::string speed_factor(int ratio)
    {
        auto response = dashboard_.SpeedFactor(ratio);
        raise_if_error(response, "SpeedFactor");
        return response;
    }

    std::string vel_j(int ratio)
    {
        auto response = dashboard_.VelJ(ratio);
        raise_if_error(response, "VelJ");
        return response;
    }

    std::string vel_l(int ratio)
    {
        auto response = dashboard_.VelL(ratio);
        raise_if_error(response, "VelL");
        return response;
    }

    std::string acc_j(int ratio)
    {
        auto response = dashboard_.AccJ(ratio);
        raise_if_error(response, "AccJ");
        return response;
    }

    std::string acc_l(int ratio)
    {
        auto response = dashboard_.AccL(ratio);
        raise_if_error(response, "AccL");
        return response;
    }

    std::string servo_j(const std::vector<double>& joints_deg,
                        double t = 0.01,
                        double aheadtime = 50.0,
                        double gain = 500.0)
    {
        const auto target = vector_to_array6(joints_deg, "joints_deg");
        auto response = dashboard_.ServoJ(to_joint_point(target), t, aheadtime, gain);
        raise_if_error(response, "ServoJ");
        return response;
    }

    std::string servo_p(const std::vector<double>& pose_mm_deg)
    {
        const auto target = vector_to_array6(pose_mm_deg, "pose_mm_deg");
        auto response = dashboard_.ServoP(to_cart_point(target));
        raise_if_error(response, "ServoP");
        return response;
    }

    std::string move_j(const std::vector<double>& joints_deg)
    {
        const auto target = vector_to_array6(joints_deg, "joints_deg");
        auto response = dashboard_.MovJ(to_joint_point(target));
        raise_if_error(response, "MovJ");
        return response;
    }

    ArmState state() const
    {
        const CFeedbackData& data = feedback_.GetFeedbackData();
        ArmState out;
        out.robot_mode = static_cast<long>(data.RobotMode);
        out.message_size = static_cast<long>(data.MessageSize);
        out.tool = data.Tool;
        out.q_actual = copy_array6(data.QActual);
        out.tcp_actual = copy_array6(data.ToolVectorActual);
        return out;
    }

private:
    std::string ip_;
    int dashboard_port_;
    int feedback_port_;
    CDashboard dashboard_;
    CFeedback feedback_;
    std::atomic<bool> connected_{false};
};

class BiDobotNova5Cpp {
public:
    BiDobotNova5Cpp(std::string left_ip,
                    std::string right_ip,
                    int left_dashboard_port = kDashboardPort,
                    int left_feedback_port = kFeedbackPort,
                    int right_dashboard_port = kDashboardPort,
                    int right_feedback_port = kFeedbackPort)
        : left_(std::move(left_ip), left_dashboard_port, left_feedback_port),
          right_(std::move(right_ip), right_dashboard_port, right_feedback_port)
    {
    }

    ~BiDobotNova5Cpp()
    {
        close();
    }

    void connect()
    {
        py::gil_scoped_release release;
        auto left_future = std::async(std::launch::async, [this]() { left_.connect(); });
        auto right_future = std::async(std::launch::async, [this]() { right_.connect(); });
        left_future.get();
        right_future.get();
    }

    void close()
    {
        py::gil_scoped_release release;
        auto left_future = std::async(std::launch::async, [this]() { left_.close(); });
        auto right_future = std::async(std::launch::async, [this]() { right_.close(); });
        left_future.get();
        right_future.get();
    }

    bool connected() const
    {
        return left_.connected() && right_.connected();
    }

    void request_control()
    {
        parallel_void([this]() { left_.request_control(); }, [this]() { right_.request_control(); });
    }

    void clear_error()
    {
        parallel_void([this]() { left_.clear_error(); }, [this]() { right_.clear_error(); });
    }

    void enable_robot()
    {
        parallel_void([this]() { left_.enable_robot(); }, [this]() { right_.enable_robot(); });
    }

    void stop()
    {
        parallel_void([this]() { left_.stop(); }, [this]() { right_.stop(); });
    }

    void configure_tool(int left_tool, int right_tool)
    {
        parallel_void(
            [this, left_tool]() { left_.tool(left_tool); },
            [this, right_tool]() { right_.tool(right_tool); });
    }

    void configure_speed(int speed_ratio)
    {
        parallel_void(
            [this, speed_ratio]() {
                left_.speed_factor(speed_ratio);
                left_.vel_j(speed_ratio);
                left_.vel_l(speed_ratio);
                left_.acc_j(speed_ratio);
                left_.acc_l(speed_ratio);
            },
            [this, speed_ratio]() {
                right_.speed_factor(speed_ratio);
                right_.vel_j(speed_ratio);
                right_.vel_l(speed_ratio);
                right_.acc_j(speed_ratio);
                right_.acc_l(speed_ratio);
            });
    }

    void servo_j(const std::vector<double>& left_joints_deg,
                 const std::vector<double>& right_joints_deg,
                 double t = 1.0 / kDefaultCommandHz,
                 double aheadtime = 50.0,
                 double gain = 500.0)
    {
        py::gil_scoped_release release;
        parallel_void_no_gil(
            [this, &left_joints_deg, t, aheadtime, gain]() {
                left_.servo_j(left_joints_deg, t, aheadtime, gain);
            },
            [this, &right_joints_deg, t, aheadtime, gain]() {
                right_.servo_j(right_joints_deg, t, aheadtime, gain);
            });
    }

    void servo_p(const std::vector<double>& left_pose_mm_deg,
                 const std::vector<double>& right_pose_mm_deg)
    {
        py::gil_scoped_release release;
        parallel_void_no_gil(
            [this, &left_pose_mm_deg]() { left_.servo_p(left_pose_mm_deg); },
            [this, &right_pose_mm_deg]() { right_.servo_p(right_pose_mm_deg); });
    }

    void move_j(const std::vector<double>& left_joints_deg,
                const std::vector<double>& right_joints_deg)
    {
        py::gil_scoped_release release;
        parallel_void_no_gil(
            [this, &left_joints_deg]() { left_.move_j(left_joints_deg); },
            [this, &right_joints_deg]() { right_.move_j(right_joints_deg); });
    }

    py::dict state() const
    {
        const auto left_state = left_.state();
        const auto right_state = right_.state();
        py::dict out;
        out["left"] = state_to_dict(left_state);
        out["right"] = state_to_dict(right_state);
        return out;
    }

private:
    template <typename LeftFn, typename RightFn>
    void parallel_void(LeftFn left_fn, RightFn right_fn)
    {
        py::gil_scoped_release release;
        parallel_void_no_gil(left_fn, right_fn);
    }

    template <typename LeftFn, typename RightFn>
    void parallel_void_no_gil(LeftFn left_fn, RightFn right_fn)
    {
        auto left_future = std::async(std::launch::async, left_fn);
        auto right_future = std::async(std::launch::async, right_fn);
        left_future.get();
        right_future.get();
    }

    static py::dict state_to_dict(const ArmState& state)
    {
        py::dict out;
        out["robot_mode"] = state.robot_mode;
        out["message_size"] = state.message_size;
        out["tool"] = static_cast<int>(state.tool);
        out["q_actual"] = state.q_actual;
        out["tcp_actual"] = state.tcp_actual;
        return out;
    }

    DobotArm left_;
    DobotArm right_;
};

}  // namespace

PYBIND11_MODULE(dobot_nova5_cpp, m)
{
    m.doc() = "C++ Dobot Nova5 TCP backend for low-latency bimanual teleoperation";

    py::class_<DobotArm>(m, "DobotArm")
        .def(py::init<std::string, int, int>(),
             py::arg("ip"), py::arg("dashboard_port") = kDashboardPort,
             py::arg("feedback_port") = kFeedbackPort)
        .def("connect", &DobotArm::connect)
        .def("close", &DobotArm::close)
        .def("connected", &DobotArm::connected)
        .def("request_control", &DobotArm::request_control)
        .def("clear_error", &DobotArm::clear_error)
        .def("enable_robot", &DobotArm::enable_robot)
        .def("disable_robot", &DobotArm::disable_robot)
        .def("stop", &DobotArm::stop)
        .def("tool", &DobotArm::tool)
        .def("speed_factor", &DobotArm::speed_factor)
        .def("vel_j", &DobotArm::vel_j)
        .def("vel_l", &DobotArm::vel_l)
        .def("acc_j", &DobotArm::acc_j)
        .def("acc_l", &DobotArm::acc_l)
        .def("servo_j", &DobotArm::servo_j,
             py::arg("joints_deg"), py::arg("t") = 1.0 / kDefaultCommandHz,
             py::arg("aheadtime") = 50.0, py::arg("gain") = 500.0)
        .def("servo_p", &DobotArm::servo_p)
        .def("move_j", &DobotArm::move_j)
        .def("state", &DobotArm::state);

    py::class_<BiDobotNova5Cpp>(m, "BiDobotNova5Cpp")
        .def(py::init<std::string, std::string, int, int, int, int>(),
             py::arg("left_ip"), py::arg("right_ip"),
             py::arg("left_dashboard_port") = kDashboardPort,
             py::arg("left_feedback_port") = kFeedbackPort,
             py::arg("right_dashboard_port") = kDashboardPort,
             py::arg("right_feedback_port") = kFeedbackPort)
        .def("connect", &BiDobotNova5Cpp::connect)
        .def("close", &BiDobotNova5Cpp::close)
        .def("connected", &BiDobotNova5Cpp::connected)
        .def("request_control", &BiDobotNova5Cpp::request_control)
        .def("clear_error", &BiDobotNova5Cpp::clear_error)
        .def("enable_robot", &BiDobotNova5Cpp::enable_robot)
        .def("stop", &BiDobotNova5Cpp::stop)
        .def("configure_tool", &BiDobotNova5Cpp::configure_tool)
        .def("configure_speed", &BiDobotNova5Cpp::configure_speed)
        .def("servo_j", &BiDobotNova5Cpp::servo_j,
             py::arg("left_joints_deg"), py::arg("right_joints_deg"),
             py::arg("t") = 1.0 / kDefaultCommandHz,
             py::arg("aheadtime") = 50.0, py::arg("gain") = 500.0)
        .def("servo_p", &BiDobotNova5Cpp::servo_p)
        .def("move_j", &BiDobotNova5Cpp::move_j)
        .def("state", &BiDobotNova5Cpp::state);
}
