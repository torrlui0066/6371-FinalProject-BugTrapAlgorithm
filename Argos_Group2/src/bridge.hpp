#pragma once

#include <argos3/core/control_interface/ci_controller.h>
#include <argos3/core/utility/math/angles.h>
#include <argos3/core/utility/math/vector2.h>
#include <argos3/plugins/robots/generic/control_interface/ci_differential_steering_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_positioning_sensor.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace foraging {

inline constexpr int num_robots = 20;

struct Point {
    double x{};
    double y{};
};

struct State {
    int step{0};
    int delivered{0};
    int uploads{0};
    long long ground{0};
    long long carrying{0};
    bool finished{false};
};

inline double wrap_angle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

struct Agent {
    argos::CCI_DifferentialSteeringActuator* wheels_act{nullptr};
    argos::CCI_PositioningSensor* pos_sensor{nullptr};
    Point position{};
    double yaw{0.0};
    bool ready{false};
    std::deque<Point> path{};
    Point last_check_pos{};
    int stuck_ticks{0};
    int waypoint_ticks{0};
    bool has_check_pos{false};

    void update_pose() {
        if (pos_sensor != nullptr) {
            const auto& reading = pos_sensor->GetReading();
            position = Point{reading.Position.GetX(), reading.Position.GetY()};
            argos::CRadians z_angle, y_angle, x_angle;
            reading.Orientation.ToEulerAngles(z_angle, y_angle, x_angle);
            yaw = wrap_angle(z_angle.SignedNormalize().GetValue());
        }
    }

    std::pair<double, double> wheels() {
        update_pose();
        while (!path.empty()) {
            const Point target = path.front();
            const double dx = target.x - position.x;
            const double dy = target.y - position.y;
            const double dist = std::hypot(dx, dy);

            if (dist < 0.05) {
                path.pop_front();
                stuck_ticks = 0;
                waypoint_ticks = 0;
                has_check_pos = false;
                continue;
            }

            ++waypoint_ticks;
            if (waypoint_ticks >= 900) {
                path.pop_front();
                stuck_ticks = 0;
                waypoint_ticks = 0;
                has_check_pos = false;
                continue;
            }

            if (!has_check_pos) {
                last_check_pos = position;
                has_check_pos = true;
                stuck_ticks = 0;
            } else {
                ++stuck_ticks;
                if (stuck_ticks >= 150) {
                    const double moved = std::hypot(
                        position.x - last_check_pos.x,
                        position.y - last_check_pos.y
                    );
                    last_check_pos = position;
                    stuck_ticks = 0;
                    if (moved < 0.04) {
                        path.pop_front();
                        waypoint_ticks = 0;
                        has_check_pos = false;
                        continue;
                    }
                }
            }

            const double desired_yaw = std::atan2(dy, dx);
            const double diff = wrap_angle(desired_yaw - yaw);

            const double turn = std::max(-3.0, std::min(3.0, 4.5 * diff));
            const double max_speed = std::min(8.0, 16.0 * dist + 1.5);
            const double speed = (std::abs(diff) < 0.20)
                ? std::min(max_speed, 220.0 * dist)
                : std::min(2.8, 70.0 * dist);

            const double left = std::max(-10.0, std::min(10.0, speed - turn));
            const double right = std::max(-10.0, std::min(10.0, speed + turn));
            return {left, right};
        }

        stuck_ticks = 0;
        waypoint_ticks = 0;
        has_check_pos = false;
        return {0.0, 0.0};
    }

    bool drive() {
        const auto [left, right] = wheels();
        if (wheels_act != nullptr) {
            wheels_act->SetLinearVelocity(left, right);
        }
        return !path.empty();
    }
};

using Team = std::array<Agent, num_robots>;

class Planner {
public:
    Planner() = default;

    ~Planner() {
        closeWorker();
    }

    void start(const std::string& layout, int seed, int step_limit) {
        closeWorker();

        int to_child[2]{-1, -1};
        int from_child[2]{-1, -1};
        if (pipe(to_child) != 0 || pipe(from_child) != 0) {
            throw std::runtime_error("Failed to create planner IPC pipes");
        }

        pid_ = fork();
        if (pid_ < 0) {
            close(to_child[0]);
            close(to_child[1]);
            close(from_child[0]);
            close(from_child[1]);
            throw std::runtime_error("Failed to fork planner process");
        }

        if (pid_ == 0) {
            dup2(to_child[0], STDIN_FILENO);
            dup2(from_child[1], STDOUT_FILENO);
            close(to_child[0]);
            close(to_child[1]);
            close(from_child[0]);
            close(from_child[1]);

            const std::string seed_str = std::to_string(seed);
            const std::string limit_str = std::to_string(step_limit);
            execlp(
                "python3",
                "python3",
                "planner/service.py",
                layout.c_str(),
                seed_str.c_str(),
                limit_str.c_str(),
                static_cast<char*>(nullptr)
            );
            _exit(127);
        }

        close(to_child[0]);
        close(from_child[1]);
        write_fd_ = to_child[1];
        read_fd_ = from_child[0];
        read_buf_.clear();
    }

    State next(Team& robots) {
        for (auto& bot : robots) {
            bot.update_pose();
        }

        std::ostringstream out;
        for (int i = 0; i < num_robots; ++i) {
            if (i > 0) out << ' ';
            out << robots[i].position.x << ' ' << robots[i].position.y;
        }
        out << '\n';
        const std::string line = out.str();
        write_all(write_fd_, line.data(), line.size());

        std::string reply;
        State state{};
        if (!read_line(reply)) {
            state.finished = true;
            return state;
        }

        std::istringstream iss(reply);
        int count = 0;
        if (!(iss >> state.step >> state.delivered >> state.uploads >> state.ground >> state.carrying >> count)) {
            state.finished = true;
            return state;
        }

        if (count < 0) {
            state.finished = true;
            return state;
        }

        for (int b = 0; b < count; ++b) {
            int robot_id = -1;
            int n_points = 0;
            if (!(iss >> robot_id >> n_points)) {
                state.finished = true;
                return state;
            }
            std::deque<Point> route;
            for (int k = 0; k < n_points; ++k) {
                Point pt{};
                if (!(iss >> pt.x >> pt.y)) {
                    state.finished = true;
                    return state;
                }
                route.push_back(pt);
            }
            if (robot_id >= 0 && robot_id < num_robots) {
                robots[robot_id].path = std::move(route);
            }
        }

        return state;
    }

    void closeWorker() {
        if (write_fd_ >= 0) {
            close(write_fd_);
            write_fd_ = -1;
        }
        if (read_fd_ >= 0) {
            close(read_fd_);
            read_fd_ = -1;
        }
        if (pid_ > 0) {
            int status = 0;
            waitpid(pid_, &status, WNOHANG);
            pid_ = -1;
        }
    }

private:
    pid_t pid_{-1};
    int write_fd_{-1};
    int read_fd_{-1};
    std::string read_buf_{};

    static void write_all(int fd, const char* data, size_t len) {
        size_t sent = 0;
        while (sent < len) {
            const ssize_t n = write(fd, data + sent, len - sent);
            if (n <= 0) {
                throw std::runtime_error("Failed writing poses to planner");
            }
            sent += static_cast<size_t>(n);
        }
    }

    bool read_line(std::string& out_line) {
        while (true) {
            const auto pos = read_buf_.find('\n');
            if (pos != std::string::npos) {
                out_line = read_buf_.substr(0, pos);
                read_buf_.erase(0, pos + 1);
                return true;
            }
            char buf[4096];
            const ssize_t n = read(read_fd_, buf, sizeof(buf));
            if (n > 0) {
                read_buf_.append(buf, static_cast<size_t>(n));
            } else if (n == 0) {
                if (!read_buf_.empty()) {
                    out_line = std::move(read_buf_);
                    read_buf_.clear();
                    return true;
                }
                return false;
            } else {
                return false;
            }
        }
    }
};

}  // namespace foraging
