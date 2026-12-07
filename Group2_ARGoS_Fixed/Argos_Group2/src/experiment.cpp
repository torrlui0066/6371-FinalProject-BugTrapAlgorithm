#include "scene.hpp"
#include <argos3/core/control_interface/ci_controller.h>
#include <argos3/core/simulator/entity/floor_entity.h>
#include <argos3/core/simulator/loop_functions.h>
#include <argos3/core/simulator/space/space.h>
#include <argos3/core/utility/configuration/argos_configuration.h>
#include <argos3/core/utility/logging/argos_log.h>
#include <argos3/plugins/robots/generic/control_interface/ci_differential_steering_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_positioning_sensor.h>
#include <cstdlib>
#include <fstream>

using namespace argos;
using namespace foraging;

namespace {
Team robots;

int setting(const char* name, int fallback) {
    const char* value = std::getenv(name);
    return value ? std::stoi(value) : fallback;
}

bool near(const CVector2& p, Point q, double radius) {
    const double x = p.GetX() - q.x;
    const double y = p.GetY() - q.y;
    return x * x + y * y < radius * radius;
}

void bind_agent(size_t idx, CCI_DifferentialSteeringActuator* w, CCI_PositioningSensor* p) {
    robots[idx].wheels_act = w;
    robots[idx].pos_sensor = p;
}
}  // namespace

class CGroupDrive : public CCI_Controller {
    CCI_DifferentialSteeringActuator* wheels = nullptr;
    CCI_PositioningSensor* pose = nullptr;
    size_t index = 0;

public:
    void Init(TConfigurationNode&) override {
        index = std::stoul(GetId().substr(2));
        if (index >= robots.size()) {
            THROW_ARGOSEXCEPTION("Invalid e-puck id " << GetId());
        }
        wheels = GetActuator<CCI_DifferentialSteeringActuator>("differential_steering");
        pose = GetSensor<CCI_PositioningSensor>("positioning");
        bind_agent(index, wheels, pose);
    }

    void ControlStep() override {
        auto& robot = robots[index];
        bind_agent(index, wheels, pose);
        robot.update_pose();
        robot.ready = true;
        robot.drive();
    }

    void Reset() override {
        robots[index] = Agent{};
        bind_agent(index, wheels, pose);
        if (wheels != nullptr) {
            wheels->SetLinearVelocity(0.0, 0.0);
        }
    }
};
REGISTER_CONTROLLER(CGroupDrive, "group2_drive")

class CGroupLoop : public CLoopFunctions {
    std::string layout;
    int seed = 7;
    int limit = 12000;
    int lastStep = -1;
    int heldTicks = 0;
    Planner worker;
    State state;
    std::ofstream log;
    std::array<Point, num_robots> shown{};

    void restart() {
        state = State{};
        for (size_t i = 0; i < robots.size(); ++i) {
            auto* w = robots[i].wheels_act;
            auto* p = robots[i].pos_sensor;
            robots[i] = Agent{};
            bind_agent(i, w, p);
            shown[i] = starts[i];
        }
        lastStep = -1;
        heldTicks = 0;
        log.close();
        log.clear();
        log.open("results/argos_" + layout + "_" + std::to_string(seed) + "_" + std::to_string(limit) + ".csv");
        if (!log) {
            THROW_ARGOSEXCEPTION("Cannot open log. Run from the project root with results/ present");
        }
        log << "step,physics_tick,delivered,uploads,ground_mask,carrying_mask";
        for (size_t i = 1; i <= robots.size(); ++i) {
            log << ",x" << i << ",y" << i;
        }
        log << "\n";
        worker.start(layout, seed, limit);
    }

public:
    void Init(TConfigurationNode& config) override {
        GetNodeAttribute(config, "layout", layout);
        seed = setting("GROUP2_SEED", 7);
        limit = setting("GROUP2_STEPS", 12000);
        if (limit <= 0) {
            THROW_ARGOSEXCEPTION("GROUP2_STEPS must be positive");
        }
        restart();
    }

    void Reset() override {
        restart();
    }

    void Destroy() override {
        worker.closeWorker();
        log.close();
    }

    bool IsExperimentFinished() override {
        return state.finished;
    }

    void PostStep() override {
        if (state.finished) return;
        for (size_t i = 0; i < robots.size(); ++i) {
            const auto& bot = robots[i];
            if (!bot.ready || !bot.path.empty()) {
                ++heldTicks;
                if (heldTicks % 750 == 0 || heldTicks > 3900) {
                    if (!bot.path.empty()) {
                        LOGERR << "[STALL] step=" << state.step
                               << " held=" << heldTicks
                               << " bot=" << i
                               << " pos=(" << bot.position.x << "," << bot.position.y << ")"
                               << " target=(" << bot.path.front().x << "," << bot.path.front().y << ")"
                               << " rem=" << bot.path.size() << std::endl;
                    } else {
                        LOGERR << "[STALL] step=" << state.step
                               << " held=" << heldTicks
                               << " bot=" << i
                               << " ready=" << bot.ready << std::endl;
                    }
                }
                if (heldTicks > 3900) {
                    THROW_ARGOSEXCEPTION("Movement timeout after grid step " << state.step);
                }
                return;
            }
        }
        heldTicks = 0;
        const int previous = state.delivered;
        state = worker.next(robots);
        if (state.step == lastStep) return;
        lastStep = state.step;
        log << state.step << ',' << GetSpace().GetSimulationClock() << ',' << state.delivered << ','
            << state.uploads << ',' << state.ground << ',' << state.carrying;
        for (size_t i = 0; i < robots.size(); ++i) {
            shown[i] = robots[i].position;
            log << ',' << shown[i].x << ',' << shown[i].y;
        }
        log << std::endl;
        GetSpace().GetFloorEntity().SetChanged();
        if (previous != state.delivered || state.finished || state.step % 100 == 0) {
            LOG << "Step " << state.step << " | delivered " << state.delivered << "/15 | uploads " << state.uploads << std::endl;
        }
    }

    CColor GetFloorColor(const CVector2& p) override {
        for (size_t i = 0; i < shown.size(); ++i) {
            if (near(p, shown[i], 0.33)) {
                return (state.carrying & (1 << i)) ? CColor(248, 167, 34) : CColor(28, 165, 104);
            }
        }
        for (int i = 0; i < 15; ++i) {
            if ((state.ground & (1 << i)) && near(p, minerals[i], 0.31)) {
                return CColor::BLACK;
            }
            if (i < state.delivered) {
                const double angle = i * 6.283185307 / 15;
                Point stored{base.x + 1.46 * std::cos(angle), base.y + 1.46 * std::sin(angle)};
                if (near(p, stored, 0.21)) {
                    return CColor::BLACK;
                }
            }
        }
        return near(p, base, 2.0) ? CColor(229, 72, 65) : CColor(245, 246, 242);
    }
};
REGISTER_LOOP_FUNCTIONS(CGroupLoop, "group2_loop")
