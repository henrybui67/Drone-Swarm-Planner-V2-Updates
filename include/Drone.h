#pragma once
#include "Common.h"
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <optional>
#include <chrono>
#include <string>

class Grid;
class SwarmCoordinator;
class Logger;

struct Mission {
    int   id     = -1;
    Vec2i target = {};
};

class Drone {
public:
    Drone(int id, Vec2i startPos, Grid& grid,
          SwarmCoordinator& coord, Logger& logger);
    ~Drone();

    void start();
    void stop();

    // getters called from render thread - all lock briefly
    Vec2i      getPosition()      const;
    DroneState getState()         const;
    float      getFuel()          const;
    int        getId()            const { return id; }
    std::vector<Vec2i> getPath()  const;
    bool       hasMission()       const;
    Vec2i      getMissionTarget() const;
    std::string stateLabel()      const;

    void assignMission(const Mission& m);
    bool isAvailable() const;

private:
    void loop();
    void tick();

    void planPath();
    void stepNavigate();
    void stepReturn();
    void stepCharge();

    int   id;
    Vec2i basePos;

    Vec2i      position;
    DroneState state  = DroneState::IDLE;
    float      fuel   = FUEL_MAX;

    std::vector<Vec2i>     path;
    int                    pathIdx  = 0;
    int                    stuckCnt = 0;

    std::optional<Mission> mission;

    Grid&             grid;
    SwarmCoordinator& coord;
    Logger&           logger;

    mutable std::mutex  mtx;
    std::atomic<bool>   running{false};
    std::thread         thread;

    using Clock = std::chrono::steady_clock;
    Clock::time_point lastTick;
};
