#pragma once
#include "Common.h"
#include "Drone.h"
#include <vector>
#include <map>
#include <mutex>
#include <memory>
#include <random>
#include <atomic>
#include <thread>

class Grid;
class Logger;

class SwarmCoordinator {
public:
    SwarmCoordinator(Grid& grid, Logger& logger);

    void addDrone(Vec2i startPos);
    void startAll();
    void stopAll();

    std::vector<std::shared_ptr<Drone>> getDrones() const;

    // called by drone threads - returns a snapshot so they don't need to hold our lock
    std::vector<Vec2i> getPositionsExcept(int droneId) const;
    bool               isCellOccupied(Vec2i pos, int exceptId) const;
    void               updatePosition(int droneId, Vec2i newPos);

    void completeMission(int missionId);
    void addRandomMission();

    struct MissionInfo {
        int   id;
        Vec2i target;
        bool  completed;
    };

    std::vector<MissionInfo> getMissions()         const;
    int                      totalMissions()       const;
    int                      completedMissions()   const;

private:
    void generateInitialMissions();
    void tryAssignMissions();
    void updateThread();

    Grid&   grid;
    Logger& logger;

    std::vector<std::shared_ptr<Drone>> drones;
    std::map<int, Vec2i>                positions; // position snapshot per drone

    std::vector<MissionInfo> missions;
    int nextMissionId = 0;
    int completedCnt  = 0;

    mutable std::mutex coordMtx;

    std::atomic<bool> running{false};
    std::thread       assignThread;

    std::mt19937 rng{std::random_device{}()};
};
