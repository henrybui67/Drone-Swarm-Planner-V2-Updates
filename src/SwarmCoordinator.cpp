#include "SwarmCoordinator.h"
#include "Grid.h"
#include "Logger.h"
#include <algorithm>
#include <chrono>

using namespace std::chrono_literals;

SwarmCoordinator::SwarmCoordinator(Grid& grid, Logger& logger)
    : grid(grid), logger(logger)
{}

void SwarmCoordinator::addDrone(Vec2i startPos) {
    std::lock_guard<std::mutex> lk(coordMtx);
    int id = (int)drones.size();
    auto d = std::make_shared<Drone>(id, startPos, grid, *this, logger);
    drones.push_back(d);
    positions[id] = startPos;
}

void SwarmCoordinator::startAll() {
    generateInitialMissions();
    for (auto& d : drones) d->start();

    running      = true;
    assignThread = std::thread(&SwarmCoordinator::updateThread, this);
}

void SwarmCoordinator::stopAll() {
    running = false;
    if (assignThread.joinable()) assignThread.join();
    for (auto& d : drones) d->stop();
}

std::vector<std::shared_ptr<Drone>> SwarmCoordinator::getDrones() const {
    std::lock_guard<std::mutex> lk(coordMtx);
    return drones;
}

std::vector<Vec2i> SwarmCoordinator::getPositionsExcept(int droneId) const {
    std::lock_guard<std::mutex> lk(coordMtx);
    std::vector<Vec2i> result;
    for (auto& [id, pos] : positions)
        if (id != droneId) result.push_back(pos);
    return result;
}

bool SwarmCoordinator::isCellOccupied(Vec2i pos, int exceptId) const {
    std::lock_guard<std::mutex> lk(coordMtx);
    for (auto& [id, p] : positions)
        if (id != exceptId && p == pos) return true;
    return false;
}

void SwarmCoordinator::updatePosition(int droneId, Vec2i newPos) {
    std::lock_guard<std::mutex> lk(coordMtx);
    positions[droneId] = newPos;
}

void SwarmCoordinator::completeMission(int missionId) {
    std::lock_guard<std::mutex> lk(coordMtx);
    for (auto& m : missions) {
        if (m.id == missionId && !m.completed) {
            m.completed = true;
            ++completedCnt;
            logger.log("mission " + std::to_string(missionId) + " done");
            break;
        }
    }
}

void SwarmCoordinator::addRandomMission() {
    std::uniform_int_distribution<int> dx(8, GRID_W - 2);
    std::uniform_int_distribution<int> dy(0, GRID_H - 3);

    // collect taken targets so we don't spawn duplicates
    std::vector<Vec2i> taken;
    {
        std::lock_guard<std::mutex> lk(coordMtx);
        for (auto& m : missions)
            if (!m.completed) taken.push_back(m.target);
    }

    Vec2i target{};
    bool  found    = false;
    int   attempts = 0;
    while (!found && attempts < 200) {
        target  = {dx(rng), dy(rng)};
        bool dup = std::any_of(taken.begin(), taken.end(),
                               [&](Vec2i t){ return t == target; });
        if (grid.isWalkable(target) && !dup) found = true;
        ++attempts;
    }

    if (found) {
        std::lock_guard<std::mutex> lk(coordMtx);
        missions.push_back({nextMissionId++, target, false});
        logger.log("new mission " + std::to_string(nextMissionId - 1) +
                   " at (" + std::to_string(target.x) + "," +
                   std::to_string(target.y) + ")");
    }
}

void SwarmCoordinator::generateInitialMissions() {
    for (int i = 0; i < NUM_INITIAL_MISSIONS; ++i)
        addRandomMission();
}

std::vector<SwarmCoordinator::MissionInfo> SwarmCoordinator::getMissions() const {
    std::lock_guard<std::mutex> lk(coordMtx);
    return missions;
}

int SwarmCoordinator::totalMissions() const {
    std::lock_guard<std::mutex> lk(coordMtx);
    return (int)missions.size();
}

int SwarmCoordinator::completedMissions() const {
    std::lock_guard<std::mutex> lk(coordMtx);
    return completedCnt;
}

void SwarmCoordinator::updateThread() {
    while (running) {
        std::this_thread::sleep_for(300ms);
        tryAssignMissions();
    }
}

void SwarmCoordinator::tryAssignMissions() {
    std::vector<MissionInfo*> pending;
    std::vector<std::shared_ptr<Drone>> available;

    {
        std::lock_guard<std::mutex> lk(coordMtx);
        for (auto& m : missions) {
            if (m.completed) continue;
            bool taken = false;
            for (auto& d : drones)
                if (d->hasMission() && d->getMissionTarget() == m.target) {
                    taken = true; break;
                }
            if (!taken) pending.push_back(&m);
        }
        for (auto& d : drones)
            if (d->isAvailable()) available.push_back(d);
    }

    size_t i = 0;
    for (auto* m : pending) {
        if (i >= available.size()) break;
        available[i]->assignMission({m->id, m->target});
        ++i;
    }

    // keep the pool alive - always have a few missions queued up
    int active = 0;
    {
        std::lock_guard<std::mutex> lk(coordMtx);
        for (auto& m : missions) if (!m.completed) ++active;
    }
    if (active < 5) addRandomMission();
}
