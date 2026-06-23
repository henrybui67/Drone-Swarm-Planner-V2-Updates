#include "Drone.h"
#include "Grid.h"
#include "AStar.h"
#include "SwarmCoordinator.h"
#include "Logger.h"
#include <algorithm>

using namespace std::chrono_literals;

Drone::Drone(int id, Vec2i startPos, Grid& grid,
             SwarmCoordinator& coord, Logger& logger)
    : id(id), basePos(startPos), position(startPos),
      grid(grid), coord(coord), logger(logger),
      lastTick(Clock::now())
{}

Drone::~Drone() { stop(); }

void Drone::start() {
    running = true;
    thread  = std::thread(&Drone::loop, this);
}

void Drone::stop() {
    running = false;
    if (thread.joinable()) thread.join();
}

Vec2i Drone::getPosition() const {
    std::lock_guard<std::mutex> lk(mtx);
    return position;
}

DroneState Drone::getState() const {
    std::lock_guard<std::mutex> lk(mtx);
    return state;
}

float Drone::getFuel() const {
    std::lock_guard<std::mutex> lk(mtx);
    return fuel;
}

std::vector<Vec2i> Drone::getPath() const {
    std::lock_guard<std::mutex> lk(mtx);
    return path;
}

bool Drone::hasMission() const {
    std::lock_guard<std::mutex> lk(mtx);
    return mission.has_value();
}

Vec2i Drone::getMissionTarget() const {
    std::lock_guard<std::mutex> lk(mtx);
    return mission ? mission->target : Vec2i{-1, -1};
}

std::string Drone::stateLabel() const {
    std::lock_guard<std::mutex> lk(mtx);
    switch (state) {
        case DroneState::IDLE:       return "IDLE";
        case DroneState::PLANNING:   return "PLAN";
        case DroneState::NAVIGATING: return "NAV";
        case DroneState::AVOIDING:   return "AVOID";
        case DroneState::RETURNING:  return "RTB";
        case DroneState::CHARGING:   return "CHRG";
    }
    return "?";
}

bool Drone::isAvailable() const {
    std::lock_guard<std::mutex> lk(mtx);
    return state == DroneState::IDLE && !mission;
}

void Drone::assignMission(const Mission& m) {
    std::lock_guard<std::mutex> lk(mtx);
    if (state == DroneState::IDLE && !mission) {
        mission = m;
        state   = DroneState::PLANNING;
        logger.log(id, "assigned mission " + std::to_string(m.id) +
                   " -> (" + std::to_string(m.target.x) + "," +
                   std::to_string(m.target.y) + ")");
    }
}

void Drone::loop() {
    while (running) {
        auto  now       = Clock::now();
        float elapsedMs = std::chrono::duration<float, std::milli>(now - lastTick).count();

        if (elapsedMs >= DRONE_UPDATE_MS) {
            lastTick = now;
            tick();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void Drone::tick() {
    std::lock_guard<std::mutex> lk(mtx);

    if (state == DroneState::CHARGING) {
        stepCharge();
        return;
    }

    if (state == DroneState::RETURNING) {
        stepReturn();
        return;
    }

    // return to base if fuel is getting low
    if (fuel <= FUEL_LOW_THRESHOLD && state != DroneState::IDLE) {
        logger.log(id, "low fuel - heading back");
        state    = DroneState::RETURNING;
        path.clear();
        pathIdx  = 0;
        stuckCnt = 0;
        return;
    }

    switch (state) {
    case DroneState::IDLE:
        break;
    case DroneState::PLANNING:
    case DroneState::AVOIDING:
        planPath();
        break;
    case DroneState::NAVIGATING:
        stepNavigate();
        break;
    default:
        break;
    }
}

void Drone::planPath() {
    Vec2i goal = mission ? mission->target : basePos;

    // grab other drone positions before running A* - no deadlock risk since
    // coord never holds our mutex
    std::vector<Vec2i> others = coord.getPositionsExcept(id);
    auto newPath = AStar::findPath(grid, position, goal, others);

    if (!newPath.empty()) {
        path     = std::move(newPath);
        pathIdx  = 1; // skip start cell
        stuckCnt = 0;
        state    = DroneState::NAVIGATING;
        logger.log(id, "path found (" + std::to_string(path.size()) + " steps)");
    } else {
        ++stuckCnt;
        if (stuckCnt >= 5) {
            logger.log(id, "couldn't find path, dropping mission");
            mission.reset();
            state    = DroneState::IDLE;
            stuckCnt = 0;
        }
    }
}

void Drone::stepNavigate() {
    if (pathIdx >= (int)path.size()) {
        if (mission) {
            logger.log(id, "mission " + std::to_string(mission->id) + " complete");
            coord.completeMission(mission->id);
            mission.reset();
        }
        state    = DroneState::IDLE;
        path.clear();
        pathIdx  = 0;
        stuckCnt = 0;
        return;
    }

    Vec2i next     = path[pathIdx];
    bool  occupied = coord.isCellOccupied(next, id);

    if (!occupied) {
        position = next;
        coord.updatePosition(id, position);
        fuel -= FUEL_CONSUMPTION_PER_MOVE;
        ++pathIdx;
        stuckCnt = 0;
    } else {
        ++stuckCnt;
        if (stuckCnt >= 3) {
            state    = DroneState::AVOIDING;
            stuckCnt = 0;
            logger.log(id, "path blocked - replanning");
        }
    }
}

void Drone::stepReturn() {
    if (position == basePos) {
        state    = DroneState::CHARGING;
        path.clear();
        pathIdx  = 0;
        logger.log(id, "at base, charging");
        return;
    }

    if (path.empty() || pathIdx >= (int)path.size()) {
        std::vector<Vec2i> others = coord.getPositionsExcept(id);
        auto newPath = AStar::findPath(grid, position, basePos, others);
        if (!newPath.empty()) {
            path    = std::move(newPath);
            pathIdx = 1;
        }
        return; // wait a tick if no path
    }

    Vec2i next = path[pathIdx];
    if (!coord.isCellOccupied(next, id)) {
        position = next;
        coord.updatePosition(id, position);
        fuel -= FUEL_CONSUMPTION_PER_MOVE;
        ++pathIdx;
    }
}

void Drone::stepCharge() {
    fuel = std::min(FUEL_MAX, fuel + FUEL_CHARGE_RATE);
    if (fuel >= FUEL_MAX) {
        fuel  = FUEL_MAX;
        state = DroneState::IDLE;
        logger.log(id, "fully charged, ready");
    }
}
