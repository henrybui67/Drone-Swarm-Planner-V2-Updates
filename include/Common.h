#pragma once

struct Vec2i {
    int x = 0, y = 0;
    bool operator==(const Vec2i& o) const { return x == o.x && y == o.y; }
    bool operator!=(const Vec2i& o) const { return !(*this == o); }
};

struct Vec2f {
    float x = 0.f, y = 0.f;
};

enum class CellType {
    EMPTY,
    OBSTACLE,
    BASE
};

enum class DroneState {
    IDLE,
    PLANNING,
    NAVIGATING,
    AVOIDING,
    RETURNING,
    CHARGING
};

// grid + window settings
constexpr int   GRID_W              = 40;
constexpr int   GRID_H              = 30;
constexpr int   CELL_SIZE           = 20;
constexpr int   NUM_DRONES          = 5;
constexpr int   NUM_OBSTACLES       = 90;
constexpr int   NUM_INITIAL_MISSIONS = 12;

constexpr float FUEL_MAX                  = 100.f;
constexpr float FUEL_LOW_THRESHOLD        = 28.f;
constexpr float FUEL_CONSUMPTION_PER_MOVE = 1.5f;
constexpr float FUEL_CHARGE_RATE          = 4.f;
constexpr float DRONE_UPDATE_MS           = 220.f;

constexpr int WIN_W      = 1120;
constexpr int WIN_H      = 700;
constexpr int GRID_OFF_X = 10;
constexpr int GRID_OFF_Y = 70;
constexpr int PANEL_X    = GRID_OFF_X + GRID_W * CELL_SIZE + 10;
