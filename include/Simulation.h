#pragma once
#include "Common.h"
#include "Grid.h"
#include "SwarmCoordinator.h"
#include "Logger.h"
#include <SFML/Graphics.hpp>
#include <map>

class Simulation {
public:
    Simulation();
    void run();

private:
    void initialize();
    void handleEvents(sf::RenderWindow& win);
    void render(sf::RenderWindow& win, float dt);

    // Draw layers
    void drawTopBar(sf::RenderWindow& win);
    void drawGrid(sf::RenderWindow& win);
    void drawMissions(sf::RenderWindow& win);
    void drawPaths(sf::RenderWindow& win);
    void drawDrones(sf::RenderWindow& win, float dt);
    void drawPanel(sf::RenderWindow& win);
    void drawLog(sf::RenderWindow& win);

    // Helpers
    sf::Vector2f cellCenter(Vec2i pos) const;
    sf::Color    droneColor(int id) const;
    void         text(sf::RenderWindow& win, const std::string& str,
                      float x, float y, unsigned size,
                      sf::Color col = sf::Color::White);

    // ── Data ──────────────────────────────────────────────────────────────
    Grid              grid;
    SwarmCoordinator  coord;
    Logger&           logger;

    sf::Font font;
    bool     fontLoaded = false;

    // Visual-position interpolation (render thread only, no mutex needed)
    std::map<int, Vec2f> visualPos;

    float simTime   = 0.f;
    bool  paused    = false;
};
