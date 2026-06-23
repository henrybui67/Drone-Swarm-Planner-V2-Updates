#include "Simulation.h"
#include <cmath>
#include <sstream>
#include <iomanip>

// one color per drone (0-4)
static const sf::Color PALETTE[5] = {
    sf::Color( 99, 149, 237),
    sf::Color(255,  99,  71),
    sf::Color( 50, 205,  50),
    sf::Color(255, 165,   0),
    sf::Color(180, 112, 219),
};

static const sf::Color BG         {18,  18,  38};
static const sf::Color GRID_CELL  {32,  32,  55};
static const sf::Color COL_OBSTACLE{75,  75,  95};
static const sf::Color COL_BASE   { 0, 180,  80};
static const sf::Color COL_TARGET {255, 210,   0};
static const sf::Color PANEL_BG   {24,  24,  45};
static const sf::Color LOG_BG     {14,  14,  30};

Simulation::Simulation()
    : coord(grid, Logger::get()), logger(Logger::get())
{}

void Simulation::run() {
    sf::RenderWindow win(
        sf::VideoMode(WIN_W, WIN_H),
        "Autonomous Swarm Drone Simulator",
        sf::Style::Titlebar | sf::Style::Close);
    win.setFramerateLimit(60);

    initialize();

    sf::Clock clock;
    while (win.isOpen()) {
        float dt = clock.restart().asSeconds();
        handleEvents(win);
        if (!paused) simTime += dt;
        render(win, dt);
    }

    coord.stopAll();
}

void Simulation::initialize() {
    // try a few common font paths - text just won't render if none found
    fontLoaded =
        font.loadFromFile("C:/Windows/Fonts/consola.ttf") ||
        font.loadFromFile("C:/Windows/Fonts/cour.ttf")    ||
        font.loadFromFile("C:/Windows/Fonts/arial.ttf")   ||
        font.loadFromFile("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf");

    if (!fontLoaded)
        logger.log("WARNING: no font loaded, text disabled");

    // keep the bottom-left base zone clear of obstacles
    std::vector<Vec2i> reserved;
    for (int x = 0; x <= 8; ++x)
        for (int y = 22; y < GRID_H; ++y)
            reserved.push_back({x, y});

    grid.generateObstacles(NUM_OBSTACLES, reserved);

    for (int i = 0; i < NUM_DRONES; ++i)
        grid.setCell({1 + i, GRID_H - 2}, CellType::BASE);

    for (int i = 0; i < NUM_DRONES; ++i) {
        Vec2i pos{1 + i, GRID_H - 2};
        coord.addDrone(pos);
        visualPos[i] = {
            (float)(GRID_OFF_X + pos.x * CELL_SIZE + CELL_SIZE / 2),
            (float)(GRID_OFF_Y + pos.y * CELL_SIZE + CELL_SIZE / 2)
        };
    }

    coord.startAll();
    logger.log("sim started with " + std::to_string(NUM_DRONES) + " drones");
}

void Simulation::handleEvents(sf::RenderWindow& win) {
    sf::Event ev;
    while (win.pollEvent(ev)) {
        if (ev.type == sf::Event::Closed) win.close();
        if (ev.type == sf::Event::KeyPressed) {
            if (ev.key.code == sf::Keyboard::Escape) win.close();
            if (ev.key.code == sf::Keyboard::Space)  paused = !paused;
        }
    }
}

void Simulation::render(sf::RenderWindow& win, float dt) {
    win.clear(BG);
    drawGrid(win);
    drawMissions(win);
    drawPaths(win);
    drawDrones(win, dt);
    drawTopBar(win);
    drawPanel(win);
    drawLog(win);
    win.display();
}

void Simulation::drawTopBar(sf::RenderWindow& win) {
    sf::RectangleShape bar({(float)WIN_W, (float)(GRID_OFF_Y - 2)});
    bar.setFillColor(PANEL_BG);
    win.draw(bar);

    text(win, "AUTONOMOUS SWARM DRONE SIMULATOR", 14, 8, 16, sf::Color(180, 220, 255));

    std::ostringstream ss;
    ss << "T=" << std::fixed << std::setprecision(1) << simTime << "s";
    text(win, ss.str(), 480, 8, 14, sf::Color(200, 200, 200));

    int comp  = coord.completedMissions();
    int total = coord.totalMissions();
    text(win, "MISSIONS " + std::to_string(comp) + "/" + std::to_string(total),
         620, 8, 14, COL_TARGET);

    if (paused)
        text(win, "[ PAUSED ]", 820, 8, 15, sf::Color(255, 80, 80));

    text(win, "SPACE=pause  ESC=quit", 900, 46, 11, sf::Color(120, 120, 150));
}

void Simulation::drawGrid(sf::RenderWindow& win) {
    sf::RectangleShape cell({(float)(CELL_SIZE - 1), (float)(CELL_SIZE - 1)});

    for (int y = 0; y < GRID_H; ++y) {
        for (int x = 0; x < GRID_W; ++x) {
            CellType ct = grid.getCell({x, y});
            if      (ct == CellType::OBSTACLE) cell.setFillColor(COL_OBSTACLE);
            else if (ct == CellType::BASE)     cell.setFillColor(COL_BASE);
            else                               cell.setFillColor(GRID_CELL);

            cell.setPosition(
                (float)(GRID_OFF_X + x * CELL_SIZE),
                (float)(GRID_OFF_Y + y * CELL_SIZE));
            win.draw(cell);
        }
    }

    text(win, "BASE",
         GRID_OFF_X + 1 * CELL_SIZE + 2,
         GRID_OFF_Y + (GRID_H - 2) * CELL_SIZE + 4,
         9, sf::Color(0, 60, 30));
}

void Simulation::drawMissions(sf::RenderWindow& win) {
    float pulse = 0.5f + 0.5f * std::sin(simTime * 4.f);
    sf::CircleShape dot(5.f);
    dot.setOrigin(5.f, 5.f);

    sf::RectangleShape hbar({10.f, 2.f}), vbar({2.f, 10.f});
    hbar.setOrigin(5.f, 1.f);
    vbar.setOrigin(1.f, 5.f);

    for (auto& m : coord.getMissions()) {
        if (m.completed) continue;
        sf::Color col = COL_TARGET;
        col.a = (sf::Uint8)(160 + 95 * pulse);
        dot.setFillColor(col);
        hbar.setFillColor(col);
        vbar.setFillColor(col);

        auto c = cellCenter(m.target);
        dot.setPosition(c);  win.draw(dot);
        hbar.setPosition(c); win.draw(hbar);
        vbar.setPosition(c); win.draw(vbar);
    }
}

void Simulation::drawPaths(sf::RenderWindow& win) {
    sf::CircleShape dot(2.5f);
    dot.setOrigin(2.5f, 2.5f);

    for (auto& d : coord.getDrones()) {
        sf::Color col = droneColor(d->getId());
        col.a = 100;
        dot.setFillColor(col);
        for (auto& p : d->getPath()) {
            dot.setPosition(cellCenter(p));
            win.draw(dot);
        }
    }
}

void Simulation::drawDrones(sf::RenderWindow& win, float dt) {
    sf::CircleShape body(8.f);
    body.setOrigin(8.f, 8.f);

    sf::RectangleShape fuelBg({16.f, 3.f}), fuelBar({0.f, 3.f});
    fuelBg.setOrigin(8.f, 0.f);
    fuelBar.setOrigin(8.f, 0.f);
    fuelBg.setFillColor(sf::Color(60, 60, 60));

    for (auto& d : coord.getDrones()) {
        int   id  = d->getId();
        Vec2i pos = d->getPosition();
        float f   = d->getFuel();

        // lerp visual position toward the logical grid position
        auto& vp = visualPos[id];
        float tx = (float)(GRID_OFF_X + pos.x * CELL_SIZE + CELL_SIZE / 2);
        float ty = (float)(GRID_OFF_Y + pos.y * CELL_SIZE + CELL_SIZE / 2);
        float k  = 1.f - std::pow(0.05f, dt);
        vp.x += (tx - vp.x) * k;
        vp.y += (ty - vp.y) * k;

        sf::Color col = droneColor(id);
        body.setFillColor(col);
        body.setOutlineColor(sf::Color::White);
        body.setOutlineThickness(1.5f);
        body.setPosition(vp.x, vp.y);
        win.draw(body);

        text(win, std::to_string(id), vp.x - 3, vp.y - 6, 10, sf::Color::White);

        fuelBg.setPosition(vp.x, vp.y - 14.f);
        win.draw(fuelBg);

        float frac = f / FUEL_MAX;
        sf::Color fcol = frac > 0.4f ? sf::Color(60, 220, 60) :
                         frac > 0.2f ? sf::Color(255, 180, 0) :
                                       sf::Color(255, 60, 60);
        fuelBar.setSize({16.f * frac, 3.f});
        fuelBar.setFillColor(fcol);
        fuelBar.setPosition(vp.x, vp.y - 14.f);
        win.draw(fuelBar);
    }
}

void Simulation::drawPanel(sf::RenderWindow& win) {
    float px = (float)PANEL_X;
    float pw = (float)(WIN_W - PANEL_X - 4);
    float ph = (float)(WIN_H - GRID_OFF_Y - 120);

    sf::RectangleShape bg({pw, ph});
    bg.setFillColor(PANEL_BG);
    bg.setPosition(px, (float)GRID_OFF_Y);
    win.draw(bg);

    float y = (float)GRID_OFF_Y + 8.f;
    text(win, "DRONE STATUS", px + 8, y, 13, sf::Color(180, 220, 255));
    y += 24.f;

    for (auto& d : coord.getDrones()) {
        sf::Color col = droneColor(d->getId());

        sf::RectangleShape stripe({4.f, 18.f});
        stripe.setFillColor(col);
        stripe.setPosition(px + 4, y);
        win.draw(stripe);

        std::string line = "D" + std::to_string(d->getId()) + "  " + d->stateLabel();
        text(win, line, px + 12, y, 12, col);

        std::ostringstream ss;
        ss << std::fixed << std::setprecision(0) << d->getFuel() << "%";
        text(win, ss.str(), px + pw - 42.f, y, 11, sf::Color(180, 180, 180));

        if (d->hasMission()) {
            Vec2i t = d->getMissionTarget();
            text(win,
                 "  (" + std::to_string(t.x) + "," + std::to_string(t.y) + ")",
                 px + 12, y + 14.f, 10, sf::Color(180, 180, 100));
        }

        y += 36.f;
    }

    y += 8.f;
    text(win, "MISSIONS", px + 8, y, 12, sf::Color(180, 220, 255));
    y += 18.f;

    int comp  = coord.completedMissions();
    int total = coord.totalMissions();
    text(win, "Done: " + std::to_string(comp) + " / " + std::to_string(total),
         px + 8, y, 11, COL_TARGET);
    y += 16.f;

    if (total > 0) {
        float frac = (float)comp / (float)total;
        sf::RectangleShape pbg({pw - 16.f, 6.f}), pfill({(pw - 16.f) * frac, 6.f});
        pbg.setFillColor(sf::Color(50, 50, 70));
        pfill.setFillColor(COL_TARGET);
        pbg.setPosition(px + 8, y);
        pfill.setPosition(px + 8, y);
        win.draw(pbg);
        win.draw(pfill);
    }
}

void Simulation::drawLog(sf::RenderWindow& win) {
    float lx = (float)GRID_OFF_X;
    float ly = (float)(GRID_OFF_Y + GRID_H * CELL_SIZE + 4);
    float lw = (float)(WIN_W - GRID_OFF_X - 4);
    float lh = (float)(WIN_H - ly - 2);

    sf::RectangleShape bg({lw, lh});
    bg.setFillColor(LOG_BG);
    bg.setPosition(lx, ly);
    win.draw(bg);

    float y = ly + 4.f;
    for (auto& entry : logger.recent(5)) {
        text(win, entry, lx + 6, y, 10, sf::Color(140, 140, 160));
        y += 13.f;
    }
}

sf::Vector2f Simulation::cellCenter(Vec2i pos) const {
    return {
        (float)(GRID_OFF_X + pos.x * CELL_SIZE + CELL_SIZE / 2),
        (float)(GRID_OFF_Y + pos.y * CELL_SIZE + CELL_SIZE / 2)
    };
}

sf::Color Simulation::droneColor(int id) const {
    return PALETTE[id % 5];
}

void Simulation::text(sf::RenderWindow& win, const std::string& str,
                      float x, float y, unsigned size, sf::Color col)
{
    if (!fontLoaded || str.empty()) return;
    sf::Text t(str, font, size);
    t.setFillColor(col);
    t.setPosition(x, y);
    win.draw(t);
}
