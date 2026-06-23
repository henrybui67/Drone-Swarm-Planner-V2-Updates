#include "Logger.h"
#include <sstream>
#include <iomanip>
#include <iostream>

Logger& Logger::get() {
    static Logger inst;
    return inst;
}

Logger::Logger() : t0(std::chrono::steady_clock::now()) {
    file.open("simulation.log", std::ios::out | std::ios::trunc);
}

Logger::~Logger() {
    if (file.is_open()) file.close();
}

void Logger::log(const std::string& msg) {
    float t = std::chrono::duration<float>(
                  std::chrono::steady_clock::now() - t0).count();

    std::ostringstream ss;
    ss << std::fixed << std::setprecision(1) << "[" << t << "s] " << msg;
    std::string entry = ss.str();

    std::lock_guard<std::mutex> lock(mtx);
    entries.push_back(entry);
    if (entries.size() > 600) entries.pop_front();
    if (file.is_open()) { file << entry << '\n'; file.flush(); }
    std::cout << entry << '\n';
}

void Logger::log(int droneId, const std::string& msg) {
    log("D" + std::to_string(droneId) + ": " + msg);
}

std::deque<std::string> Logger::recent(int n) const {
    std::lock_guard<std::mutex> lock(mtx);
    if ((int)entries.size() <= n) return entries;
    return {entries.end() - n, entries.end()};
}
