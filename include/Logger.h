#pragma once
#include <string>
#include <fstream>
#include <deque>
#include <mutex>
#include <chrono>

class Logger {
public:
    static Logger& get();

    void log(const std::string& msg);
    void log(int droneId, const std::string& msg);

    // Returns up to `n` most-recent entries (thread-safe copy)
    std::deque<std::string> recent(int n = 18) const;

private:
    Logger();
    ~Logger();

    mutable std::mutex mtx;
    std::ofstream      file;
    std::deque<std::string> entries;
    std::chrono::steady_clock::time_point t0;
};
