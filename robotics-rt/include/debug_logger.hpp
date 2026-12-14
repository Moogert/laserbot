#pragma once
#include <cstdio>
#include <ctime>
#include <string>
#include <vector>
#include <deque>
#include <mutex>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <chrono>
#include <filesystem>

namespace bigboi {

struct DebugLogEntry {
    uint64_t seq = 0;
    std::string timestamp;
    std::string level;     // DEBUG, INFO, WARN, ERROR
    std::string subsystem; // SYS, HTTP, UVC, PLAN, PATTERN, VISION, CALIB, SAFETY, UI
    std::string message;
};

class DebugLogger {
public:
    static DebugLogger& instance() {
        static DebugLogger inst;
        return inst;
    }

    void init(const std::string& logFilePath, bool enableDebug = true) {
        std::lock_guard<std::mutex> lk(mtx_);
        logPath_ = logFilePath;
        debugEnabled_ = enableDebug;
        try {
            std::filesystem::path p(logFilePath);
            if (p.has_parent_path()) {
                std::filesystem::create_directories(p.parent_path());
            }
            if (std::filesystem::exists(p) && std::filesystem::file_size(p) > 5 * 1024 * 1024) {
                std::filesystem::path rot = logFilePath + ".1";
                std::error_code ec;
                std::filesystem::rename(p, rot, ec);
            }
        } catch (...) {}

        file_.open(logPath_, std::ios::app);
        writeUnlocked("INFO", "SYS", "Local debug logger initialized (file=" + logPath_ + ", level=DEBUG)");
    }

    void log(const std::string& level, const std::string& subsys, const std::string& msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        if (!debugEnabled_ && level == "DEBUG") return;
        writeUnlocked(level, subsys, msg);
    }

    void debug(const std::string& subsys, const std::string& msg) { log("DEBUG", subsys, msg); }
    void info (const std::string& subsys, const std::string& msg) { log("INFO",  subsys, msg); }
    void warn (const std::string& subsys, const std::string& msg) { log("WARN",  subsys, msg); }
    void error(const std::string& subsys, const std::string& msg) { log("ERROR", subsys, msg); }

    std::string logFilePath() const {
        std::lock_guard<std::mutex> lk(mtx_);
        return logPath_;
    }

    std::string toJson(size_t maxEntries = 120) const {
        std::lock_guard<std::mutex> lk(mtx_);
        std::ostringstream os;
        os << "{\"log_file\":\"";
        escapeJsonInto(os, logPath_);
        os << "\",\"total_seq\":" << seq_ << ",\"entries\":[";
        size_t n = ring_.size();
        size_t start = (n > maxEntries) ? (n - maxEntries) : 0;
        for (size_t i = start; i < n; ++i) {
            if (i > start) os << ",";
            const auto& e = ring_[i];
            os << "{\"seq\":" << e.seq
               << ",\"ts\":\"" << e.timestamp << "\""
               << ",\"lvl\":\"" << e.level << "\""
               << ",\"sub\":\"" << e.subsystem << "\""
               << ",\"msg\":\"";
            escapeJsonInto(os, e.message);
            os << "\"}";
        }
        os << "]}";
        return os.str();
    }

private:
    DebugLogger() = default;

    static std::string nowIsoMs() {
        using namespace std::chrono;
        auto now = system_clock::now();
        auto ms = duration_cast<milliseconds>(now.time_since_epoch()) % 1000;
        std::time_t tt = system_clock::to_time_t(now);
        std::tm tmBuf{};
#ifdef _WIN32
        localtime_s(&tmBuf, &tt);
#else
        localtime_r(&tt, &tmBuf);
#endif
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03d",
            tmBuf.tm_year + 1900, tmBuf.tm_mon + 1, tmBuf.tm_mday,
            tmBuf.tm_hour, tmBuf.tm_min, tmBuf.tm_sec, int(ms.count()));
        return buf;
    }

    static void escapeJsonInto(std::ostream& os, const std::string& s) {
        for (unsigned char c : s) {
            if (c == '"') os << "\\\"";
            else if (c == '\\') os << "\\\\";
            else if (c == '\n') os << "\\n";
            else if (c == '\r') continue;
            else if (c == '\t') os << " ";
            else if (c < 0x20) continue;
            else os << char(c);
        }
    }

    void writeUnlocked(const std::string& level, const std::string& subsys, const std::string& msg) {
        DebugLogEntry e{++seq_, nowIsoMs(), level, subsys, msg};
        ring_.push_back(e);
        if (ring_.size() > 500) ring_.pop_front();

        std::ostringstream line;
        line << "[" << e.timestamp << "] [" << std::setw(5) << std::left << e.level << "] ["
             << std::setw(7) << std::left << e.subsystem << "] " << e.message << "\n";
        std::string s = line.str();

        if (file_.is_open()) {
            file_ << s;
            file_.flush();
        }
        std::fwrite(s.data(), 1, s.size(), stdout);
        std::fflush(stdout);
    }

    mutable std::mutex mtx_;
    std::string logPath_ = "logs/bigboi_debug.log";
    bool debugEnabled_ = true;
    uint64_t seq_ = 0;
    std::deque<DebugLogEntry> ring_;
    std::ofstream file_;
};

#define BB_LOG_DEBUG(sub, msg) ::bigboi::DebugLogger::instance().debug((sub), (msg))
#define BB_LOG_INFO(sub, msg)  ::bigboi::DebugLogger::instance().info((sub), (msg))
#define BB_LOG_WARN(sub, msg)  ::bigboi::DebugLogger::instance().warn((sub), (msg))
#define BB_LOG_ERROR(sub, msg) ::bigboi::DebugLogger::instance().error((sub), (msg))

} // namespace bigboi
