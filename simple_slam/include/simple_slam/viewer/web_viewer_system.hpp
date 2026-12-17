#pragma once

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <sys/types.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace simple_slam {

  struct launch_file_info_t {
    std::string name;
    std::string path;
  };

  inline std::string expandHomePath(const std::string& path) {
    if (path.empty()) return path;
    if (path == "~" || (path.size() >= 2 && path[0] == '~' && path[1] == '/')) {
      const char* home = std::getenv("HOME");
      if (home != nullptr && home[0] != '\0') {
        return std::string(home) + path.substr(1);
      }
    }
    return path;
  }

  inline std::string makeTimestampString() {
    auto now  = std::chrono::system_clock::now();
    auto t    = std::chrono::system_clock::to_time_t(now);
    std::tm tm_buf{};
    localtime_r(&t, &tm_buf);
    std::ostringstream ss;
    ss << std::put_time(&tm_buf, "%Y%m%d_%H%M%S");
    return ss.str();
  }

  inline std::string sanitizeBagPrefix(const std::string& raw) {
    std::string out;
    out.reserve(raw.size());
    for (char c : raw) {
      if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-') {
        out.push_back(c);
      }
    }
    return out;
  }

  inline bool isLaunchFilename(const std::string& name) {
    auto ends_with = [&](const std::string& suffix) {
      return name.size() > suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
    };
    return ends_with(".launch.py") || ends_with(".launch.xml") || ends_with(".launch.yaml") || ends_with(".launch.yml");
  }

  inline std::vector<launch_file_info_t> scanLaunchFiles(const std::vector<std::string>& search_dirs) {
    namespace fs = std::filesystem;
    std::vector<fs::path> dirs_to_scan;

    for (const auto& d : search_dirs) {
      if (d.empty()) continue;
      fs::path p(expandHomePath(d));
      std::error_code ec;
      if (!fs::exists(p, ec) || !fs::is_directory(p, ec)) continue;

      // If symlink-install is used, also discover the underlying source launch directory
      // so newly added launch files appear immediately without rebuilding.
      for (const auto& entry : fs::directory_iterator(p, ec)) {
        std::error_code sym_ec;
        if (fs::is_symlink(entry.symlink_status(sym_ec))) {
          fs::path target = fs::read_symlink(entry.path(), sym_ec);
          if (!sym_ec) {
            if (target.is_relative()) {
              target = entry.path().parent_path() / target;
            }
            fs::path src_dir = target.parent_path();
            if (fs::exists(src_dir, sym_ec) && fs::is_directory(src_dir, sym_ec)) {
              dirs_to_scan.push_back(src_dir);
              break;
            }
          }
        }
      }
      dirs_to_scan.push_back(p);
    }

    std::vector<launch_file_info_t> results;
    std::set<std::string> seen_names;

    for (const auto& dir : dirs_to_scan) {
      std::error_code ec;
      if (!fs::exists(dir, ec) || !fs::is_directory(dir, ec)) continue;
      for (const auto& entry : fs::directory_iterator(dir, ec)) {
        if (!entry.is_regular_file(ec)) continue;
        std::string fname = entry.path().filename().string();
        if (!isLaunchFilename(fname)) continue;
        if (seen_names.insert(fname).second) {
          results.push_back({fname, fs::weakly_canonical(entry.path(), ec).string()});
        }
      }
    }

    std::sort(results.begin(), results.end(), [](const launch_file_info_t& a, const launch_file_info_t& b) { return a.name < b.name; });
    return results;
  }

  class ManagedProcess {
  public:
    ManagedProcess() = default;
    ~ManagedProcess() { stop(3000); }

    ManagedProcess(const ManagedProcess&)            = delete;
    ManagedProcess& operator=(const ManagedProcess&) = delete;

    bool start(const std::vector<std::string>& args, const std::string& label, const std::string& detail, std::string& err_msg) {
      std::lock_guard<std::mutex> lock(mtx_);
      reapIfExitedLocked();
      if (pid_ > 0) {
        err_msg = "Process is already running (" + label_ + ").";
        return false;
      }
      if (args.empty()) {
        err_msg = "Empty command arguments.";
        return false;
      }

      std::vector<char*> argv;
      argv.reserve(args.size() + 1);
      for (const auto& a : args) {
        argv.push_back(const_cast<char*>(a.c_str()));
      }
      argv.push_back(nullptr);

      pid_t child = ::fork();
      if (child < 0) {
        err_msg = "Failed to fork child process.";
        return false;
      }

      if (child == 0) {
        // Put child in its own process group so stopping kills the whole launch/bag tree cleanly
        ::setpgid(0, 0);
        ::execvp(argv[0], argv.data());
        ::_exit(127);
      }

      ::setpgid(child, child);
      pid_        = child;
      start_time_ = std::chrono::steady_clock::now();
      label_      = label;
      detail_     = detail;
      return true;
    }

    bool stop(int grace_ms = 5000) {
      pid_t target_pid = -1;
      {
        std::lock_guard<std::mutex> lock(mtx_);
        reapIfExitedLocked();
        if (pid_ <= 0) {
          return false;
        }
        target_pid = pid_;
      }

      // 1. Send SIGINT to process group (clean ROS 2 / rosbag2 shutdown)
      ::kill(-target_pid, SIGINT);
      if (waitForExit(target_pid, grace_ms)) {
        clearState(target_pid);
        return true;
      }

      // 2. Escalate to SIGTERM
      ::kill(-target_pid, SIGTERM);
      if (waitForExit(target_pid, 2000)) {
        clearState(target_pid);
        return true;
      }

      // 3. Force kill
      ::kill(-target_pid, SIGKILL);
      int status = 0;
      ::waitpid(target_pid, &status, 0);
      clearState(target_pid);
      return true;
    }

    bool isRunning() {
      std::lock_guard<std::mutex> lock(mtx_);
      reapIfExitedLocked();
      return pid_ > 0;
    }

    struct status_t {
      bool running = false;
      std::string label;
      std::string detail;
      int elapsed_sec = 0;
    };

    status_t getStatus() {
      std::lock_guard<std::mutex> lock(mtx_);
      reapIfExitedLocked();
      status_t st;
      st.running = (pid_ > 0);
      if (st.running) {
        st.label       = label_;
        st.detail      = detail_;
        st.elapsed_sec = static_cast<int>(std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now() - start_time_).count());
      }
      return st;
    }

  private:
    mutable std::mutex mtx_;
    pid_t pid_ = -1;
    std::chrono::steady_clock::time_point start_time_{};
    std::string label_;
    std::string detail_;

    void reapIfExitedLocked() {
      if (pid_ <= 0) return;
      int status = 0;
      pid_t res  = ::waitpid(pid_, &status, WNOHANG);
      if (res == pid_ || res < 0) {
        pid_ = -1;
        label_.clear();
        detail_.clear();
      }
    }

    static bool waitForExit(pid_t pid, int timeout_ms) {
      auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
      while (std::chrono::steady_clock::now() < deadline) {
        int status = 0;
        pid_t res  = ::waitpid(pid, &status, WNOHANG);
        if (res == pid || res < 0) {
          return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      return false;
    }

    void clearState(pid_t expected_pid) {
      std::lock_guard<std::mutex> lock(mtx_);
      if (pid_ == expected_pid) {
        pid_ = -1;
        label_.clear();
        detail_.clear();
      }
    }
  };

  inline bool executeShutdownCommand(const std::string& custom_cmd, std::string& out_msg) {
    if (!custom_cmd.empty()) {
      int rc = std::system(custom_cmd.c_str());
      if (rc == 0) {
        out_msg = "Shutdown command executed: " + custom_cmd;
        return true;
      }
      out_msg = "Shutdown command failed (exit=" + std::to_string(rc) + "): " + custom_cmd;
      return false;
    }

    // Try standard Linux poweroff commands without interactive password prompt
    if (std::system("systemctl poweroff 2>/dev/null") == 0) {
      out_msg = "System shutdown initiated via systemctl poweroff.";
      return true;
    }
    if (std::system("sudo -n shutdown -h now 2>/dev/null") == 0) {
      out_msg = "System shutdown initiated via sudo shutdown.";
      return true;
    }
    if (std::system("sudo -n poweroff 2>/dev/null") == 0) {
      out_msg = "System shutdown initiated via sudo poweroff.";
      return true;
    }

    out_msg = "Failed to execute shutdown (permission denied). Configure passwordless sudo for shutdown or set web_viewer.shutdown_command.";
    return false;
  }

} // namespace simple_slam
