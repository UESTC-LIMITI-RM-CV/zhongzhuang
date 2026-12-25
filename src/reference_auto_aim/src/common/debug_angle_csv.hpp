#ifndef AUTO_AIM_DEBUG_ANGLE_CSV_HPP
#define AUTO_AIM_DEBUG_ANGLE_CSV_HPP

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>
#include "debug_angle_report.hpp"

namespace debug_angle_plot {
// Streaming session recording is independent of the bounded GUI history.
// Producers enqueue only; filesystem work belongs to this writer thread.
class CsvRecorder {
public:
    using Clock = std::chrono::steady_clock;
    struct Result {
        std::filesystem::path path;
        std::size_t rows = 0;
        std::size_t dropped = 0;
        std::string error;
        std::filesystem::path report_path;
        std::string report_error;
    };
    static constexpr std::size_t max_pending = 65536;
    ~CsvRecorder() { finish(); }
    CsvRecorder() = default;
    CsvRecorder(const CsvRecorder &) = delete;
    CsvRecorder &operator=(const CsvRecorder &) = delete;

    // Called during initialization, before data producers start.
    bool start(const std::filesystem::path &base, Clock::time_point reference = Clock::now()) {
        finish();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            result_ = {};
            pending_.clear();
            stopping_ = false;
            reference_ = reference;
        }
        try {
            const auto root = std::filesystem::absolute(base);
            std::filesystem::create_directories(root);
            const auto wall_time = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
            std::tm local{};
            localtime_r(&wall_time,&local);
            std::ostringstream stamp;
            stamp << std::put_time(&local,"%Y%m%d_%H%M%S");
            std::filesystem::path directory;
            std::size_t suffix=0;
            do { directory=root/("session_"+stamp.str()+"_"+std::to_string(suffix++)); }
            while (!std::filesystem::create_directory(directory));
            {
                std::lock_guard<std::mutex> lock(mutex_);
                result_.path=directory/"data.csv";
            }
            part_path_=directory/"data.csv.part";
            output_.exceptions(std::ios::badbit | std::ios::failbit);
            output_.open(part_path_);
            output_ << "source,time_seconds,yaw_deg,pitch_deg,valid,target_id\n" << std::setprecision(17);
            output_.flush();
            std::ofstream metadata(directory/"session.txt");
            metadata.exceptions(std::ios::badbit | std::ios::failbit);
            metadata << "started_local_time: " << stamp.str() << '\n'
                << "time_seconds: seconds since recording started\n"
                << "angles: MCU degrees; yaw left positive, pitch down positive\n"
                << "scope: entire process session, independent of GUI buffer and pause\n"
                << "data.csv.part is renamed to data.csv after the writer drains on shutdown\n";
            metadata.close();
            worker_=std::thread([this]{run();});
            accepting_.store(true,std::memory_order_release);
            std::cout << "[yaw_pitch_curves] Session CSV recording started: " << current_result().path << '\n';
            return true;
        } catch (const std::exception &error) {
            set_error(error.what());
            accepting_.store(false,std::memory_order_release);
            if (output_.is_open()) {
                try { output_.close(); } catch (...) {}
            }
            return false;
        }
    }
    void append(std::size_t source, Clock::time_point time, double yaw, double pitch, bool valid, int id) {
        if (!accepting_.load(std::memory_order_acquire)) return;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopping_ || !accepting_.load(std::memory_order_relaxed)) return;
            if (pending_.size()>=max_pending) { ++result_.dropped; return; }
            pending_.push_back({source,time,yaw,pitch,valid,id});
        }
        wake_.notify_one();
    }
    Result current_result() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return result_;
    }
    // Called after all producers have stopped. Safe to call repeatedly.
    Result finish() noexcept {
        accepting_.store(false,std::memory_order_release);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_=true;
        }
        wake_.notify_one();
        if (!worker_.joinable()) return current_result();
        worker_.join();
        try {
            output_.flush();
            output_.close();
            const auto result=current_result();
            if (result.error.empty()) {
                std::filesystem::rename(part_path_,result.path);
                try {
                    const auto report=write_angle_report(result.path);
                    std::lock_guard<std::mutex> lock(mutex_);
                    result_.report_path=report;
                } catch (const std::exception &error) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    result_.report_error=error.what();
                    std::cerr << "[yaw_pitch_curves] CSV saved, but HTML report failed: " << error.what() << '\n';
                }
            }
            const auto report_result=current_result();
            std::ofstream metadata(result.path.parent_path()/"session.txt",std::ios::app);
            metadata.exceptions(std::ios::badbit | std::ios::failbit);
            metadata << "rows_written: " << result.rows << '\n'
                << "rows_dropped: " << result.dropped << '\n'
                << "status: " << (result.error.empty() && result.dropped==0 ? "complete" : "incomplete") << '\n'
                << "html_report: " << report_result.report_path.filename().string() << '\n'
                << "html_error: " << report_result.report_error << '\n';
            metadata.close();
            if (result.error.empty())
                std::cout << "[yaw_pitch_curves] Session CSV finished: " << result.path
                          << " (rows=" << result.rows << ", dropped=" << result.dropped << ")\n";
            else
                std::cerr << "[yaw_pitch_curves] Incomplete CSV retained at: " << part_path_ << '\n';
            if (result.dropped)
                std::cerr << "[yaw_pitch_curves] WARNING: session CSV dropped " << result.dropped << " rows\n";
            if (!report_result.report_path.empty())
                std::cout << "[yaw_pitch_curves] Offline chart saved: " << report_result.report_path << '\n';
        } catch (const std::exception &error) { set_error(error.what()); }
        return current_result();
    }
private:
    struct Row {
        std::size_t source;
        Clock::time_point time;
        double yaw,pitch;
        bool valid;
        int id;
    };
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<Row> pending_;
    std::atomic<bool> accepting_{false};
    bool stopping_=true;
    Result result_;
    Clock::time_point reference_{};
    std::filesystem::path part_path_;
    std::ofstream output_;
    std::thread worker_;
    void set_error(const std::string &error) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (result_.error.empty()) {
            result_.error=error;
            std::cerr << "[yaw_pitch_curves] Session CSV error: " << error << '\n';
        }
    }
    void run() noexcept {
        try {
            auto last_flush=Clock::now();
            static const std::array<const char *,3> names{{"IMU","Image","Sent"}};
            while (true) {
                std::deque<Row> batch;
                bool stopping;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    wake_.wait_for(lock,std::chrono::milliseconds(100),[this]{return stopping_ || !pending_.empty();});
                    batch.swap(pending_);
                    stopping=stopping_;
                }
                std::size_t written=0;
                for (const auto &row:batch) {
                    output_ << names.at(row.source) << ','
                        << std::chrono::duration<double>(row.time-reference_).count() << ','
                        << row.yaw << ',' << row.pitch << ',' << (row.valid?1:0) << ',' << row.id << '\n';
                    ++written;
                }
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    result_.rows+=written;
                }
                const auto now=Clock::now();
                if (stopping || now-last_flush>=std::chrono::milliseconds(500)) {
                    output_.flush();
                    last_flush=now;
                }
                if (stopping) break;
            }
        } catch (const std::exception &error) {
            accepting_.store(false,std::memory_order_release);
            set_error(error.what());
        }
    }
};
} // namespace debug_angle_plot
#endif
