#ifndef AUTO_AIM_DEBUG_GUI_HPP
#define AUTO_AIM_DEBUG_GUI_HPP

#include <opencv2/opencv.hpp>
#include <chrono>
#include <filesystem>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

// 调试窗口由主线程管理，工作线程只提交独立图像、读取参数快照。
namespace debug_gui
{
struct ControlSpec {
    std::string name;
    int initial;
    int maximum;
};

void require_main_thread();

// 已销毁的窗口在部分 HighGUI 后端会抛异常，统一按关闭处理。
inline bool window_is_open(const std::string &window)
{
    require_main_thread();
    try {
        return cv::getWindowProperty(window, cv::WND_PROP_VISIBLE) >= 1;
    } catch (const cv::Exception &) {
        return false;
    }
}

class ControlPanel {
public:
    ControlPanel(std::string window, std::vector<ControlSpec> specs)
        : window_(std::move(window)), specs_(std::move(specs))
    {
        for (const auto &spec : specs_) {
            if (spec.initial < 0 || spec.initial > spec.maximum)
                throw std::invalid_argument("Invalid trackbar range: " + spec.name);
            snapshot_.push_back(spec.initial);
        }
    }

    // 计算线程读取一整组值；GUI 不持有算法成员变量的指针。
    std::vector<int> read() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return snapshot_;
    }

    // 主线程的程序化调整入口，已关闭的面板保留最后一份参数。
    void set_position(std::size_t index, int value)
    {
        require_main_thread();
        const auto &spec = specs_.at(index);
        if (value < 0 || value > spec.maximum)
            throw std::out_of_range("Trackbar value: " + spec.name);
        if (closed_ || !window_is_open(window_)) {
            closed_ = true;
            return;
        }
        cv::setTrackbarPos(spec.name, window_, value);
    }

    void create()
    {
        require_main_thread();
        cv::namedWindow(window_, cv::WINDOW_NORMAL);
        for (const auto &spec : specs_) {
            cv::createTrackbar(spec.name, window_, nullptr, spec.maximum);
            cv::setTrackbarPos(spec.name, window_, spec.initial);
        }
    }

    void sample()
    {
        require_main_thread();
        // 手动关闭面板时保留最后一份参数，禁止把不存在控件的-1当成参数。
        if (closed_ || !window_is_open(window_)) {
            closed_ = true;
            return;
        }
        std::vector<int> values;
        for (const auto &spec : specs_) {
            const int value = cv::getTrackbarPos(spec.name, window_);
            if (value < 0) return;
            values.push_back(value);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot_ = std::move(values);
    }

    void close()
    {
        require_main_thread();
        if (!closed_ && window_is_open(window_)) cv::destroyWindow(window_);
        closed_ = true;
    }

    const std::string &window() const { return window_; }

private:
    std::string window_;
    std::vector<ControlSpec> specs_;
    mutable std::mutex mutex_;
    std::vector<int> snapshot_;
    bool closed_ = false;
};

struct Frame {
    cv::Mat image;
    std::string save_prefix;
};

struct State {
    std::thread::id owner;
    std::mutex frame_mutex;
    std::map<std::string, Frame> pending;
    std::map<std::string, Frame> displayed;
    std::set<std::string> closed_windows; // 仅主线程访问，本次运行内尊重手动关闭操作。
    std::vector<std::shared_ptr<ControlPanel>> panels;
    std::map<std::string, std::function<void(int)>> key_handlers;
    std::size_t saved_count = 0;
    std::chrono::steady_clock::time_point next_render{};
};

inline State &state()
{
    static State instance;
    return instance;
}

inline void initialize()
{
    auto &s = state();
    if (s.owner != std::thread::id{} && s.owner != std::this_thread::get_id())
        throw std::logic_error("GUI already belongs to a different thread");
    s.owner = std::this_thread::get_id();
}

inline void require_main_thread()
{
    if (state().owner != std::this_thread::get_id())
        throw std::logic_error("HighGUI must be called on the initialized main thread");
}

// A single waitKey owns keyboard events; interactive debug windows register here.
inline void set_key_handler(const std::string &window, std::function<void(int)> handler)
{
    require_main_thread();
    state().key_handlers[window] = std::move(handler);
}

inline std::shared_ptr<ControlPanel> make_panel(
    std::string window, std::vector<ControlSpec> specs)
{
    require_main_thread();
    auto &s = state();
    for (const auto &panel : s.panels)
        if (panel->window() == window)
            throw std::logic_error("Duplicate control panel: " + window);
    auto panel = std::make_shared<ControlPanel>(std::move(window), std::move(specs));
    panel->create();
    s.panels.push_back(panel);
    return panel;
}

// 接收新绘制的独立图像（右值）；之后调用方不得再修改它的像素。
inline void publish(std::string window, cv::Mat &&image, std::string save_prefix = {})
{
    if (image.empty()) return;
    auto &s = state();
    std::lock_guard<std::mutex> lock(s.frame_mutex);
    s.pending[std::move(window)] = {std::move(image), std::move(save_prefix)};
}

// 借用图像必须复制，避免流水线复用数据包时覆盖显示线程正在读取的像素。
inline void publish(std::string window, const cv::Mat &image, std::string save_prefix = {})
{
    publish(std::move(window), image.clone(), std::move(save_prefix));
}

inline void pump()
{
    require_main_thread();
    auto &s = state();
    for (auto it = s.displayed.begin(); it != s.displayed.end();) {
        if (!window_is_open(it->first)) {
            s.closed_windows.insert(it->first);
            s.key_handlers.erase(it->first);
            it = s.displayed.erase(it);
        } else {
            ++it;
        }
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= s.next_render) {
        std::map<std::string, Frame> frames;
        {
            std::lock_guard<std::mutex> lock(s.frame_mutex);
            frames.swap(s.pending);
        }
        for (auto &[window, frame] : frames) {
            if (s.closed_windows.count(window)) continue;
            cv::imshow(window, frame.image);
            s.displayed[window] = std::move(frame);
        }
        // 显示最多约 30 Hz；每个窗口只有一个待显示槽位，不累计旧帧。
        s.next_render = now + std::chrono::milliseconds(33);
    }
    if (s.panels.empty() && s.displayed.empty()) return;

    const int key = cv::waitKey(1);
    for (const auto &panel : s.panels) panel->sample();
    if (key >= 0)
        for (const auto &[window, handler] : s.key_handlers)
            if (s.displayed.count(window)) handler(key);
    if (key == 'p' || key == 'P') {
        for (const auto &[window, frame] : s.displayed) {
            if (frame.save_prefix.empty()) continue;
            try {
                const auto path = frame.save_prefix + "_" + std::to_string(s.saved_count++) + ".png";
                const auto parent = std::filesystem::path(path).parent_path();
                if (!parent.empty()) std::filesystem::create_directories(parent);
                if (!cv::imwrite(path, frame.image))
                    std::cerr << "[debug_gui] Failed to save image: " << path << '\n';
            } catch (const std::exception &error) {
                std::cerr << "[debug_gui] Failed to save image: " << error.what() << '\n';
            }
        }
    }
}

// 必须在发布图像的工作线程已退出后由主线程调用。
inline void shutdown()
{
    require_main_thread();
    auto &s = state();
    for (const auto &panel : s.panels) panel->close();
    if (!s.panels.empty() || !s.displayed.empty()) cv::destroyAllWindows();
    s.panels.clear();
    s.displayed.clear();
    s.closed_windows.clear();
    s.key_handlers.clear();
    std::lock_guard<std::mutex> lock(s.frame_mutex);
    s.pending.clear();
}
} // namespace debug_gui

#endif
