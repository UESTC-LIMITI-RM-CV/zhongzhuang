#ifndef AUTO_AIM_DEBUG_ANGLE_PLOT_HPP
#define AUTO_AIM_DEBUG_ANGLE_PLOT_HPP
#include "debug_gui.hpp"
#include "debug_angle_csv.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <deque>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>
#ifdef AUTO_AIM_DEBUG_CJK
#include <opencv2/freetype.hpp>
#endif

// Producers record only; all HighGUI operations remain on the main thread.
// MCU convention: degrees, yaw left positive, pitch down positive.
namespace debug_angle_plot {
using Clock = std::chrono::steady_clock;
enum class Source : std::size_t { Imu, Image, Sent };
struct Sample {
    Clock::time_point time;
    double yaw, pitch;
    bool valid;
    int target_id;
};
struct Difference {
    bool valid = false;
    double yaw = 0.0;
    double pitch = 0.0;
    double time_skew_ms = 0.0;
};
class AnglePlot {
public:
    using History = std::array<std::deque<Sample>, 3>;
    static constexpr std::size_t max_samples = 600000;
    static constexpr double default_history_seconds = 300.0;
    void configure(bool value, double duration = default_history_seconds,
                   std::filesystem::path save_directory = "debug_curves") {
        if (!std::isfinite(duration) || duration < 1 || duration > 600)
            throw std::invalid_argument("angle_plot_history_seconds must be in [1, 600]");
        session_csv_.finish();
        std::lock_guard<std::mutex> lock(mutex_);
        history_seconds_ = duration;
        view_seconds_ = std::min(30.0, duration);
        live_ = true;
        frozen_history_ = {};
        save_directory_ = std::move(save_directory);
        window_initialized_ = false;
        export_status_.clear();
        history_ = {};
        next_render_ = {};
        enabled_.store(value, std::memory_order_relaxed);
    }
    bool enabled() const { return enabled_.load(std::memory_order_relaxed); }
    bool start_recording(Clock::time_point reference = Clock::now()) {
        return enabled() && session_csv_.start(save_directory_,reference);
    }
    CsvRecorder::Result finish_recording() noexcept { return session_csv_.finish(); }
    void push(Source source, double yaw, double pitch, bool valid = true,
              int target_id = 0, Clock::time_point time = Clock::now()) {
        if (!enabled()) return;
        valid = valid && std::isfinite(yaw) && std::isfinite(pitch);
        if (valid) yaw = std::remainder(yaw, 360.0);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            auto &samples = history_[static_cast<std::size_t>(source)];
            samples.push_back({time, yaw, pitch, valid, target_id});
            prune(samples, time);
            while (samples.size() > max_samples) samples.pop_front();
        }
        session_csv_.append(static_cast<std::size_t>(source),time,yaw,pitch,valid,target_id);
    }
    // PnP reference position: X left, Y forward, Z down; no prediction/ballistics.
    void push_image_position(double left, double forward, double down, bool valid,
                             int id, Clock::time_point time = Clock::now()) {
        if (!enabled()) return;
        const double horizontal = std::hypot(left, forward);
        valid = valid && std::isfinite(left) && std::isfinite(forward) &&
                std::isfinite(down) && horizontal > 1e-8;
        constexpr double degrees = 180.0 / 3.14159265358979323846;
        push(Source::Image, valid ? std::atan2(left, forward) * degrees : 0,
             valid ? std::atan2(down, horizontal) * degrees : 0, valid, id, time);
    }
    History snapshot(Clock::time_point now = Clock::now()) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto &samples : history_) prune(samples, now);
        return history_;
    }
    // Compare recent samples only. Do not silently combine measurements from
    // substantially different times or reuse values across an invalid sample.
    static Difference latest_difference(const History &data, Clock::time_point now) {
        const auto &imu = data[static_cast<std::size_t>(Source::Imu)];
        const auto &sent = data[static_cast<std::size_t>(Source::Sent)];
        Difference result;
        if (imu.empty() || sent.empty() || !fresh(imu.back(), now) || !fresh(sent.back(), now))
            return result;
        result.time_skew_ms = std::abs(std::chrono::duration<double, std::milli>(
            sent.back().time - imu.back().time).count());
        if (result.time_skew_ms > 50.0) return result;
        result.yaw = std::remainder(sent.back().yaw - imu.back().yaw, 360.0);
        result.pitch = sent.back().pitch - imu.back().pitch;
        result.valid = true;
        return result;
    }
    // View controls are main-thread state. Producers keep recording while a
    // frozen copy is inspected, so a paused view cannot expire underneath it.
    bool following_live() const { return live_; }
    double view_seconds() const { return view_seconds_; }
    double view_offset(Clock::time_point now = Clock::now()) const {
        return live_ ? 0.0 : seconds(frozen_at_ - view_end_);
    }
    void pause(Clock::time_point now = Clock::now()) {
        if (!live_) return;
        frozen_history_ = snapshot(now);
        discard_future(frozen_history_,now);
        frozen_at_ = view_end_ = now;
        live_ = false;
        next_render_ = {};
    }
    void resume_live() {
        live_ = true;
        frozen_history_ = {};
        drag_ = 0;
        next_render_ = {};
    }
    void zoom(double factor, double anchor_fraction = .5, Clock::time_point now = Clock::now()) {
        if (!std::isfinite(factor) || factor <= 0 || !std::isfinite(anchor_fraction)) return;
        pause(now);
        anchor_fraction = std::clamp(anchor_fraction, 0.0, 1.0);
        const auto anchor = view_end_ - duration(view_seconds_ * (1-anchor_fraction));
        view_seconds_ = std::clamp(view_seconds_*factor, 1.0, history_seconds_);
        view_end_ = anchor + duration(view_seconds_*(1-anchor_fraction));
        clamp_view();
        next_render_ = {};
    }
    void pan(double delta_seconds, Clock::time_point now = Clock::now()) {
        if (!std::isfinite(delta_seconds)) return;
        pause(now);
        view_end_ += duration(std::clamp(delta_seconds,-history_seconds_,history_seconds_));
        clamp_view();
        next_render_ = {};
    }
    void overview() {
        view_seconds_ = history_seconds_;
        if (!live_) view_end_ = frozen_at_;
        next_render_ = {};
    }
    History visible_history(Clock::time_point now = Clock::now()) {
        if (!live_) return select_view(frozen_history_,view_end_);
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto &samples:history_) prune(samples,now);
        return select_view(history_,now);
    }
    cv::Mat render(Clock::time_point now = Clock::now()) {
        return render_view(visible_history(now), live_ ? now : view_end_, view_offset(now));
    }
    // Export one coherent snapshot: PNG is the visible viewport, CSV retains all
    // samples in that live/frozen buffer, and view.txt defines the time reference.
    std::filesystem::path save(Clock::time_point now = Clock::now()) {
        const auto reference = live_ ? now : frozen_at_;
        const auto end = live_ ? now : view_end_;
        auto full = live_ ? snapshot(now) : frozen_history_;
        discard_future(full,reference);
        const auto visible = select_view(full,end);
        const auto frame = render_view(visible, end, seconds(reference-end));
        const auto base = std::filesystem::absolute(save_directory_);
        std::filesystem::create_directories(base);
        const auto wall_now = std::chrono::system_clock::now();
        const auto wall_time = std::chrono::system_clock::to_time_t(wall_now);
        std::tm local_time{};
        localtime_r(&wall_time,&local_time);
        std::ostringstream stamp;
        stamp << std::put_time(&local_time, "%Y%m%d_%H%M%S");
        std::filesystem::path directory;
        do {
            directory = base / ("curves_" + stamp.str() + "_" + std::to_string(export_count_++));
        } while (!std::filesystem::create_directory(directory));
        if (!cv::imwrite((directory/"plot.png").string(), frame))
            throw std::runtime_error("could not save plot.png");
        std::ofstream csv;
        csv.exceptions(std::ios::badbit | std::ios::failbit);
        csv.open(directory/"data.csv");
        csv << "source,time_seconds,yaw_deg,pitch_deg,valid,target_id\n" << std::setprecision(17);
        static const std::array<const char *,3> names{{"IMU", "Image", "Sent"}};
        for (std::size_t i=0; i<full.size(); ++i)
            for (const auto &sample:full[i])
                csv << names[i] << ',' << seconds(sample.time-reference) << ','
                    << sample.yaw << ',' << sample.pitch << ',' << (sample.valid?1:0)
                    << ',' << sample.target_id << '\n';
        csv.close();
        std::ofstream metadata;
        metadata.exceptions(std::ios::badbit | std::ios::failbit);
        metadata.open(directory/"view.txt");
        metadata << std::setprecision(17)
            << "time_seconds: seconds relative to snapshot reference (0 = live/freeze time)\n"
            << "saved_local_time: " << stamp.str() << '\n'
            << "view_start_seconds: " << seconds(end-reference)-view_seconds_ << '\n'
            << "view_end_seconds: " << seconds(end-reference) << '\n'
            << "view_span_seconds: " << view_seconds_ << '\n'
            << "history_seconds: " << history_seconds_ << '\n'
            << "mode: " << (live_?"live":"frozen") << '\n'
            << "angles: MCU degrees; yaw left positive, pitch down positive\n"
            << "PNG: visible view; CSV: all retained samples, including invalid/gap markers\n";
        metadata.close();
        export_status_ = directory.filename().string();
        std::cout << "[yaw_pitch_curves] Saved PNG, CSV and view metadata: " << directory << '\n';
        next_render_ = {};
        return directory;
    }
    void handle_key(int key, Clock::time_point now = Clock::now()) {
        switch (key) {
        case ' ': if (live_) pause(now); else resume_live(); break;
        case '+': case '=': zoom(.5, 1, now); break;
        case '-': zoom(2, 1, now); break;
        case 'a': case 'A': pan(-view_seconds_*.2, now); break;
        case 'd': case 'D': pan(view_seconds_*.2, now); break;
        case 'l': case 'L': resume_live(); break;
        case 'o': case 'O': overview(); break;
        case 's': case 'S':
            try { save(now); }
            catch (const std::exception &error) {
                export_status_ = "ERROR (see terminal)";
                std::cerr << "[yaw_pitch_curves] Save failed: " << error.what() << '\n';
            }
            break;
        }
    }
    void handle_mouse(int event, int x, int y, int flags, Clock::time_point now = Clock::now()) {
        const cv::Point point(x,y);
        const bool in_plot = first_plot().contains(point) || second_plot().contains(point);
        if (event == cv::EVENT_MOUSEWHEEL && in_plot) {
            const int delta=cv::getMouseWheelDelta(flags);
            if (!delta) return;
            if (flags & cv::EVENT_FLAG_SHIFTKEY) pan((delta>0?-1:1)*view_seconds_*.2,now);
            else zoom(delta>0?.75:1/.75, (x-first_plot().x)/double(first_plot().width),now);
        } else if (event == cv::EVENT_LBUTTONDOWN) {
            for (int i=0;i<6;++i) if (button(i).contains(point)) {
                const int keys[]={'+','-',' ','l','o','s'};
                handle_key(keys[i],now);
                return;
            }
            if (in_plot) {
                pause(now);
                drag_=1;
                drag_start_x_=x;
                drag_start_end_=view_end_;
            } else if (timeline().contains(point)) {
                pause(now);
                drag_=2;
                scrub(x);
            }
        } else if (event == cv::EVENT_MOUSEMOVE && drag_) {
            if (!(flags & cv::EVENT_FLAG_LBUTTON)) { drag_=0; return; }
            if (drag_==1) {
                view_end_=drag_start_end_-duration((x-drag_start_x_)*view_seconds_/first_plot().width);
                clamp_view();
                next_render_={};
            } else scrub(x);
        } else if (event == cv::EVENT_LBUTTONUP) drag_=0;
    }
    void pump() {
        if (!enabled()) return;
        debug_gui::require_main_thread();
        if (debug_gui::state().closed_windows.count(window_name)) return;
        if (!window_initialized_) {
            cv::namedWindow(window_name,cv::WINDOW_NORMAL);
            cv::resizeWindow(window_name,1200,1000);
            cv::setMouseCallback(window_name,[](int event,int x,int y,int flags,void *context) {
                try { static_cast<AnglePlot *>(context)->handle_mouse(event,x,y,flags); }
                catch (const std::exception &error) { std::cerr << "[yaw_pitch_curves] " << error.what() << '\n'; }
            },this);
            debug_gui::set_key_handler(window_name,[this](int key){handle_key(key);});
            std::cout << "[yaw_pitch_curves] Save directory: " << std::filesystem::absolute(save_directory_)
                      << "; wheel zoom, drag pan, Space pause, L live, O overview, S save PNG+CSV\n";
            window_initialized_=true;
        }
        const auto now = Clock::now();
        if (now < next_render_) return;
        next_render_ = now + std::chrono::milliseconds(100);
        debug_gui::publish(window_name, render(now));
    }
private:
    std::atomic<bool> enabled_{false};
    std::mutex mutex_;
    History history_;
    double history_seconds_ = default_history_seconds;
    Clock::time_point next_render_{};
    static constexpr const char *window_name="yaw_pitch_curves";
    bool live_=true, window_initialized_=false;
    double view_seconds_=30;
    History frozen_history_;
    Clock::time_point frozen_at_{}, view_end_{}, drag_start_end_{};
    int drag_=0, drag_start_x_=0;
    std::filesystem::path save_directory_{"debug_curves"};
    std::string export_status_;
    std::size_t export_count_=0;
    CsvRecorder session_csv_;
    static cv::Rect first_plot() {return {145,330,1255,210};}
    static cv::Rect second_plot() {return {145,770,1255,210};}
    static cv::Rect timeline() {return {145,1070,1255,18};}
    static cv::Rect button(int index) {return {28+index*225,194,210,34};}
    static Clock::duration duration(double value) {
        return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(value));
    }
    void clamp_view() {
        view_end_=std::clamp(view_end_,frozen_at_-duration(history_seconds_-view_seconds_),frozen_at_);
    }
    History select_view(const History &data,Clock::time_point end) const {
        History selected;
        const auto begin=end-duration(view_seconds_);
        for (std::size_t i=0;i<data.size();++i) {
            const auto &samples=data[i];
            const auto first=std::lower_bound(samples.begin(),samples.end(),begin,
                [](const Sample &sample,Clock::time_point time){return sample.time<time;});
            const auto last=std::upper_bound(first,samples.end(),end,
                [](Clock::time_point time,const Sample &sample){return time<sample.time;});
            selected[i].assign(first,last);
        }
        return selected;
    }
    static void discard_future(History &data,Clock::time_point reference) {
        for (auto &samples:data)
            while (!samples.empty() && samples.back().time>reference) samples.pop_back();
    }
    void scrub(int x) {
        const double fraction=std::clamp((x-timeline().x)/double(timeline().width),0.0,1.0);
        view_end_=frozen_at_-duration(history_seconds_*(1-fraction)-view_seconds_*.5);
        clamp_view();
        next_render_={};
    }
    cv::Mat render_view(const History &data,Clock::time_point end,double offset) {
        cv::Mat image(1200,1440,CV_8UC3,cv::Scalar(22,25,31));
        label(image,"云台角度调试 / Yaw & Pitch","Gimbal angle debug / Yaw & Pitch",{28,38},{235,239,247},27);
        label(image,cv::format("缓存 %.0f 秒 | 当前视窗 %.1f 秒 | %s | 单位：度；yaw 左转正，pitch 低头正",
              history_seconds_,view_seconds_,live_?"实时跟随":"历史查看（数值对应窗口右端）"),
              cv::format("Buffer %.0f s | View %.1f s | %s | MCU deg: yaw left +, pitch down +",
              history_seconds_,view_seconds_,live_?"LIVE":"FROZEN; values at view end"),{28,75},{180,191,205},21);
        label(image,"绿色 IMU：回传的实际姿态","Green IMU: actual feedback attitude",{28,113},{120,220,100},21);
        label(image,"黄色 Image：PnP 图像解算目标方向，未加预测与弹道补偿",
              "Yellow Image: PnP target line of sight, before prediction / ballistics",{28,146},{50,195,255},21);
        label(image,"紫色 Sent：已发布的目标角，包含预测与补偿；不代表已经到位",
              "Purple Sent: published target angle; includes prediction / compensation",{28,179},{255,135,220},21);
        const char *zh[]={"放大 +","缩小 -",live_?"暂停 / 空格":"继续 / 空格","回到实时 L","全览缓存 O","另存快照 / S"};
        const char *en[]={"Zoom +","Zoom -",live_?"Pause / Space":"Resume / Space","Live L","Overview O","Save snapshot / S"};
        for(int i=0;i<6;++i) {
            cv::rectangle(image,button(i),{65,73,85},cv::FILLED);
            label(image,zh[i],en[i],{button(i).x+12,button(i).y+25},{225,232,242},19);
        }
        panel(image,data,end,false,first_plot(),offset);
        panel(image,data,end,true,second_plot(),offset);
        label(image,"历史导航：左侧更早，右侧最新；点击或拖动滑条回看",
              "History: older on left, newest on right; click / drag to browse",{145,1056},{180,191,205},19);
        cv::rectangle(image,timeline(),{55,62,73},cv::FILLED);
        const int left=timeline().x+cvRound((history_seconds_-offset-view_seconds_)/history_seconds_*timeline().width);
        const int right=timeline().x+cvRound((history_seconds_-offset)/history_seconds_*timeline().width);
        cv::rectangle(image,{left,timeline().y,std::max(3,right-left),timeline().height},{160,125,80},cv::FILLED);
        label(image,"滚轮缩放 | 拖动曲线平移 | Shift+滚轮或 A/D 平移 | 暂停时仍记录；冻结快照保留至恢复实时",
              "Wheel: zoom | Drag: pan | Shift+wheel or A/D: pan | Frozen snapshot preserved; live recording continues",
              {28,1120},{180,191,205},19);
        label(image,"差值 = Sent − IMU（yaw 最短角差）；两路须在窗口末端 250 ms 内更新且相差不超过 50 ms，否则显示 —",
              "Difference = Sent - IMU (yaw shortest); samples within 250 ms of view end and skew <= 50 ms; otherwise --",
              {28,1153},{180,191,205},19);
        const auto csv_status=session_csv_.current_result();
        label(image,!csv_status.error.empty()?"CSV 记录失败（见终端）；曲线继续显示":
              export_status_.empty()?"CSV 从启动到退出自动记录并保存；S 可另存当前快照；输出目录见终端":
              "保存结果："+export_status_+"（完整路径见终端）",
              !csv_status.error.empty()?"CSV recording failed (see terminal); plotting continues":
              export_status_.empty()?"CSV records the full process session and finalizes at exit; S saves an optional snapshot":
              "Save result: "+export_status_+" (full path in terminal)",{28,1185},{185,215,190},18);
        return image;
    }
    static double seconds(Clock::duration duration) { return std::chrono::duration<double>(duration).count(); }
    static bool fresh(const Sample &sample, Clock::time_point now) {
        const double age = seconds(now - sample.time);
        return sample.valid && age >= 0.0 && age <= .25 &&
               std::isfinite(sample.yaw) && std::isfinite(sample.pitch);
    }
    static double tick_step(double range) {
        const double raw = range / 10.0;
        const double power = std::pow(10.0, std::floor(std::log10(raw)));
        for (double multiple : {1.0, 2.0, 2.5, 5.0, 10.0})
            if (multiple * power >= raw) return multiple * power;
        return power * 10;
    }
    static std::string time_tick(double age) {
        if (age < 1e-8) return "00:00";
        const long tenths = std::lround(age * 10);
        const long minutes = tenths / 600;
        const long secs = (tenths / 10) % 60;
        return tenths % 10 == 0 ? cv::format("-%02ld:%02ld", minutes, secs)
                               : cv::format("-%02ld:%02ld.%ld", minutes, secs, tenths % 10);
    }
    void prune(std::deque<Sample> &samples, Clock::time_point now) {
        while (!samples.empty() && seconds(now - samples.front().time) > history_seconds_) samples.pop_front();
    }
    static void text(cv::Mat &image, const std::string &value, cv::Point at, cv::Scalar color, double scale=.48) {
        cv::putText(image,value,at,cv::FONT_HERSHEY_SIMPLEX,scale,color,1,cv::LINE_AA);
    }
    // Chinese when OpenCV FreeType and a CJK font are available; descriptive
    // English remains usable on deployments without the optional font support.
    static void label(cv::Mat &image, const std::string &zh, const std::string &en,
                      cv::Point at, cv::Scalar color, int height) {
#ifdef AUTO_AIM_DEBUG_CJK
        static const auto font = []() -> cv::Ptr<cv::freetype::FreeType2> {
            for (const auto *path : {"/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                                     "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf"}) {
                if (!std::filesystem::exists(path)) continue;
                try { auto face=cv::freetype::createFreeType2(); face->loadFontData(path,0); return face; }
                catch (const cv::Exception &) {}
            }
            return {};
        }();
        if (font) { font->putText(image,zh,at,height,color,-1,cv::LINE_AA,true); return; }
#endif
        text(image,en,at,color,height/33.0);
    }
    void panel(cv::Mat &image, const History &histories, Clock::time_point now, bool pitch, cv::Rect plot, double offset) {
        static const std::array<cv::Scalar,3> colors{{{120,220,100},{50,195,255},{255,135,220}}};
        static const std::array<const char *,3> names{{"IMU","Image","Sent"}};
        label(image, pitch ? "俯仰角 Pitch（度）" : "偏航角 Yaw（度）",
              pitch ? "Pitch angle (deg)" : "Yaw angle (deg)", {28,plot.y-80},{230,234,241},25);
        double low=0, high=0;
        bool have=false;
        for (std::size_t i=0; i<3; ++i) {
            const auto &samples=histories[i];
            bool recent=!samples.empty() && fresh(samples.back(), now);
            std::string label=recent ? cv::format("%s: %.2f deg",names[i],pitch?samples.back().pitch:samples.back().yaw)
                                    : std::string(names[i])+": --";
            text(image,label,{420+int(i)*310,plot.y-80},colors[i],.60);
            for (const auto &sample:samples) if(sample.valid) {
                double value=pitch?sample.pitch:sample.yaw;
                if(!have) {low=high=value; have=true;}
                low=std::min(low,value); high=std::max(high,value);
            }
        }
        const auto difference = latest_difference(histories, now);
        const double delta = pitch ? difference.pitch : difference.yaw;
        label(image, difference.valid
            ? cv::format("目标 − 实测（Sent − IMU）：%+.2f 度  |  绝对差：%.2f 度  |  采样时间差：%.1f ms", delta, std::abs(delta), difference.time_skew_ms)
            : "目标 − 实测（Sent − IMU）：—  |  两路无效、未更新或采样时间差超过 50 ms",
            difference.valid
            ? cv::format("Sent - IMU: %+.2f deg | Absolute: %.2f deg | Sample time skew: %.1f ms", delta, std::abs(delta), difference.time_skew_ms)
            : "Sent - IMU: -- | Missing, invalid, stale or sample time skew > 50 ms",
            {145, plot.y-37}, {235,225,180}, 21);
        double middle=(low+high)*.5, span=std::max(5.,(high-low)*.6);
        const double step = tick_step(span*2);
        low=std::floor((middle-span)/step)*step;
        high=std::ceil((middle+span)/step)*step;
        const int intervals = static_cast<int>(std::lround((high-low)/step));
        for(int i=0;i<=intervals;++i) {
            double value = high-i*step;
            if (std::abs(value) < step*1e-8) value=0;
            const int y=plot.y+cvRound(i*plot.height/double(intervals));
            cv::line(image,{plot.x,y},{plot.br().x,y},value == 0 ? cv::Scalar(110,115,125) : cv::Scalar(57,63,73));
            cv::line(image,{plot.x-6,y},{plot.x,y},{180,191,205});
            const std::string tick = cv::format("%+.2f", value);
            const int width = cv::getTextSize(tick,cv::FONT_HERSHEY_SIMPLEX,.48,1,nullptr).width;
            text(image,tick,{plot.x-14-width,y+5},{190,201,215});
        }
        double major_step=60;
        for (double step : {.1,.2,.5,1.,2.,5.,10.,15.,30.,60.})
            if (step>=view_seconds_/10) {major_step=step; break;}
        const double minor_step=major_step/5;
        const double left_age=offset+view_seconds_;
        const double first_tick=std::ceil((offset-1e-9)/minor_step)*minor_step;
        for(double age=first_tick;age<=left_age+minor_step*1e-8;age+=minor_step) {
            const int x=plot.x+cvRound((left_age-age)*plot.width/view_seconds_);
            const bool major=std::abs(age/major_step-std::round(age/major_step))<1e-6;
            cv::line(image,{x,plot.y},{x,plot.br().y},major?cv::Scalar(57,63,73):cv::Scalar(37,42,49));
            if (!major) continue;
            const std::string tick=time_tick(age);
            const int width=cv::getTextSize(tick,cv::FONT_HERSHEY_SIMPLEX,.43,1,nullptr).width;
            text(image,tick,{x-width/2,plot.br().y+25},{190,201,215},.43);
        }
        label(image,"距实时/冻结参考点的时间（分:秒）；00:00 为参考点",
              "Time before live/frozen reference (min:sec); 00:00 = reference",
              {plot.x+230,plot.br().y+54},{180,191,205},20);
        for(std::size_t i=0;i<3;++i) {
            const Sample *previous=nullptr;
            std::vector<cv::Point> path;
            int bucket_x=-1, bucket_low=0, bucket_high=0;
            cv::Point bucket_last;
            auto flush_bucket = [&] {
                if (bucket_x < 0) return;
                path.emplace_back(bucket_x, bucket_low);
                if (bucket_high != bucket_low) path.emplace_back(bucket_x, bucket_high);
                path.push_back(bucket_last);
                bucket_x=-1;
            };
            auto flush_path = [&] {
                flush_bucket();
                if (path.size()>1) cv::polylines(image,path,false,colors[i],2,cv::LINE_AA);
                else if (!path.empty()) cv::circle(image,path.front(),2,colors[i],cv::FILLED,cv::LINE_AA);
                path.clear();
            };
            for(const auto &sample:histories[i]) {
                double age=seconds(now-sample.time);
                if(!sample.valid || age<0 || age>view_seconds_) {flush_path(); previous=nullptr; continue;}
                double value=pitch?sample.pitch:sample.yaw;
                cv::Point point(plot.x+cvRound((view_seconds_-age)*plot.width/view_seconds_),
                                plot.y+cvRound((high-value)*plot.height/(high-low)));
                bool connect=previous && seconds(sample.time-previous->time)<=.25 &&
                    (i==0 || previous->target_id==sample.target_id) &&
                    (pitch || std::abs(sample.yaw-previous->yaw)<=180);
                if (!connect) flush_path();
                if (bucket_x != point.x) {
                    flush_bucket();
                    path.push_back(point);
                    bucket_x=point.x; bucket_low=bucket_high=point.y;
                }
                bucket_low=std::min(bucket_low, point.y);
                bucket_high=std::max(bucket_high, point.y);
                bucket_last=point;
                previous=&sample;
            }
            flush_path();
        }
    }
};
inline AnglePlot &instance() {static AnglePlot plot; return plot;}
}
#endif
