#ifndef AUTO_AIM_DEBUG_WORLD_PLOT_HPP
#define AUTO_AIM_DEBUG_WORLD_PLOT_HPP
#include "debug_gui.hpp"
#include <array>
#include <atomic>
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#ifdef AUTO_AIM_DEBUG_CJK
#include <opencv2/freetype.hpp>
#endif

namespace debug_world_plot {
using Clock = std::chrono::steady_clock;
struct Sample {
    Clock::time_point time;
    std::array<double, 3> xyz;
    bool valid;
    int target_id;
};
// Producers only append measurements; rendering and HighGUI belong to main.
class WorldPlot {
public:
    using History = std::deque<Sample>;
    static constexpr std::size_t max_samples = 60000;
    void configure(bool enabled, double seconds = 300,
                   std::filesystem::path save_directory = "debug_world_curves") {
        if (!std::isfinite(seconds) || seconds < 1 || seconds > 600)
            throw std::invalid_argument("world_xyz_plot_history_seconds must be in [1, 600]");
        std::lock_guard<std::mutex> lock(mutex_);
        seconds_ = seconds;
        view_seconds_ = std::min(30.0, seconds);
        live_ = true;
        frozen_history_.clear();
        drag_ = 0;
        window_initialized_ = false;
        save_directory_ = std::move(save_directory);
        export_status_.clear();
        history_.clear();
        next_render_ = {};
        enabled_.store(enabled);
    }
    bool enabled() const { return enabled_.load(); }
    void push(double x, double y, double z, bool valid, int id = 0,
              Clock::time_point time = Clock::now()) {
        if (!enabled()) return;
        valid = valid && std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
        std::lock_guard<std::mutex> lock(mutex_);
        history_.push_back({time, {x,y,z}, valid, id});
        prune(time);
    }
    History snapshot(Clock::time_point now = Clock::now()) {
        std::lock_guard<std::mutex> lock(mutex_);
        prune(now);
        return history_;
    }
    static bool connected(const Sample &a, const Sample &b) {
        const double gap = std::chrono::duration<double>(b.time-a.time).count();
        return a.valid && b.valid && a.target_id == b.target_id && gap >= 0 && gap <= 0.25;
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
        view_seconds_ = std::clamp(view_seconds_*factor, 1.0, seconds_);
        view_end_ = anchor + duration(view_seconds_*(1-anchor_fraction));
        clamp_view();
        next_render_ = {};
    }
    void pan(double delta_seconds, Clock::time_point now = Clock::now()) {
        if (!std::isfinite(delta_seconds)) return;
        pause(now);
        view_end_ += duration(std::clamp(delta_seconds,-seconds_,seconds_));
        clamp_view();
        next_render_ = {};
    }
    void overview() {
        view_seconds_ = seconds_;
        if (!live_) view_end_ = frozen_at_;
        next_render_ = {};
    }
    History visible_history(Clock::time_point now = Clock::now()) {
        if (!live_) return select_view(frozen_history_,view_end_);
        std::lock_guard<std::mutex> lock(mutex_);
        prune(now);
        return select_view(history_,now);
    }
    cv::Mat render(Clock::time_point now = Clock::now()) {
        return render_view(visible_history(now), live_ ? now : view_end_, view_offset(now));
    }
    cv::Mat render(const History &data, Clock::time_point end) const {
        return render_view(select_view(data,end), end, 0);
    }
    std::filesystem::path save(Clock::time_point now = Clock::now()) {
        const auto reference=live_?now:frozen_at_;
        const auto end=live_?now:view_end_;
        auto full=live_?snapshot(now):frozen_history_;
        discard_future(full,reference);
        const auto base=std::filesystem::absolute(save_directory_);
        std::filesystem::create_directories(base);
        std::filesystem::path directory;
        do { directory=base/("world_xyz_"+std::to_string(export_count_++)); }
        while (!std::filesystem::create_directory(directory));
        if (!cv::imwrite((directory/"plot.png").string(),render_view(select_view(full,end),end,seconds(reference-end))))
            throw std::runtime_error("could not save plot.png");
        std::ofstream csv;
        csv.exceptions(std::ios::badbit|std::ios::failbit);
        csv.open(directory/"data.csv");
        csv << "time_seconds,x_m,y_m,z_m,valid,target_id\n" << std::setprecision(17);
        for (const auto &sample:full)
            csv << seconds(sample.time-reference) << ',' << sample.xyz[0] << ',' << sample.xyz[1]
                << ',' << sample.xyz[2] << ',' << int(sample.valid) << ',' << sample.target_id << '\n';
        csv.close();
        std::ofstream metadata;
        metadata.exceptions(std::ios::badbit|std::ios::failbit);
        metadata.open(directory/"view.txt");
        metadata << std::setprecision(17)
            << "time_seconds: relative to live/frozen snapshot reference\n"
            << "view_start_seconds: " << seconds(end-reference)-view_seconds_ << '\n'
            << "view_end_seconds: " << seconds(end-reference) << '\n'
            << "view_span_seconds: " << view_seconds_ << '\n'
            << "mode: " << (live_?"live":"frozen") << '\n'
            << "XYZ meters: left, forward, down; origin defined by camera extrinsics\n"
            << "PNG: visible viewport; CSV: full retained buffer including invalid samples\n";
        metadata.close();
        export_status_=directory.filename().string();
        std::cout << "[world_xyz_curves] Saved PNG, CSV and metadata: " << directory << '\n';
        next_render_={};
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
                std::cerr << "[world_xyz_curves] Save failed: " << error.what() << '\n';
            }
            break;
        }
    }
    void handle_mouse(int event, int x, int y, int flags, Clock::time_point now = Clock::now()) {
        const cv::Point point(x,y);
        const bool in_plot = axis_plot(0).contains(point) || axis_plot(1).contains(point) || axis_plot(2).contains(point);
        if (event == cv::EVENT_MOUSEWHEEL && in_plot) {
            const int delta=cv::getMouseWheelDelta(flags);
            if (!delta) return;
            if (flags & cv::EVENT_FLAG_SHIFTKEY) pan((delta>0?-1:1)*view_seconds_*.2,now);
            else zoom(delta>0?.75:1/.75, (x-axis_plot(0).x)/double(axis_plot(0).width),now);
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
                view_end_=drag_start_end_-duration((x-drag_start_x_)*view_seconds_/axis_plot(0).width);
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
            cv::setWindowTitle(window_name,"测量装甲板世界坐标曲线");
            cv::resizeWindow(window_name,1200,1000);
            cv::setMouseCallback(window_name,[](int event,int x,int y,int flags,void *context) {
                try { static_cast<WorldPlot *>(context)->handle_mouse(event,x,y,flags); }
                catch (const std::exception &error) { std::cerr << "[world_xyz_curves] " << error.what() << '\n'; }
            },this);
            debug_gui::set_key_handler(window_name,[this](int key){handle_key(key);});
            std::cout << "[world_xyz_curves] Save directory: " << std::filesystem::absolute(save_directory_)
                      << "; wheel zoom, drag pan, Space pause, L live, O overview, S save PNG+CSV\n";
            window_initialized_=true;
        }
        const auto now = Clock::now();
        if (now < next_render_) return;
        next_render_ = now + std::chrono::milliseconds(100);
        debug_gui::publish(window_name, render(now));
    }
private:
    // Same optional FreeType/font support as the existing angle curve window.
    static void label(cv::Mat &image, const std::string &zh, const std::string &en,
                      cv::Point at, cv::Scalar color, int height=19) {
#ifdef AUTO_AIM_DEBUG_CJK
        static const auto font = []() -> cv::Ptr<cv::freetype::FreeType2> {
            for (const auto *path : {"/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                                     "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf"}) {
                if (!std::filesystem::exists(path)) continue;
                try {
                    auto face=cv::freetype::createFreeType2();
                    face->loadFontData(path,0);
                    return face;
                } catch (const cv::Exception &) {}
            }
            return {};
        }();
        if (font) {
            font->putText(image,zh,at,height,color,-1,cv::LINE_AA,true);
            return;
        }
#endif
        cv::putText(image,en,at,cv::FONT_HERSHEY_SIMPLEX,height/33.0,color,1,cv::LINE_AA);
    }
    static constexpr const char *window_name="armor_world_xyz";
    bool live_=true, window_initialized_=false;
    double view_seconds_=30;
    History frozen_history_;
    Clock::time_point frozen_at_{},view_end_{},drag_start_end_{};
    int drag_=0,drag_start_x_=0;
    std::filesystem::path save_directory_{"debug_world_curves"};
    std::string export_status_;
    std::size_t export_count_=0;
    static cv::Rect axis_plot(int axis) { return {145,300+axis*265,1255,140}; }
    static cv::Rect timeline() { return {145,1070,1255,18}; }
    static cv::Rect button(int index) { return {28+index*225,194,210,34}; }
    static double seconds(Clock::duration value) { return std::chrono::duration<double>(value).count(); }
    static Clock::duration duration(double value) {
        return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(value));
    }
    void clamp_view() {
        view_end_=std::clamp(view_end_,frozen_at_-duration(seconds_-view_seconds_),frozen_at_);
    }
    History select_view(const History &data, Clock::time_point end) const {
        History result;
        const auto begin=end-duration(view_seconds_);
        for (const auto &sample:data)
            if (sample.time>=begin && sample.time<=end) result.push_back(sample);
        return result;
    }
    static void discard_future(History &data,Clock::time_point reference) {
        while (!data.empty() && data.back().time>reference) data.pop_back();
    }
    void scrub(int x) {
        const double fraction=std::clamp((x-timeline().x)/double(timeline().width),0.0,1.0);
        view_end_=frozen_at_-duration(seconds_*(1-fraction)-view_seconds_*.5);
        clamp_view();
        next_render_={};
    }
    static void text(cv::Mat &image,const std::string &value,cv::Point at,cv::Scalar color,double scale=.48) {
        cv::putText(image,value,at,cv::FONT_HERSHEY_SIMPLEX,scale,color,1,cv::LINE_AA);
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
    cv::Mat render_view(const History &data,Clock::time_point end,double offset) const {
        cv::Mat image(1200,1440,CV_8UC3,cv::Scalar(22,25,31));
        label(image,"装甲板世界坐标调试 / XYZ","Measured armor world position / XYZ",{28,38},{235,239,247},27);
        label(image,cv::format("缓存 %.0f 秒 | 当前视窗 %.1f 秒 | %s | 单位：米",seconds_,view_seconds_,
              live_?"实时跟随":"历史查看（数值对应窗口右端）"),
              cv::format("Buffer %.0f s | View %.1f s | %s | meters",seconds_,view_seconds_,live_?"LIVE":"FROZEN"),
              {28,75},{180,191,205},21);
        label(image,"黄色 X：左向位置，向左为正、向右为负","Yellow X: left positive, right negative",{28,113},{50,195,255},21);
        label(image,"绿色 Y：前向位置，向前为正、向后为负","Green Y: forward positive, backward negative",{28,146},{120,220,100},21);
        label(image,"紫色 Z：下向位置，向下为正、向上为负；方向以固定姿态参考系为准",
              "Purple Z: down positive, up negative; fixed attitude reference",{28,179},{255,135,220},21);
        const char *zh[]={"放大 +","缩小 -",live_?"暂停 / 空格":"继续 / 空格","回到实时 L","全览缓存 O","另存快照 / S"};
        const char *en[]={"Zoom +","Zoom -",live_?"Pause / Space":"Resume / Space","Live L","Overview O","Save snapshot / S"};
        for(int i=0;i<6;++i) {
            cv::rectangle(image,button(i),{65,73,85},cv::FILLED);
            label(image,zh[i],en[i],{button(i).x+12,button(i).y+25},{225,232,242},19);
        }
        for(int axis=0;axis<3;++axis) panel(image,data,end,axis,offset);
        label(image,"历史导航：左侧更早，右侧最新；点击或拖动滑条回看",
              "History: older left, newest right; click / drag to browse",{145,1056},{180,191,205},19);
        cv::rectangle(image,timeline(),{55,62,73},cv::FILLED);
        const int left=timeline().x+cvRound((seconds_-offset-view_seconds_)/seconds_*timeline().width);
        const int right=timeline().x+cvRound((seconds_-offset)/seconds_*timeline().width);
        cv::rectangle(image,{left,timeline().y,std::max(3,right-left),timeline().height},{160,125,80},cv::FILLED);
        label(image,"滚轮缩放 | 拖动曲线平移 | Shift+滚轮或 A/D 平移 | 暂停时仍采样，冻结快照保留至恢复实时",
              "Wheel zoom | Drag pan | Shift+wheel or A/D pan | Sampling continues while frozen",
              {28,1120},{180,191,205},19);
        label(image,"曲线为测量装甲板位置；无新测量、目标编号切换或采样间隔超过 250 ms 时断线",
              "Measured armor position; gaps for missing measurements, ID changes or >250ms gaps",
              {28,1153},{180,191,205},19);
        label(image,export_status_.empty()?"S 保存当前视窗 PNG、缓存 CSV 和时间说明；输出目录见终端":"保存结果："+export_status_+"（完整路径见终端）",
              export_status_.empty()?"S saves viewport PNG, buffered CSV and view metadata; directory in terminal":"Save: "+export_status_,
              {28,1185},{185,215,190},18);
        return image;
    }
    void panel(cv::Mat &image,const History &data,Clock::time_point end,int axis,double offset) const {
        const auto plot=axis_plot(axis);
        const cv::Scalar colors[]={{50,195,255},{120,220,100},{255,135,220}};
        const char *titles[]={"左向位置 X（米）","前向位置 Y（米）","下向位置 Z（米）"};
        label(image,titles[axis],std::string(1,"XYZ"[axis])+" (m)",{28,plot.y-42},{230,234,241},25);
        const bool fresh=!data.empty() && data.back().valid && seconds(end-data.back().time)>=0 && seconds(end-data.back().time)<=.25;
        text(image,fresh?cv::format("%c: %+.3f m","XYZ"[axis],data.back().xyz[axis]):std::string(1,"XYZ"[axis])+": --",
             {500,plot.y-42},colors[axis],.60);
        label(image,fresh?cv::format("目标编号：%d",data.back().target_id):"当前无新测量",
              fresh?cv::format("Target ID: %d",data.back().target_id):"No fresh measurement",{1000,plot.y-42},{180,191,205},20);
        double low=0,high=0;
        bool found=false;
        for(const auto &sample:data) if(sample.valid) {
            const double value=sample.xyz[axis];
            if(!found) {low=high=value;found=true;}
            low=std::min(low,value); high=std::max(high,value);
        }
        const double middle=(low+high)*.5,span=std::max(.05,(high-low)*.6);
        const double step=tick_step(span*2);
        low=std::floor((middle-span)/step)*step;
        high=std::ceil((middle+span)/step)*step;
        const int intervals=int(std::lround((high-low)/step));
        for(int i=0;i<=intervals;++i) {
            double value=high-i*step;
            if(std::abs(value)<step*1e-8) value=0;
            const int y=plot.y+cvRound(i*plot.height/double(intervals));
            cv::line(image,{plot.x,y},{plot.br().x,y},value==0?cv::Scalar(110,115,125):cv::Scalar(57,63,73));
            const auto tick=cv::format("%+.3f",value);
            const int width=cv::getTextSize(tick,cv::FONT_HERSHEY_SIMPLEX,.48,1,nullptr).width;
            text(image,tick,{plot.x-14-width,y+5},{190,201,215});
        }
        double major_step=60;
        for(double candidate:{.1,.2,.5,1.,2.,5.,10.,15.,30.,60.})
            if(candidate>=view_seconds_/10) {major_step=candidate;break;}
        const double minor_step=major_step/5,left_age=offset+view_seconds_;
        for(double age=std::ceil((offset-1e-9)/minor_step)*minor_step;age<=left_age+minor_step*1e-8;age+=minor_step) {
            const int x=plot.x+cvRound((left_age-age)*plot.width/view_seconds_);
            const bool major=std::abs(age/major_step-std::round(age/major_step))<1e-6;
            cv::line(image,{x,plot.y},{x,plot.br().y},major?cv::Scalar(57,63,73):cv::Scalar(37,42,49));
            if(major) {
                const auto tick=time_tick(age);
                const int width=cv::getTextSize(tick,cv::FONT_HERSHEY_SIMPLEX,.43,1,nullptr).width;
                text(image,tick,{x-width/2,plot.br().y+25},{190,201,215},.43);
            }
        }
        label(image,"距实时/冻结参考点的时间（分:秒）；00:00 为参考点",
              "Time before live/frozen reference (min:sec); 00:00 = reference",
              {plot.x+230,plot.br().y+54},{180,191,205},20);
        auto point=[&](const Sample &sample) {
            return cv::Point(plot.x+cvRound((1-seconds(end-sample.time)/view_seconds_)*plot.width),
                plot.br().y-cvRound((sample.xyz[axis]-low)/(high-low)*plot.height));
        };
        // Preserve extrema while reducing dense samples to each screen column.
        const Sample *previous=nullptr;
        std::vector<cv::Point> path;
        int bucket_x=-1,bucket_low=0,bucket_high=0;
        cv::Point bucket_last;
        auto flush_bucket=[&] {
            if(bucket_x<0) return;
            path.emplace_back(bucket_x,bucket_low);
            if(bucket_high!=bucket_low) path.emplace_back(bucket_x,bucket_high);
            path.push_back(bucket_last);
            bucket_x=-1;
        };
        auto flush_path=[&] {
            flush_bucket();
            if(path.size()>1) cv::polylines(image,path,false,colors[axis],2,cv::LINE_AA);
            else if(!path.empty()) cv::circle(image,path.front(),2,colors[axis],-1,cv::LINE_AA);
            path.clear();
        };
        for(const auto &sample:data) {
            if(!sample.valid) {flush_path();previous=nullptr;continue;}
            const auto p=point(sample);
            if(!previous || !connected(*previous,sample)) flush_path();
            if(bucket_x!=p.x) {
                flush_bucket();
                path.push_back(p);
                bucket_x=p.x; bucket_low=bucket_high=p.y;
            }
            bucket_low=std::min(bucket_low,p.y);
            bucket_high=std::max(bucket_high,p.y);
            bucket_last=p;
            previous=&sample;
        }
        flush_path();
    }
    void prune(Clock::time_point now) {
        while (!history_.empty() && (history_.size()>max_samples ||
            std::chrono::duration<double>(now-history_.front().time).count()>seconds_))
            history_.pop_front();
    }
    std::atomic<bool> enabled_{false};
    std::mutex mutex_;
    History history_;
    double seconds_=300;
    Clock::time_point next_render_{};
};
inline WorldPlot &instance() { static WorldPlot plot; return plot; }
} // namespace debug_world_plot
#endif
