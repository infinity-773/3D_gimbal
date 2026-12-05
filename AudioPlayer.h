#pragma once

// 独立音频播放模块：不依赖项目内任何其他头文件，也不引入新的库依赖。
// 通过调用系统自带的 ffplay、mpg123、paplay（优先兼容 MP3）或 aplay 播放，
// 播放全部在子进程/独立线程中进行，不会阻塞视觉主循环。
// 找不到播放器或音频文件时静默降级（只在首次打印一次警告）。

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef __linux__
#include <fcntl.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

class AudioPlayer
{
public:
    struct Config
    {
        std::string bgmPath = "";                  // 背景音乐；为空时不播放
        // 第 1~5 次命中对应的音效；文件名需与 voices 目录中的实际 MP3 保持一致。
        std::vector<std::string> hitPaths = {
            "voices/01【播报】一破 卧龙出山.mp3",
            "voices/02【播报】双连 一战成名.mp3",
            "voices/03【播报】三连 举世皆惊.mp3",
            "voices/04【播报】四连 天下无敌.mp3",
            "voices/05【播报】五连 诛天灭地.mp3"};
        double volume = 1.0;                      // 0.0 ~ 1.0
        int hitMinIntervalMs = 80;                // 命中音效最小间隔，防止连发叠音
        int maxConcurrentEffects = 4;             // 同时存在的音效进程上限
    };

    AudioPlayer() : AudioPlayer(Config{}) {}
    explicit AudioPlayer(Config config) : config_(std::move(config)) {}
    ~AudioPlayer() { stop(); }

    AudioPlayer(const AudioPlayer&) = delete;
    AudioPlayer& operator=(const AudioPlayer&) = delete;

    // 启动后台线程（负责循环 BGM 与回收音效子进程）。重复调用无副作用。
    void start()
    {
#ifdef __linux__
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_)
            return;
        backend_ = detectBackend();
        if (backend_.empty())
            std::cerr << "[AudioPlayer] 未找到 ffplay/mpg123/paplay/aplay，音频已禁用。\n";
        running_ = true;
        worker_ = std::thread([this] { run(); });
#endif
    }

    // 停止所有声音并结束后台线程。
    void stop()
    {
#ifdef __linux__
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!running_)
                return;
            running_ = false;
            bgmEnabled_ = false;
        }
        cv_.notify_all();
        if (worker_.joinable())
            worker_.join();
        std::lock_guard<std::mutex> lock(mutex_);
        killAll();
#endif
    }

    void startBackgroundMusic()
    {
        setBackgroundMusic(true);
    }

    void stopBackgroundMusic()
    {
        setBackgroundMusic(false);
    }

    // 播放第 level（从 1 开始）次命中的音效；线程安全，立即返回。
    void playHit(int level)
    {
#ifdef __linux__
        if (level < 1 || config_.hitPaths.empty())
            return;
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        const std::size_t slot = std::min(static_cast<std::size_t>(level),
                                          config_.hitPaths.size()) - 1;
        const std::string& hitPath = config_.hitPaths[slot];
        if (hitWarned_.size() != config_.hitPaths.size())
            hitWarned_.assign(config_.hitPaths.size(), 0);
        bool warnedFlag = hitWarned_[slot] != 0;
        const bool readable = running_ && !backend_.empty() && fileReadable(hitPath, warnedFlag);
        hitWarned_[slot] = warnedFlag;
        if (!readable)
            return;
        if (now - lastHitAt_ < std::chrono::milliseconds(config_.hitMinIntervalMs))
            return;
        reapLocked();
        if (static_cast<int>(effectPids_.size()) >= config_.maxConcurrentEffects)
            return;
        const pid_t pid = spawn(hitPath);
        if (pid > 0)
        {
            effectPids_.push_back(pid);
            lastHitAt_ = now;
        }
#endif
    }

private:
#ifdef __linux__
    static bool commandExists(const char* name)
    {
        const char* path = std::getenv("PATH");
        if (!path)
            return false;
        std::string dirs = path;
        std::size_t begin = 0;
        while (begin <= dirs.size())
        {
            std::size_t end = dirs.find(':', begin);
            if (end == std::string::npos)
                end = dirs.size();
            const std::string candidate = dirs.substr(begin, end - begin) + "/" + name;
            if (::access(candidate.c_str(), X_OK) == 0)
                return true;
            begin = end + 1;
        }
        return false;
    }

    static std::string detectBackend()
    {
        if (commandExists("ffplay"))
            return "ffplay";
        if (commandExists("mpg123"))
            return "mpg123";
        if (commandExists("paplay"))
            return "paplay";
        if (commandExists("aplay"))
            return "aplay";
        return {};
    }

    static bool fileReadable(const std::string& path, bool& warned)
    {
        if (path.empty())
            return false;
        if (::access(path.c_str(), R_OK) == 0)
            return true;
        if (!warned)
        {
            warned = true;
            std::cerr << "[AudioPlayer] 找不到音频文件: " << path << "\n";
        }
        return false;
    }

    // 调用方需持有 mutex_（读取 backend_/config_）。
    pid_t spawn(const std::string& file) const
    {
        std::vector<std::string> args;
        if (backend_ == "ffplay")
        {
            const int volume = static_cast<int>(
                std::clamp(config_.volume, 0.0, 1.0) * 100.0);
            args = {"ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet",
                    "-volume", std::to_string(volume), file};
        }
        else if (backend_ == "mpg123")
        {
            args = {"mpg123", "-q", file};
        }
        else if (backend_ == "paplay")
        {
            const int volume = static_cast<int>(
                std::clamp(config_.volume, 0.0, 1.0) * 65536.0);
            args = {"paplay", "--volume=" + std::to_string(volume), file};
        }
        else
        {
            args = {"aplay", "-q", file};
        }
        std::vector<char*> argv;
        for (auto& arg : args)
            argv.push_back(arg.data());
        argv.push_back(nullptr);

        const pid_t pid = ::fork();
        if (pid == 0)
        {
            // 主进程异常退出时，子进程随之终止，避免残留的声音。
            ::prctl(PR_SET_PDEATHSIG, SIGTERM);
            const int devNull = ::open("/dev/null", O_RDWR);
            if (devNull >= 0)
            {
                ::dup2(devNull, STDIN_FILENO);
                ::dup2(devNull, STDOUT_FILENO);
                ::dup2(devNull, STDERR_FILENO);
            }
            ::execvp(argv[0], argv.data());
            ::_exit(127);
        }
        return pid;
    }

    void setBackgroundMusic(bool enabled)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        bgmEnabled_ = enabled;
        if (!enabled && bgmPid_ > 0)
            ::kill(bgmPid_, SIGTERM);
        cv_.notify_all();
    }

    void reapLocked()
    {
        effectPids_.erase(
            std::remove_if(effectPids_.begin(), effectPids_.end(),
                           [](pid_t pid) { return ::waitpid(pid, nullptr, WNOHANG) != 0; }),
            effectPids_.end());
        if (bgmPid_ > 0 && ::waitpid(bgmPid_, nullptr, WNOHANG) != 0)
            bgmPid_ = -1;
    }

    void killAll()
    {
        for (const pid_t pid : effectPids_)
        {
            ::kill(pid, SIGTERM);
            ::waitpid(pid, nullptr, 0);
        }
        effectPids_.clear();
        if (bgmPid_ > 0)
        {
            ::kill(bgmPid_, SIGTERM);
            ::waitpid(bgmPid_, nullptr, 0);
            bgmPid_ = -1;
        }
    }

    void run()
    {
        std::unique_lock<std::mutex> lock(mutex_);
        while (running_)
        {
            reapLocked();
            if (bgmEnabled_ && bgmPid_ <= 0 && !backend_.empty() &&
                fileReadable(config_.bgmPath, bgmWarned_))
            {
                bgmPid_ = spawn(config_.bgmPath);
                // fork 失败时，等待一段时间再重试，避免空转。
                if (bgmPid_ <= 0)
                    cv_.wait_for(lock, std::chrono::seconds(2));
            }
            cv_.wait_for(lock, std::chrono::milliseconds(100));
        }
    }

    std::string backend_;
    std::vector<pid_t> effectPids_;
    pid_t bgmPid_ = -1;
    std::chrono::steady_clock::time_point lastHitAt_{};
    std::vector<char> hitWarned_;
    bool bgmWarned_ = false;
    bool bgmEnabled_ = false;
    bool running_ = false;
    std::thread worker_;
    std::mutex mutex_;
    std::condition_variable cv_;
#endif
    Config config_;
};

// 命中边沿检测：输入每帧各目标的"已激活"状态，返回本帧命中后的已命中数（1~N），无新命中返回 0。
// 激活数增加视为命中；一轮全部命中后目标会被整体清零，该情况（n-1 -> 0）按第 N 次命中返回。
class HitEdgeDetector
{
public:
    int update(const std::vector<bool>& active)
    {
        const std::size_t count = static_cast<std::size_t>(
            std::count(active.begin(), active.end(), true));
        const std::size_t total = active.size();
        int hitLevel = 0;
        if (total > 0 && total == lastTotal_)
        {
            if (count > lastCount_)
                hitLevel = static_cast<int>(count);
            else if (count == 0 && lastCount_ + 1 == total)
                hitLevel = static_cast<int>(total);
        }
        lastCount_ = count;
        lastTotal_ = total;
        return hitLevel;
    }

private:
    std::size_t lastCount_ = 0;
    std::size_t lastTotal_ = 0;
};

// 对外的一站式入口：首次 update 时自动启动并循环背景音乐，之后每帧传入各目标标记
// （任意带 bool 成员 active 的元素容器），检测到命中即播放对应次数的音效。
class HitSound
{
public:
    explicit HitSound(AudioPlayer::Config config = {}) : player_(std::move(config)) {}

    template <class Markers>
    void update(const Markers& markers)
    {
        if (!started_)
        {
            started_ = true;
            player_.start();
            player_.startBackgroundMusic();
        }
        std::vector<bool> active;
        for (const auto& marker : markers)
            active.push_back(marker.active);
        if (const int level = detector_.update(active))
            player_.playHit(level);
    }

private:
    AudioPlayer player_;
    HitEdgeDetector detector_;
    bool started_ = false;
};
