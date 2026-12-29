#pragma once
#include <chrono>
#include <stdexcept>
#ifdef _WIN32
#include <windows.h>
#include <cstdio>
#include <string>
#else
#include <condition_variable>
#include <mutex>
#endif

namespace leg {
class WakeTimer {
#ifdef _WIN32
    HANDLE wake_=nullptr,timer_=nullptr;
    static std::runtime_error error(const char* operation) {
        return std::runtime_error(std::string(operation)+" failed (Windows error "+std::to_string(GetLastError())+").");
    }
#else
    std::mutex mutex_;
    std::condition_variable wake_;
    bool notified_=false;
#endif
public:
    WakeTimer() {
#ifdef _WIN32
        wake_=CreateEventW(nullptr,FALSE,FALSE,nullptr);
        if(!wake_) throw error("Creating worker wake event");
#endif
    }
    ~WakeTimer() {
#ifdef _WIN32
        if(timer_) CloseHandle(timer_);
        CloseHandle(wake_);
#endif
    }
    WakeTimer(const WakeTimer&)=delete;
    WakeTimer& operator=(const WakeTimer&)=delete;
    void notify() noexcept {
#ifdef _WIN32
        if(!SetEvent(wake_)) std::fprintf(stderr,"Worker wake failed (Windows error %lu).\n",GetLastError());
#else
        { std::lock_guard<std::mutex> g(mutex_); notified_=true; }
        wake_.notify_one();
#endif
    }
    void wait_for(std::chrono::nanoseconds duration) {
        if(duration<=std::chrono::nanoseconds::zero()) return;
#ifdef _WIN32
        if(!timer_) {
            // Unlike Sleep/condition-variable timeouts, this does not round sub-ms polls to a scheduler tick.
            timer_=CreateWaitableTimerExW(nullptr,nullptr,CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,TIMER_MODIFY_STATE|SYNCHRONIZE);
            if(!timer_) throw error("Creating high-resolution timer (Windows 10 1803+ required)");
        }
        LARGE_INTEGER due{};
        due.QuadPart=-(duration.count()/100+(duration.count()%100!=0));
        if(!SetWaitableTimer(timer_,&due,0,nullptr,nullptr,FALSE)) throw error("Setting high-resolution timer");
        HANDLE handles[]={wake_,timer_};
        auto result=WaitForMultipleObjects(2,handles,FALSE,INFINITE);
        if(result!=WAIT_OBJECT_0 && result!=WAIT_OBJECT_0+1) throw error("Waiting for worker timer");
#else
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait_for(lock,duration,[&]{return notified_;});
        notified_=false;
#endif
    }
};
}
