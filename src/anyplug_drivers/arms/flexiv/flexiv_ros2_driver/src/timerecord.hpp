#include <chrono>
#include <vector>
#include <iostream>
#include <stdio.h>
#include <thread>
#include <memory>

#define _TIMER_RECORD_INFO(fmt, ...) // printf("[TimeRecord] " fmt "\n", ##__VA_ARGS__)

namespace helper
{
class TimeRecord
{
public:
    explicit TimeRecord() {
        for(int i =0;i<10;i++)
        {
            time_points_.push_back(0);
        }   
    }

    virtual ~TimeRecord()
    {
    }
    void reset()
    {
        max_handler_time_ = 0;
        min_handler_time_ = 1000000;
        max_cycle_dt_ = 0;
        min_cycle_dt_ = 1000000;

        for(auto &t : time_points_)
        {
            t = 0;
        }
        last_start_time_points_ = 0;
    }
    size_t size() const
    {
        return time_points_.size();
    }

    void timesRecord(uint32_t index)
    {
        if(index >= time_points_.size()) {
            return;
        }
        time_points_[index] = std::chrono::steady_clock::now().time_since_epoch().count();
    }

    void timerStatistic(bool do_print=false)
    {
        timesRecord(size()-1);
        int has_new = 0;
        auto handle_time = time_points_[size()-1]- time_points_[0];

        if(handle_time > max_handler_time_)
        {
            max_handler_time_ = handle_time;
            has_new = 1;            
        }
        if(handle_time < min_handler_time_)
        {
            min_handler_time_ = handle_time;
            has_new = 1;
        }

        if(last_start_time_points_ != 0)
        {
            auto dt = time_points_.front() - last_start_time_points_;
            if(dt > max_cycle_dt_)
            {
                max_cycle_dt_ = dt;
                has_new = 1;            
            }
            if(dt < min_cycle_dt_)
            {
                min_cycle_dt_ = dt;
                has_new = 1;
            }
        }
        last_start_time_points_ = time_points_.front();

        if(has_new || do_print)
        {
            _TIMER_RECORD_INFO("handle_time max:%lu\t min:%lu",max_handler_time_,min_handler_time_);
            _TIMER_RECORD_INFO("   cycle_dt max:%lu\t min:%lu",max_cycle_dt_,min_cycle_dt_);
            for(size_t i = 0;i < time_points_.size();i++)
            {
                if(time_points_[i] != 0)
                {
                    _TIMER_RECORD_INFO("%ld\t %ld",i,time_points_[i]);
                }
            }
        }
    }



private:
    std::vector<uint64_t> time_points_;
    uint64_t last_start_time_points_ = 0;

    uint64_t max_handler_time_ = 0;
    uint64_t min_handler_time_ = 1000000;
    uint64_t max_cycle_dt_ = 0;
    uint64_t min_cycle_dt_ = 1000000;
};

} // namespace helper
