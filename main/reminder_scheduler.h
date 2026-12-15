#ifndef REMINDER_SCHEDULER_H
#define REMINDER_SCHEDULER_H

#include <ctime>

inline bool ReminderTaskComesBefore(time_t left_time, bool left_is_replay,
                                    int left_id, time_t right_time,
                                    bool right_is_replay, int right_id) {
    if (left_time != right_time) {
        return left_time < right_time;
    }
    if (left_is_replay != right_is_replay) {
        return !left_is_replay;
    }
    return left_id > right_id;
}

inline bool ReminderTaskShouldDispatch(int reminder_id, time_t task_time,
                                       time_t now, int last_reminder_id,
                                       time_t last_task_time) {
    if (reminder_id <= 0 || task_time == static_cast<time_t>(-1)) {
        return false;
    }
    if (task_time > now) {
        return false;
    }
    return reminder_id != last_reminder_id || task_time != last_task_time;
}

inline bool ReminderPeriodicActionDue(time_t now, time_t last_run,
                                      time_t interval_seconds) {
    if (interval_seconds <= 0) {
        return true;
    }
    return last_run == 0 || now < last_run || now - last_run >= interval_seconds;
}

#endif
