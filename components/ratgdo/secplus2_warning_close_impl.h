#pragma once

// Secplus2WarningClose's definitions, compiled once, by secplus2.cpp, which supplies TAG and the Host

#if defined(RATGDO_IMPL) && defined(RATGDO_USE_WARNING_CLOSE)

#include "esphome/core/helpers.h"
#include "secplus2_warning_close.h"

namespace esphome::ratgdo::secplus2 {

template<typename Host> void Secplus2WarningClose<Host>::set_warning_close_seconds(float seconds) {
  // Not cast before the check: NAN and numbers out of range have no uint16_t
  if (seconds >= WARNING_SECONDS_MIN && seconds <= WARNING_SECONDS_MAX) {
    this->warning_seconds_ = static_cast<uint16_t>(seconds);
  }
}

template<typename Host> const char *Secplus2WarningClose<Host>::warning_refusal_() {
  auto *ratgdo = this->parent_();
  if (ratgdo->effective_door_state() != DoorState::OPEN) {
    return "Not closed: the door is not fully open";
  }
  if (ratgdo->door_command_pending() || this->host_()->door_command_in_flight_() ||
      *ratgdo->motor_state == MotorState::ON) {
    return "Not closed: another door command is running";
  }
  if (*ratgdo->obstruction_state == ObstructionState::OBSTRUCTED) {
    return "Not closed: something blocks the sensor beam";
  }
  switch (*ratgdo->ttc_state) {
    case TtcState::TTC_DISABLED:
      break;
    case TtcState::TTC_UNKNOWN:
      return "Not closed: the opener has not reported its auto close timer";
    case TtcState::TTC_INITIALIZING_ENABLED:
    case TtcState::TTC_INITIALIZING_DISABLED:
      return "Not closed: the opener's timer cannot run now (beam or power)";
    default:
      return "Not closed: Auto close time has to be Off";
  }
  if (this->host_()->ttc_flags_.phase != Host::TtcPhase::IDLE) {
    return "Not closed: an auto close setting is being changed";
  }
  return nullptr;
}

template<typename Host> void Secplus2WarningClose<Host>::warning_not_started_(const char *why) {
  this->parent_()->warning_close_report(why, /* problem= */ true);
}

template<typename Host> void Secplus2WarningClose<Host>::close_with_warning_() {
  if (this->warning_turning_off_()) {
    this->warning_not_started_("Not closed: still turning the last timer off");
    return;
  }
  if (this->warning_close_active_()) {
    ESP_LOGD(TAG, "Warning close: already running");
    return;
  }
  if (const char *why = this->warning_refusal_()) {
    this->warning_not_started_(why);
    return;
  }
  if (!this->host_()->fits_(1)) {
    this->warning_not_started_("Not closed: too much is waiting to go out");
    return;
  }
  // Saved first: after a power cut from here on, the next start turns the timer off
  if (!this->host_()->save_warning_close_(true)) {
    this->warning_not_started_("Not closed: could not save to flash");
    return;
  }
  this->warning_phase_ = WarningPhase::QUEUED;
  this->warning_sent_ = this->warning_seconds_;
  this->warning_seen_ = false;
  this->parent_()->warning_close_report("Starting the warning", false);
  this->host_()->queue_command_(ttc_set_limit_command(this->warning_sent_));
}

template<typename Host> bool Secplus2WarningClose<Host>::cancel_warning_close() {
  if (this->warning_phase_ == WarningPhase::QUEUED) {
    // Never went out: nothing to turn off
    this->host_()->drop_queued_(CommandType::TTC_SET_LIMIT);
    this->warning_phase_ = WarningPhase::IDLE;
    this->host_()->save_warning_close_(false);
    this->parent_()->warning_close_report("Cancelled", false);
    return true;
  }
  if (!this->warning_running_()) {
    return false;
  }
  this->warning_turn_off_("Cancelled", false);
  return true;
}

template<typename Host> bool Secplus2WarningClose<Host>::warning_takes_close() {
  if (!this->warn_before_closing_) {
    return false;
  }
  const DoorState state = this->parent_()->effective_door_state();
  if (closing_or_closed(state)) {
    return false;  // nothing left to warn about
  }
  this->close_with_warning_();
  return true;
}

template<typename Host> bool Secplus2WarningClose<Host>::warning_takes_toggle() {
  if (this->cancel_warning_close()) {
    return true;
  }
  if (!this->warn_before_closing_) {
    return false;
  }
  const DoorState state = this->parent_()->effective_door_state();
  if (state_moving(state) || state == DoorState::CLOSED) {
    return false;  // it opens, stops or turns the door
  }
  // From STOPPED the opener picks the way, which may be down
  this->close_with_warning_();
  return true;
}

template<typename Host> bool Secplus2WarningClose<Host>::warning_takes_move(float position) {
  if (!this->warn_before_closing_ || position >= this->parent_()->door_position) {
    this->cancel_warning_close();
    return false;
  }
  this->warning_not_started_("Not moved: a partial close cannot give the warning");
  return true;
}

template<typename Host> void Secplus2WarningClose<Host>::warning_close_setup_(bool interrupted) {
  if (interrupted) {
    ESP_LOGW(TAG, "Warning close: a restart interrupted one, turning the timer off");
    this->warning_turn_off_("A timer left by a restart was turned off", false);
    this->off_next_ms_ = this->host_()->loop_time_() + OFF_AT_BOOT_MS;
  }
}

template<typename Host> void Secplus2WarningClose<Host>::warning_turn_off_(const char *result, bool problem) {
  this->warning_phase_ = WarningPhase::TURNING_OFF;
  this->warning_result_ = result;
  this->warning_problem_ = problem;
  this->off_tries_ = 0;
  this->off_sent_ = this->off_reported_ = false;
  this->off_door_opening_ = false;
  this->off_next_ms_ = this->host_()->loop_time_();
  this->host_()->drop_queued_(CommandType::TTC_STATE);  // an answer now would keep the countdown going
  this->warning_arm_tick_();
}

template<typename Host> void Secplus2WarningClose<Host>::warning_try_off_() {
  if (this->off_tries_ == OFF_QUICK_TRIES) {
    this->parent_()->warning_close_report("The opener's auto close timer may still be on", true);
  }
  if (this->off_tries_ <= OFF_QUICK_TRIES) {
    this->off_tries_++;  // stays one above from then on
  }
  this->off_next_ms_ =
      this->host_()->loop_time_() + (this->off_tries_ <= OFF_QUICK_TRIES ? OFF_RETRY_MS : OFF_SLOW_RETRY_MS);
  this->off_read_backs_ = 0;
  this->off_query_queued_ = false;
  if (this->off_reported_) {
    return;  // only the answer to the read-back is missing: ask again, without another "off"
  }
  this->off_sent_ = this->off_query_sent_ = false;
  // Not twice, when the last one still waits for the line
  this->host_()->drop_queued_(CommandType::TTC_ACTION);
  this->host_()->queue_command_(ttc_command(CommandType::TTC_ACTION, TTC_ACTION_DISABLE));
}

template<typename Host> void Secplus2WarningClose<Host>::warning_arm_tick_() {
  this->parent_()->set_timeout(scheduler_ids::TIMEOUT_WARNING_CLOSE, WARNING_TICK_MS, [this] { this->warning_tick_(); });
}

template<typename Host> void Secplus2WarningClose<Host>::warning_tick_() {
  auto *ratgdo = this->parent_();
  const uint32_t now = this->host_()->loop_time_();
  const uint32_t age = now - this->warning_since_ms_;
  const DoorState door = *ratgdo->door_state;
  switch (this->warning_phase_) {
    case WarningPhase::COUNTING:
    case WarningPhase::ALERT:
      if (door == DoorState::CLOSING) {
        this->warning_phase_ = WarningPhase::CLOSING;
        this->warning_since_ms_ = now;
        ratgdo->warning_close_report("Closing", false);
      } else if (door == DoorState::CLOSED) {
        this->warning_turn_off_("Closed", false);
      } else if (door != DoorState::OPEN) {
        this->warning_turn_off_("Cancelled: the door moved", false);
      } else if (*ratgdo->obstruction_state == ObstructionState::OBSTRUCTED) {
        this->warning_turn_off_("Not closed: something blocked the sensor beam", true);
      } else if (age > this->warning_sent_ * 1000UL + WARNING_START_MS) {
        this->warning_turn_off_(this->warning_seen_ ? "Not closed: the opener counted down but did not close"
                                                    : "Not closed: the opener did not start its timer",
                                true);
      }
      break;
    case WarningPhase::CLOSING:
      if (door == DoorState::CLOSED) {
        this->warning_turn_off_("Closed", false);
      } else if (door != DoorState::CLOSING) {
        this->warning_turn_off_("Not closed: the door stopped or went back up", true);
      } else if (age > WARNING_TRAVEL_MS) {
        this->warning_turn_off_("The door did not report that it closed", true);
      }
      break;
    case WarningPhase::TURNING_OFF: {
      // A door that opens is when a timer left on would matter
      const bool opening = door == DoorState::OPENING;
      const bool starts_opening = opening && !this->off_door_opening_;
      this->off_door_opening_ = opening;
      if (static_cast<int32_t>(now - this->off_next_ms_) >= 0 || (starts_opening && this->off_tries_ != 0)) {
        if (starts_opening) {
          this->off_reported_ = false;  // to be sure, another "off"
        }
        this->warning_try_off_();
      } else if (this->off_sent_ && !this->off_query_queued_ && this->off_read_backs_ < OFF_READ_BACKS &&
                 now - this->off_sent_ms_ >= OFF_READ_BACK_MS) {
        this->off_read_backs_++;
        this->off_query_queued_ = true;
        this->host_()->queue_command_(ttc_command(CommandType::TTC_GET_STATE));
      }
      break;
    }
    default:
      return;
  }
  this->warning_arm_tick_();
}

template<typename Host> bool Secplus2WarningClose<Host>::warning_send_due_() {
  // It can wait behind other packets, or for a quiet line
  const char *why = this->warning_refusal_();
  if (why == nullptr) {
    return true;
  }
  this->warning_phase_ = WarningPhase::IDLE;
  this->host_()->save_warning_close_(false);
  this->warning_not_started_(why);
  return false;
}

template<typename Host> void Secplus2WarningClose<Host>::warning_packet_sent_(const Command &cmd) {
  const uint32_t now = this->host_()->loop_time_();
  if (this->warning_phase_ == WarningPhase::QUEUED && cmd.type() == CommandType::TTC_SET_LIMIT) {
    this->warning_phase_ = WarningPhase::COUNTING;
    this->warning_since_ms_ = now;
    this->warning_arm_tick_();
  } else if (this->warning_turning_off_()) {
    if (cmd.type() == CommandType::TTC_ACTION) {
      this->off_sent_ = true;
      this->off_sent_ms_ = now;
    } else if (cmd.type() == CommandType::TTC_GET_STATE && this->off_query_queued_) {
      this->off_query_queued_ = false;
      this->off_query_sent_ = true;
      this->off_sent_ms_ = now;
    }
  }
}

template<typename Host> void Secplus2WarningClose<Host>::warning_queue_flushed_() {
  // Only the time to set matters: "off" has its own retries
  if (this->warning_phase_ == WarningPhase::QUEUED) {
    this->warning_phase_ = WarningPhase::IDLE;
    this->host_()->save_warning_close_(false);
    this->warning_not_started_("Not closed: the opener's line is busy");
  }
}

template<typename Host> void Secplus2WarningClose<Host>::warning_ttc_state_(TtcState state) {
  if (this->warning_turning_off_()) {
    this->off_reported_ = this->off_sent_ && ttc_is_disabled(state);
    if (!this->off_query_sent_ || !ttc_is_disabled(state)) {
      return;  // from before the read-back, or still on: the next try is timed
    }
    ESP_LOGI(TAG, "Warning close: the opener reports its timer off");
    this->warning_phase_ = WarningPhase::IDLE;
    this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_WARNING_CLOSE);
    this->host_()->save_warning_close_(false);
    if (this->off_tries_ > OFF_QUICK_TRIES) {
      // It was reported as still on: that report has to go
      this->parent_()->warning_close_report("The opener's auto close timer is off again", true);
    } else {
      this->parent_()->warning_close_report(this->warning_result_, this->warning_problem_);
    }
    return;
  }
  if (!this->warning_running_()) {
    return;
  }
  switch (state) {
    case TtcState::TTC_ENABLED_COUNTING:
      this->warning_seen_ = true;
      break;
    case TtcState::TTC_CLOSING_ALERT:
      this->warning_seen_ = true;
      if (this->warning_phase_ != WarningPhase::ALERT) {
        this->warning_phase_ = WarningPhase::ALERT;
        this->parent_()->warning_close_report("Warning: the door is about to close", false);
      }
      break;
    case TtcState::TTC_ENABLED_HOLDING:
      this->warning_turn_off_("Cancelled at the wall control", false);
      break;
    case TtcState::TTC_INITIALIZING_ENABLED:
    case TtcState::TTC_INITIALIZING_DISABLED:
      this->warning_turn_off_("Not closed: the opener's timer cannot run now (beam or power)", true);
      break;
    case TtcState::TTC_DISABLED:
      // Before it counted, this can be a report from before the time was set
      if (this->warning_seen_ && this->warning_phase_ == WarningPhase::COUNTING) {
        this->warning_turn_off_("Not closed: the opener turned its timer off", true);
      }
      break;
    default:
      break;
  }
}

template<typename Host> void Secplus2WarningClose<Host>::warning_ttc_seconds_(uint16_t seconds, bool countdown) {
  if (!this->warning_running_()) {
    return;
  }
  if (seconds > this->warning_sent_) {
    // It took another time than asked: the door would close when nobody expects it
    ESP_LOGW(TAG, "Warning close: asked for %us, the opener reports %us", this->warning_sent_, seconds);
    this->warning_turn_off_("Not closed: the opener did not take so short a time", true);
  } else if (countdown) {
    this->warning_seen_ = true;
  }
}

template<typename Host> void Secplus2WarningClose<Host>::warning_wall_press_() {
  if (this->warning_running_()) {
    this->warning_turn_off_("Cancelled by a wall button or remote", false);
  } else {
    this->cancel_warning_close();  // one still queued
  }
}

}  // namespace esphome::ratgdo::secplus2

#endif  // RATGDO_IMPL && RATGDO_USE_WARNING_CLOSE
