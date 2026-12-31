#pragma once

#if defined(PROTOCOL_SECPLUSV2) && defined(RATGDO_USE_WARNING_CLOSE)

#include "ratgdo_state.h"
#include "secplus2_command.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// Closes the door with the opener's own warning. No command makes the opener beep, but it beeps and flashes for
// about 8 s when its auto close timer ends, then closes the door. So a warning close:
// 1. saves to flash that it runs, and sets the timer to a few seconds, once
// 2. answers the opener's checks as a wall control, and waits for the door to close
// 3. turns the timer off again, until the opener itself reports it off, however the close ended
// Only the "off" is ever sent again, and not once the opener reported it off: it can beep at each one.
// The close is asked for once.
// CRTP, mixed into Secplus2; definitions in secplus2_warning_close_impl.h
template<typename Host> class Secplus2WarningClose {
 public:
  void set_warning_close_seconds(float seconds);
  // Whether every close ratgdo is asked for gives the warning
  void set_warn_before_closing(bool on) { this->warn_before_closing_ = on; }

  // Calls off a warning close before the door moves; false when there is none
  bool cancel_warning_close();
  // Asked ahead of a door command: true when it is dealt with here and must not go out
  bool warning_takes_close();
  bool warning_takes_toggle();
  bool warning_takes_move(float position);

 protected:
  // Refused, with a report, unless the door is fully open, the beam clear and auto close off
  void close_with_warning_();
  static constexpr uint16_t WARNING_SECONDS_MIN = 1;
  static constexpr uint16_t WARNING_SECONDS_MAX = 60;
  static constexpr uint32_t WARNING_TICK_MS = 100;
  // Past the time set, how long the door may take to start: the 8 s warning, and 12 s to spare
  static constexpr uint32_t WARNING_START_MS = 20000;
  static constexpr uint32_t WARNING_TRAVEL_MS = 120000;  // more than any door takes to close
  // Turning the timer off: read back this long after each "off", and again when no answer came. The "off" goes out
  // again until the opener reports it
  static constexpr uint32_t OFF_READ_BACK_MS = 1500;
  static constexpr uint8_t OFF_READ_BACKS = 3;  // for each try
  static constexpr uint32_t OFF_RETRY_MS = 5000;
  static constexpr uint8_t OFF_QUICK_TRIES = 5;       // then a report, and one try every OFF_SLOW_RETRY_MS
  static constexpr uint32_t OFF_SLOW_RETRY_MS = 60000;
  static constexpr uint32_t OFF_AT_BOOT_MS = 5000;  // the sync goes first

  enum class WarningPhase : uint8_t {
    IDLE,
    QUEUED,       // the time waits to go out
    COUNTING,     // it went out
    ALERT,        // the opener reported its warning
    CLOSING,      // the door closes
    TURNING_OFF,  // however it ended
  };
  bool warning_close_active_() const { return this->warning_phase_ != WarningPhase::IDLE; }
  bool warning_running_() const {
    return this->warning_phase_ == WarningPhase::COUNTING || this->warning_phase_ == WarningPhase::ALERT;
  }
  bool warning_turning_off_() const { return this->warning_phase_ == WarningPhase::TURNING_OFF; }

  // Secplus2::setup(): interrupted is what an earlier start saved. The timer may then still be on
  void warning_close_setup_(bool interrupted);
  // From Secplus2Ttc and Secplus2Door, as packets go out and come in
  bool warning_send_due_();
  void warning_packet_sent_(const Command &cmd);
  void warning_queue_flushed_();
  void warning_ttc_state_(TtcState state);
  void warning_ttc_seconds_(uint16_t seconds, bool countdown);
  void warning_wall_press_();

  // Why a warning close cannot start now; nullptr when it can
  const char *warning_refusal_();
  void warning_not_started_(const char *why);
  // The end of every warning close that went out: result is reported once the timer is off
  void warning_turn_off_(const char *result, bool problem);
  void warning_try_off_();
  void warning_tick_();
  void warning_arm_tick_();

  Host *host_() { return static_cast<Host *>(this); }
  auto *parent_() { return this->host_()->ratgdo_; }

  const char *warning_result_{nullptr};
  uint32_t warning_since_ms_{0};  // when the phase began, for its limit
  uint32_t off_next_ms_{0};       // the next try to turn the timer off
  uint32_t off_sent_ms_{0};       // when the last "off" or read-back went out
  uint16_t warning_seconds_{3};   // what the timer is set to
  uint16_t warning_sent_{0};      // what it was set to this time
  WarningPhase warning_phase_{WarningPhase::IDLE};
  uint8_t off_tries_{0};
  uint8_t off_read_backs_{0};  // this try's
  bool warn_before_closing_{true};
  bool warning_problem_{false};   // warning_result_ is one
  bool warning_seen_{false};      // the opener said that it counts
  bool off_sent_{false};          // the last "off" went out
  bool off_reported_{false};      // and the opener's last report since then was off
  bool off_query_queued_{false};  // its read-back waits to go out
  bool off_query_sent_{false};    // one went out: the next state decides
  bool off_door_opening_{false};  // the door opened since the timer was last seen on
};

}  // namespace esphome::ratgdo::secplus2

#endif  // PROTOCOL_SECPLUSV2 && RATGDO_USE_WARNING_CLOSE
