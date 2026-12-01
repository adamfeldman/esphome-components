#include "ups_hid.h"
#include "constants_ups.h"
#include "transport_factory.h"
#include "transport_simulation.h"
#ifdef USE_ESP32
#include "transport_esp32.h"
#endif
#include "protocol_factory.h"
#include "protocol_apc.h"
#include "protocol_cyberpower.h"
 
#include "protocol_generic.h"
#include "esphome/core/log.h"
#include "esphome/core/application.h"
#if defined(USE_TEXT_SENSOR) && defined(USE_CONTROLLER_REGISTRY)
#include "esphome/core/controller_registry.h"
#endif
#include <functional>
#include <cmath>
#ifdef USE_ESP32
#include "esp_attr.h"      // RTC_NOINIT_ATTR
#include "esp_system.h"    // esp_reset_reason()
#endif

namespace esphome {
namespace ups_hid {

void UpsHidComponent::setup() {
  ESP_LOGCONFIG(TAG, log_messages::SETTING_UP);
  
  load_stall_rtc_();

  if (!initialize_transport()) {
    ESP_LOGE(TAG, log_messages::TRANSPORT_INIT_FAILED);
    mark_failed();
    return;
  }
  transport_->set_fail_fast(stall_fail_fast_);
  
  // Protocol detection is deferred to update() method to handle asynchronous USB enumeration
  ESP_LOGCONFIG(TAG, log_messages::SETUP_COMPLETE);
}

void UpsHidComponent::update() {
  // FIRST, before the connection check: a port power cycle disconnects the
  // device, and the escalation timer must keep running while it is gone.
  if (handle_stall_()) return;

  if (!transport_ || !transport_->is_connected()) {
    // Device not connected yet - normal during startup or after disconnection
    ESP_LOGD(TAG, log_messages::WAITING_FOR_DEVICE);
    if (hid_link_known_ && hid_link_up_) mark_link_down_();
    return;
  }
  
  // Check if protocol detection is needed
  if (!active_protocol_) {
    ESP_LOGI(TAG, log_messages::ATTEMPTING_DETECTION);
    if (detect_protocol()) {
      ESP_LOGI(TAG, log_messages::PROTOCOL_DETECTED);
      consecutive_failures_ = 0;
    } else {
      // A stall that began during detection is handled by handle_stall_() on the
      // next update. It must NOT count here: with fail-fast every detection
      // attempt fails in milliseconds, and six of them would mark_failed() the
      // component -- killing the recovery along with it.
      if (stall_fail_fast_ && transport_->hid_stalled()) return;
      consecutive_failures_++;
      ESP_LOGW(TAG, log_messages::DETECTION_FAILED, (unsigned) consecutive_failures_);
      
      if (consecutive_failures_ > max_consecutive_failures_) {
        ESP_LOGE(TAG, log_messages::TOO_MANY_FAILURES);
        mark_failed();
      }
      return;
    }
  }
  
  // Normal data reading with active protocol.
  // A pass that succeeded on SOME reports before a stall began is not a good
  // read: read_data() returns true if any report answered. Treating it as good
  // would publish a half-empty pass, log a false "restored", and cancel the
  // escalation. With fail-fast on, the stall is handled from the next update.
  const bool read_ok = read_ups_data();
  if (!read_ok) readings_valid_ = false;   // read_ups_data() cleared the struct
  if (read_ok && stall_fail_fast_ && transport_->hid_stalled()) {
    readings_valid_ = false;   // the struct holds a half pass (review R4-1)
    return;
  }
  if (read_ok) {
    update_sensors();
    consecutive_failures_ = 0;
    last_successful_read_ = millis();
    note_good_read_();
    
    // Check for timer updates (fast polling during countdowns)
    check_and_update_timers();
  } else {
    // Same reason as the detection branch: a stall is not a protocol failure,
    // and resetting the protocol mid-stall only adds detection traffic.
    if (stall_fail_fast_ && transport_->hid_stalled()) return;
    consecutive_failures_++;
    ESP_LOGW(TAG, log_messages::READ_FAILED, (unsigned) consecutive_failures_);
    
    if (consecutive_failures_ > max_consecutive_failures_) {
      ESP_LOGW(TAG, log_messages::RESETTING_PROTOCOL);
      active_protocol_.reset();  // Force protocol re-detection on next update
      consecutive_failures_ = 0;
    }
  }
}

// ── HID stall handling ──────────────────────────────────────────────────────
//
// The transport detects the stall (the first control transfer that times out)
// and, with fail-fast on, refuses all further bus traffic so this loop keeps
// serving HA. This layer owns everything user-visible: the HID link sensor,
// taking UPS readings to unknown rather than stale, and the recovery ladder:
//
//   stall age >= recover_after  ->  power-cycle the USB root port
//   still down after escalate_after  ->  App.safe_reboot()
//
// Rate limit (D1): one attempt per min_interval, and at most max_attempts in a
// row without a good read -- then stay degraded (link off, readings unknown)
// rather than boot-loop. The attempt count and "this boot was a recovery
// reboot" survive the reboot in RTC memory.
//
// Log lines the alerting keys on (Homelab vmalert_logs_rules, #271):
//   "HID stall recovery #N (...)"         -- an attempt started
//   "HID link restored after recovery"    -- the first good read after one

#ifdef USE_ESP32
namespace {
struct StallRtc {
  uint32_t magic;
  uint32_t flags;
  uint32_t attempts;
  uint32_t check;
};
constexpr uint32_t STALL_RTC_MAGIC = 0x5354414CU;   // "STAL"
constexpr uint32_t STALL_RTC_FLAG_RECOVERY_REBOOT = 1U;
// Set for the duration of a port power cycle. Seen at boot after a NON-software
// reset, it means the port cycle itself crashed the board (ESP-IDF abort()s on
// an unexpected port state) -- the port path is then disabled until power-on, so
// a stall cannot turn into a crash loop.
constexpr uint32_t STALL_RTC_FLAG_PORT_CYCLE = 2U;
constexpr uint32_t STALL_RTC_FLAG_PORT_DISABLED = 4U;
// RTC_NOINIT survives software resets, panics and watchdog resets, and holds
// GARBAGE after a power-on or brownout -- so it is trusted only with the magic,
// the check word, and a reset reason that preserves RTC memory.
RTC_NOINIT_ATTR StallRtc s_stall_rtc;
uint32_t s_stall_rtc_flags_live = 0;   // flags to write back, besides the reboot flag
uint32_t stall_rtc_check(const StallRtc &r) { return ~(r.magic ^ r.flags ^ r.attempts); }
}  // namespace
#endif

void UpsHidComponent::load_stall_rtc_() {
#ifdef USE_ESP32
  const esp_reset_reason_t reason = esp_reset_reason();
  const bool rtc_kept = reason == ESP_RST_SW || reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT ||
                        reason == ESP_RST_TASK_WDT || reason == ESP_RST_WDT;
  const bool valid = s_stall_rtc.magic == STALL_RTC_MAGIC && s_stall_rtc.check == stall_rtc_check(s_stall_rtc);
  if (valid && rtc_kept) {
    const uint32_t flags = s_stall_rtc.flags;
    recovery_attempts_ = s_stall_rtc.attempts;
    port_cycle_disabled_ = (flags & STALL_RTC_FLAG_PORT_DISABLED) != 0;
    if ((flags & STALL_RTC_FLAG_PORT_CYCLE) && reason != ESP_RST_SW) {
      port_cycle_disabled_ = true;   // logged once the network is up
    }
    if (flags & (STALL_RTC_FLAG_RECOVERY_REBOOT | STALL_RTC_FLAG_PORT_CYCLE)) {
      booted_from_recovery_ = true;
      restored_log_pending_ = true;
      boot_log_pending_ = true;
      recovery_path_ = (flags & STALL_RTC_FLAG_RECOVERY_REBOOT) ? "reboot" : "port power cycle (it crashed)";
    }
  } else {
    recovery_attempts_ = 0;
  }
  s_stall_rtc_flags_live = port_cycle_disabled_ ? STALL_RTC_FLAG_PORT_DISABLED : 0U;
  save_stall_rtc_(false);   // clear the transient flags; keep the count and the disable
#endif
}

void UpsHidComponent::save_stall_rtc_(bool recovery_reboot) {
#ifdef USE_ESP32
  s_stall_rtc.magic = STALL_RTC_MAGIC;
  s_stall_rtc.flags = s_stall_rtc_flags_live | (recovery_reboot ? STALL_RTC_FLAG_RECOVERY_REBOOT : 0U);
  s_stall_rtc.attempts = recovery_attempts_;
  s_stall_rtc.check = stall_rtc_check(s_stall_rtc);
#else
  (void) recovery_reboot;
#endif
}

void UpsHidComponent::flush_deferred_logs_() {
  if (!boot_log_pending_ || millis() < LOG_SHIP_DELAY_MS) return;
  boot_log_pending_ = false;
  ESP_LOGW(TAG, "Booted from a HID stall recovery (%s; attempt %u in a row); auto-recovery held off "
                "for %u s after boot", recovery_path_, (unsigned) recovery_attempts_,
           (unsigned) (stall_min_interval_ms_ / 1000));
  if (port_cycle_disabled_) {
    ESP_LOGE(TAG, "The USB port power cycle crashed this board on an earlier attempt -- the port "
                  "path is DISABLED until a power-on; recovery will reboot instead");
  }
}

void UpsHidComponent::set_hid_link_(bool up) {
  if (hid_link_known_ && hid_link_up_ == up) return;
  hid_link_known_ = true;
  hid_link_up_ = up;
  ESP_LOGI(TAG, "HID link %s", up ? "UP" : "DOWN");
#ifdef USE_BINARY_SENSOR
  auto it = binary_sensors_.find(binary_sensor_type::HID_LINK);
  if (it != binary_sensors_.end()) it->second->publish_state(up);
#endif
}

// Readings go UNKNOWN, never last-known-good. ESPHome cannot mark one entity
// "unavailable" over the native API; unknown is the closest state and is
// distinguishable from a stale value (owner accepted, 2026-11-30). Identity
// text sensors (model, serial, firmware, ...) are left alone: they do not go
// stale, and blanking them would only add noise.
#ifdef USE_TEXT_SENSOR
// TextSensor has no invalidate_state() (ESPHome 2026.8: only StatefulEntityBase
// types do), and publishing "" reached HA as an EMPTY STRING, not unknown --
// measured on B's P5 bench test 2026-11-30, `UPS Power Status` read "". This is
// what such an invalidate would do: drop has_state and push the entity to the
// controllers (the API sends missing_state = !has_state(), which HA shows as
// unknown). set_has_state() is the public hook EntityBase provides "for components
// that need to manually set this". The next real value goes through
// publish_state(), which sets has_state again.
static void invalidate_text_sensor(text_sensor::TextSensor *ts) {
  ts->state.clear();
  ts->set_has_state(false);
#ifdef USE_CONTROLLER_REGISTRY
  ControllerRegistry::notify_text_sensor_update(ts);
#endif
}
#endif

void UpsHidComponent::invalidate_ups_sensors_() {
  {
    // Lambda getters (is_online(), get_battery_level(), ...) read ups_data_
    // directly, so it must not keep serving the last pass either.
    std::lock_guard<std::mutex> lock(data_mutex_);
    DeviceInfo::DetectedProtocol p = ups_data_.device.detected_protocol;
    ups_data_.reset();
    ups_data_.device.detected_protocol = p;
  }
#ifdef USE_SENSOR
  for (auto &p : sensors_) p.second->publish_state(NAN);
#endif
#ifdef USE_BINARY_SENSOR
  for (auto &p : binary_sensors_) {
    if (p.first == binary_sensor_type::HID_LINK) continue;
    p.second->invalidate_state();
  }
#endif
#ifdef USE_TEXT_SENSOR
  for (auto &p : text_sensors_) {
    const std::string &t = p.first;
    if (t == text_sensor_type::STATUS || t == text_sensor_type::BATTERY_STATUS ||
        t == text_sensor_type::UPS_TEST_RESULT || t == text_sensor_type::UPS_BEEPER_STATUS) {
      invalidate_text_sensor(p.second);
    }
  }
#endif
}

bool UpsHidComponent::handle_stall_() {
  if (!transport_) return false;
  flush_deferred_logs_();
  transport_->poll_stall_cleared();   // logs itself; the next good read confirms

  const uint32_t now = millis();

  // A port cycle in progress: escalate to a reboot if the link has not come back.
  if (recovery_phase_ == RecoveryPhase::PORT_CYCLED && !(hid_link_known_ && hid_link_up_) &&
      (uint32_t) (now - recovery_started_ms_) >= stall_escalate_after_ms_) {
    if (recovery_manual_) {
      ESP_LOGW(TAG, "Manual USB port reset did not restore the HID link within %u s. Not escalating "
                    "on my own -- press Reboot, or power-cycle the monitor.",
               (unsigned) (stall_escalate_after_ms_ / 1000));
      recovery_phase_ = RecoveryPhase::NONE;
      clear_port_cycle_flag_();
    } else {
      reboot_recovery_(false, "the USB port power cycle did not restore the HID link");
      return true;   // not reached on a real reboot
    }
  }

  // The transport's leak budget is spent: it refuses ALL traffic until a reboot,
  // and hid_stalled() is false, so nothing below would ever recover. Without this
  // the refusals count as protocol failures and end in mark_failed(). A reboot
  // resets the budget, so this cannot loop.
  if (stall_fail_fast_ && transport_->leak_budget_spent()) {
    mark_link_down_();
    if (!leak_spent_logged_) {
      leak_spent_logged_ = true;
      ESP_LOGE(TAG, "HID link DOWN: the USB leak budget is spent; only a reboot restores reads%s",
               stall_auto_recover_ ? "" : " (auto_recover is off -- press Reboot)");
    }
    if (stall_auto_recover_) reboot_recovery_(false, "the USB leak budget is spent");
    return true;
  }

  if (!transport_->hid_stalled()) return false;

  // With fail-fast OFF the legacy path runs unchanged: every read still waits
  // out its timeout behind the stalled transfer. We only track the link state.
  if (!hid_link_known_ || hid_link_up_ || (stall_fail_fast_ && !readings_invalidated_)) mark_link_down_();
  if (!stall_fail_fast_) return false;

  const uint32_t age = transport_->stall_age_ms();
  if (last_down_log_ms_ == 0 || (uint32_t) (now - last_down_log_ms_) >= DOWN_LOG_INTERVAL_MS) {
    last_down_log_ms_ = now ? now : 1;
    ESP_LOGW(TAG, "HID link DOWN for %u s (stall; fail-fast holding%s)", (unsigned) (age / 1000),
             recovery_phase_ != RecoveryPhase::NONE ? ", recovery in progress" : "");
  }

  if (!stall_auto_recover_ || recovery_phase_ != RecoveryPhase::NONE) return true;

  if (age < stall_recover_after_ms_) return true;

  if (recovery_attempts_ >= stall_max_attempts_) {
    if (!stall_gave_up_logged_) {
      stall_gave_up_logged_ = true;
      ESP_LOGE(TAG, "HID stall: %u recovery attempts in a row without a good read -- giving up "
                    "(degraded: link DOWN, readings unknown). A good read, a manual reset, or a "
                    "power cycle resets this.", (unsigned) recovery_attempts_);
    }
    return true;
  }
  const bool held_after_boot = booted_from_recovery_ && now < stall_min_interval_ms_;
  const bool held_since_last = last_recovery_ms_ != 0 && (uint32_t) (now - last_recovery_ms_) < stall_min_interval_ms_;
  if (held_after_boot || held_since_last) {
    if (!stall_limited_logged_) {
      stall_limited_logged_ = true;
      ESP_LOGW(TAG, "HID stall: recovery rate-limited (one attempt per %u s) -- staying degraded "
                    "until the window opens", (unsigned) (stall_min_interval_ms_ / 1000));
    }
    return true;
  }
  if (port_cycle_disabled_) {
    recovery_attempts_++;
    last_recovery_ms_ = now ? now : 1;
    reboot_recovery_(false, "the USB port path is disabled on this boot");
    return true;
  }
  start_port_recovery_(false, age);
  return true;
}

void UpsHidComponent::start_port_recovery_(bool manual, uint32_t stall_age_ms) {
  recovery_attempts_++;
  save_stall_rtc_(false);
  recovery_manual_ = manual;
  recovery_phase_ = RecoveryPhase::PORT_CYCLED;
  recovery_started_ms_ = millis();
  last_recovery_ms_ = recovery_started_ms_ ? recovery_started_ms_ : 1;
  recovery_path_ = "usb port power cycle";
  restored_log_pending_ = true;
  stall_limited_logged_ = false;
  ESP_LOGW(TAG, "HID stall recovery #%u (%s): link down %u s -- power-cycling the USB root port",
           (unsigned) recovery_attempts_, manual ? "manual" : "auto", (unsigned) (stall_age_ms / 1000));
#ifdef USE_ESP32
  s_stall_rtc_flags_live |= STALL_RTC_FLAG_PORT_CYCLE;   // a crash inside the cycle is recognised at boot
  save_stall_rtc_(false);
#endif
  // The PORT_CYCLE flag stays set after this returns: the device free, the port
  // recycle and the re-enumeration all run LATER on the USB tasks, and a crash
  // there must still be recognised. It is cleared on the first good read, or when
  // the escalation window ends (clear_port_cycle_flag_).
  esp_err_t r = transport_->power_cycle_port();
  if (r != ESP_OK) {
    // Do NOT clear the PORT_CYCLE flag here: a failed cycle (e.g. a missed
    // DEV_GONE that powered back on) can still have USB work pending. It clears
    // on the next good read; a crash before that disables the port path (R4-6).
    if (manual) {
      ESP_LOGE(TAG, "USB port power cycle failed (%s); press Reboot or power-cycle the monitor",
               esp_err_to_name(r));
      recovery_phase_ = RecoveryPhase::NONE;
      restored_log_pending_ = false;   // nothing was recovered -- no "restored" line later
      recovery_path_ = "none";
    } else {
      reboot_recovery_(false, "the USB port power cycle failed");
    }
  }
}

void UpsHidComponent::reboot_recovery_(bool manual, const char *why) {
  if (manual) recovery_attempts_++;
  save_stall_rtc_(true);
  ESP_LOGW(TAG, "HID stall recovery #%u (%s): rebooting -- %s", (unsigned) recovery_attempts_,
           manual ? "manual" : "auto", why);
  App.safe_reboot();
}

void UpsHidComponent::note_good_read_() {
  set_hid_link_(true);
  readings_published_ = true;
  readings_invalidated_ = false;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    last_good_data_ = ups_data_;
    readings_valid_ = true;
  }
  leak_spent_logged_ = false;
  clear_port_cycle_flag_();
  last_down_log_ms_ = 0;
  flush_deferred_logs_();
  if (restored_log_pending_ && millis() >= LOG_SHIP_DELAY_MS) {
    ESP_LOGI(TAG, "HID link restored after recovery (%s, attempt %u, %u s after it started)", recovery_path_,
             (unsigned) recovery_attempts_,
             (unsigned) (recovery_phase_ != RecoveryPhase::NONE ? (millis() - recovery_started_ms_) / 1000
                                                                 : millis() / 1000));
    restored_log_pending_ = false;
  }
  if (restored_log_pending_) return;   // keep the state until the line can ship
  recovery_phase_ = RecoveryPhase::NONE;
  if (recovery_attempts_ != 0) {
    recovery_attempts_ = 0;
    save_stall_rtc_(false);
  }
  stall_gave_up_logged_ = false;
  stall_limited_logged_ = false;
}

void UpsHidComponent::manual_usb_port_reset() {
  if (!transport_) return;
  if (recovery_phase_ != RecoveryPhase::NONE) {
    // Overwriting an AUTO cycle would mark it manual and silently drop its
    // escalation to a reboot.
    ESP_LOGW(TAG, "Manual USB port reset ignored: a port power cycle is already in progress "
                  "(%u s ago)", (unsigned) ((millis() - recovery_started_ms_) / 1000));
    return;
  }
  ESP_LOGW(TAG, "Manual USB port reset requested%s",
           port_cycle_disabled_ ? " (the port path crashed this board before -- proceeding because a human asked)" : "");
  recovery_attempts_ = 0;   // a human reset starts a fresh run of attempts
  stall_gave_up_logged_ = false;
  start_port_recovery_(true, transport_->stall_age_ms());
}

void UpsHidComponent::manual_reboot() {
  ESP_LOGW(TAG, "Manual recovery reboot requested");
  recovery_attempts_ = 0;   // a human reboot starts a fresh run, like a manual port reset
  stall_gave_up_logged_ = false;
  restored_log_pending_ = true;
  reboot_recovery_(true, "requested by the Reboot (recovery) button");
}

void UpsHidComponent::inject_stall() {
  if (!transport_) return;
  if (!stall_fail_fast_) {
    // Without fail-fast every refused read counts as a protocol failure, and the
    // component would re-detect, fail and mark_failed() -- for good.
    ESP_LOGW(TAG, "FAULT INJECTION refused: needs stall_recovery: fail_fast: true");
    return;
  }
  transport_->inject_stall();
}

void UpsHidComponent::mark_link_down_() {
  set_hid_link_(false);
  readings_valid_ = false;
  if (stall_fail_fast_ && readings_published_ && !readings_invalidated_) {
    invalidate_ups_sensors_();
    readings_invalidated_ = true;
  }
}

void UpsHidComponent::clear_port_cycle_flag_() {
#ifdef USE_ESP32
  if (!(s_stall_rtc_flags_live & STALL_RTC_FLAG_PORT_CYCLE)) return;
  s_stall_rtc_flags_live &= ~STALL_RTC_FLAG_PORT_CYCLE;
  save_stall_rtc_(false);
#endif
}

void UpsHidComponent::clear_injected_stall() {
  if (transport_) transport_->clear_injected_stall();
}

void UpsHidComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "UPS HID Component:");
  ESP_LOGCONFIG(TAG, "  Simulation Mode: %s", simulation_mode_ ? status::YES : status::NO);
  
  if (transport_ && transport_->is_connected()) {
    ESP_LOGCONFIG(TAG, "  USB Vendor ID: 0x%04X", transport_->get_vendor_id());
    ESP_LOGCONFIG(TAG, "  USB Product ID: 0x%04X", transport_->get_product_id());
  }
  
  ESP_LOGCONFIG(TAG, "  Protocol Timeout: %u ms", protocol_timeout_ms_);
  ESP_LOGCONFIG(TAG, "  Protocol Selection: %s", protocol_selection_.c_str());
  ESP_LOGCONFIG(TAG, "  Update Interval: %u ms", get_update_interval());
  ESP_LOGCONFIG(TAG, "  Stall handling: fail_fast=%s auto_recover=%s recover_after=%us "
                     "escalate_after=%us min_interval=%us max_attempts=%u",
                stall_fail_fast_ ? "ON" : "off", stall_auto_recover_ ? "ON" : "off",
                (unsigned) (stall_recover_after_ms_ / 1000), (unsigned) (stall_escalate_after_ms_ / 1000),
                (unsigned) (stall_min_interval_ms_ / 1000), (unsigned) stall_max_attempts_);

  if (transport_ && transport_->is_connected()) {
    ESP_LOGCONFIG(TAG, "  Status: %s", status::CONNECTED);
    if (active_protocol_) {
      ESP_LOGCONFIG(TAG, "  Active Protocol: %s", 
                   active_protocol_->get_protocol_name().c_str());
    } else {
      ESP_LOGCONFIG(TAG, "  Protocol Status: %s", status::DETECTION_PENDING);
    }
  } else {
    ESP_LOGCONFIG(TAG, "  Status: %s", status::DISCONNECTED);
  }

#ifdef USE_SENSOR
  ESP_LOGCONFIG(TAG, "  Registered Sensors: %zu", sensors_.size());
#endif
#ifdef USE_BINARY_SENSOR
  ESP_LOGCONFIG(TAG, "  Registered Binary Sensors: %zu", binary_sensors_.size());
#endif
#ifdef USE_TEXT_SENSOR
  ESP_LOGCONFIG(TAG, "  Registered Text Sensors: %zu", text_sensors_.size());
#endif
}

// Transport abstraction methods
esp_err_t UpsHidComponent::hid_get_report(uint8_t report_type, uint8_t report_id, 
                                         uint8_t* data, size_t* data_len, 
                                         uint32_t timeout_ms) {
  if (!transport_) {
    return ESP_ERR_INVALID_STATE;
  }
  return transport_->hid_get_report(report_type, report_id, data, data_len, timeout_ms);
}

bool UpsHidComponent::find_report_for_usage(uint16_t usage_page, uint8_t usage,
                                            uint8_t* report_id) {
  // No transport ⇒ "I do not know", never "not declared". A caller that reads a
  // false return as evidence ABOUT THE DEVICE would be wrong here.
  if (!transport_) return false;
  return transport_->find_report_for_usage(usage_page, usage, report_id);
}

bool UpsHidComponent::usage_map_known() {
  if (!transport_) return false;
  return transport_->usage_map_known();
}

esp_err_t UpsHidComponent::hid_set_report(uint8_t report_type, uint8_t report_id,
                                         const uint8_t* data, size_t data_len,
                                         uint32_t timeout_ms) {
  if (!transport_) {
    return ESP_ERR_INVALID_STATE;
  }
  return transport_->hid_set_report(report_type, report_id, data, data_len, timeout_ms);
}

esp_err_t UpsHidComponent::get_string_descriptor(uint8_t string_index, std::string& result) {
  if (!transport_) {
    return ESP_ERR_INVALID_STATE;
  }
  return transport_->get_string_descriptor(string_index, result);
}

bool UpsHidComponent::is_connected() const {
  return transport_ && transport_->is_connected();
}

uint16_t UpsHidComponent::get_vendor_id() const {
  return transport_ ? transport_->get_vendor_id() : defaults::AUTO_DETECT_VENDOR_ID;
}

uint16_t UpsHidComponent::get_product_id() const {
  return transport_ ? transport_->get_product_id() : defaults::AUTO_DETECT_PRODUCT_ID;
}

// Core implementation methods
bool UpsHidComponent::initialize_transport() {
  ESP_LOGD(TAG, "Initializing transport layer");
  
  // Create appropriate transport
  auto transport_type = simulation_mode_ ? 
    UsbTransportFactory::SIMULATION : 
    UsbTransportFactory::ESP32_HARDWARE;
    
  transport_ = UsbTransportFactory::create(transport_type, simulation_mode_);
  
  if (!transport_) {
    ESP_LOGE(TAG, "Failed to create transport instance");
    return false;
  }
  
  esp_err_t ret = transport_->initialize();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Transport initialization failed: %s", transport_->get_last_error().c_str());
    transport_.reset();
    return false;
  }
  
  connected_ = transport_->is_connected();
  
  ESP_LOGI(TAG, "Transport initialized successfully (VID=0x%04X, PID=0x%04X)", 
           transport_->get_vendor_id(), transport_->get_product_id());
  
  return true;
}

bool UpsHidComponent::detect_protocol() {
  if (!transport_ || !transport_->is_connected()) {
    ESP_LOGE(TAG, "Cannot detect protocol - transport not connected");
    return false;
  }
  
  uint16_t vendor_id = transport_->get_vendor_id();
  
  if (protocol_selection_ == "auto") {
    // Automatic protocol detection based on vendor ID
    ESP_LOGD(TAG, "Auto-detecting protocol for vendor 0x%04X using factory", vendor_id);
    active_protocol_ = ProtocolFactory::create_for_vendor(vendor_id, this);
  } else {
    // Manual protocol selection via factory
    ESP_LOGD(TAG, "Using manually selected protocol: %s", protocol_selection_.c_str());
    active_protocol_ = ProtocolFactory::create_by_name(protocol_selection_, this);
  }
  
  if (!active_protocol_) {
    ESP_LOGE(TAG, "Failed to create protocol (selection: %s, vendor: 0x%04X)", 
             protocol_selection_.c_str(), vendor_id);
    return false;
  }
  
  ESP_LOGI(TAG, "Successfully created protocol: %s", active_protocol_->get_protocol_name().c_str());
  
  // Initialize the protocol (detection already done by factory)
  if (!active_protocol_->initialize()) {
    ESP_LOGE(TAG, "Protocol initialization failed");
    active_protocol_.reset();
    return false;
  }
  
  ESP_LOGI(TAG, "Protocol initialized: %s", 
           active_protocol_->get_protocol_name().c_str());
  
  // Set the detected protocol in ups_data_ after successful detection
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    ups_data_.device.detected_protocol = active_protocol_->get_protocol_type();
  }
  
  return true;
}

bool UpsHidComponent::read_ups_data() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for reading data");
    return false;
  }
  
  std::lock_guard<std::mutex> lock(data_mutex_);
  
  // Preserve the detected protocol before reset
  DeviceInfo::DetectedProtocol current_protocol = ups_data_.device.detected_protocol;
  
  // Invalidate BEFORE the reset, under the same lock, so a reader on another
  // task can never pair "valid" with a cleared struct (review R4-2).
  readings_valid_ = false;
  // Reset data before reading
  ups_data_.reset();
  
  // Restore the detected protocol after reset
  ups_data_.device.detected_protocol = current_protocol;
  
  // Read data through protocol
  bool success = active_protocol_->read_data(ups_data_);
  
  if (success) {
    ESP_LOGV(TAG, "Successfully read UPS data");
  } else {
    ESP_LOGW(TAG, "Failed to read UPS data via protocol");
  }
  
  return success;
}

void UpsHidComponent::update_sensors() {
  // Publish from a SNAPSHOT. publish_state() runs filters and on_state/on_value
  // callbacks synchronously, and a lambda there calling a getter would re-lock
  // the (non-recursive) data_mutex_ from this task -- a deadlock and a WDT reset.
  // The local reference deliberately shadows the member. Review R2-5.
  UpsData snapshot;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    snapshot = ups_data_;
  }
  const UpsData &ups_data_ = snapshot;
  
  // Check if any sensors are registered - if not, skip sensor updates
  size_t total_sensors = 0;
#ifdef USE_SENSOR
  total_sensors += sensors_.size();
#endif
#ifdef USE_BINARY_SENSOR
  total_sensors += binary_sensors_.size();
#endif
#ifdef USE_TEXT_SENSOR
  total_sensors += text_sensors_.size();
#endif
  
  if (total_sensors == 0) {
    // Data provider mode - no sensor entities, just providing data for direct access
    ESP_LOGVV(TAG, "Data provider mode: no sensors registered, data available via direct access methods");
    return;
  }
  
  ESP_LOGVV(TAG, "Updating %zu registered sensor entities", total_sensors);
  
  // Update all registered sensors with current data
#ifdef USE_SENSOR  
  for (auto& sensor_pair : sensors_) {
    const std::string& type = sensor_pair.first;
    sensor::Sensor* sensor = sensor_pair.second;
    
    // Extract appropriate value based on sensor type
    float value = NAN;
    
    if (type == sensor_type::BATTERY_LEVEL && ups_data_.battery.is_valid()) {
      value = ups_data_.battery.level;
    } else if (type == sensor_type::BATTERY_VOLTAGE && !std::isnan(ups_data_.battery.voltage)) {
      value = ups_data_.battery.voltage;
    } else if (type == sensor_type::BATTERY_VOLTAGE_NOMINAL && !std::isnan(ups_data_.battery.voltage_nominal)) {
      value = ups_data_.battery.voltage_nominal;
    } else if (type == sensor_type::RUNTIME && !std::isnan(ups_data_.battery.runtime_minutes)) {
      value = ups_data_.battery.runtime_minutes;
    } else if (type == sensor_type::INPUT_VOLTAGE && !std::isnan(ups_data_.power.input_voltage)) {
      value = ups_data_.power.input_voltage;
    } else if (type == sensor_type::INPUT_VOLTAGE_NOMINAL && !std::isnan(ups_data_.power.input_voltage_nominal)) {
      value = ups_data_.power.input_voltage_nominal;
    } else if (type == sensor_type::OUTPUT_VOLTAGE && !std::isnan(ups_data_.power.output_voltage)) {
      value = ups_data_.power.output_voltage;
    } else if (type == sensor_type::LOAD_PERCENT && !std::isnan(ups_data_.power.load_percent)) {
      value = ups_data_.power.load_percent;
    } else if (type == sensor_type::UPS_REALPOWER && !std::isnan(ups_data_.power.realpower)) {
      value = ups_data_.power.realpower;
    } else if (type == sensor_type::UPS_APPARENT_POWER && !std::isnan(ups_data_.power.apparent_power)) {
      value = ups_data_.power.apparent_power;
    } else if (type == sensor_type::UPS_APPARENT_POWER_NOMINAL &&
               !std::isnan(ups_data_.power.apparent_power_nominal)) {
      value = ups_data_.power.apparent_power_nominal;
    } else if (type == sensor_type::FREQUENCY && !std::isnan(ups_data_.power.frequency)) {
      value = ups_data_.power.frequency;
    } else if (type == sensor_type::INPUT_TRANSFER_LOW && !std::isnan(ups_data_.power.input_transfer_low)) {
      value = ups_data_.power.input_transfer_low;
    } else if (type == sensor_type::INPUT_TRANSFER_HIGH && !std::isnan(ups_data_.power.input_transfer_high)) {
      value = ups_data_.power.input_transfer_high;
    } else if (type == sensor_type::BATTERY_RUNTIME_LOW && !std::isnan(ups_data_.battery.runtime_low)) {
      value = ups_data_.battery.runtime_low;
    } else if (type == sensor_type::UPS_REALPOWER_NOMINAL && !std::isnan(ups_data_.power.realpower_nominal)) {
      value = ups_data_.power.realpower_nominal;
    // The three delay_* fields are int16_t with a documented -1 "not set" default
    // (data_config.h), so the sentinel test is `!= -1` -- exactly as the ups_timer_*
    // arms below already do it.
    // ⛔ These read `!std::isnan(...)` until 2026-08-25, which is VACUOUS on an integer:
    // std::isnan() has an integral overload that always returns false, so `!isnan(x)`
    // was always true and the "do not publish when unset" intent never held. It compiled
    // clean, and the two idioms sat three lines apart in this same chain -- the timers
    // correct, the delays inert. Consequence: delay_reboot is never assigned at all by
    // the CyberPower protocol, so all five devices published a permanent -1.
    } else if (type == sensor_type::UPS_DELAY_SHUTDOWN && ups_data_.config.delay_shutdown != -1) {
      value = ups_data_.config.delay_shutdown;
    } else if (type == sensor_type::UPS_DELAY_START && ups_data_.config.delay_start != -1) {
      value = ups_data_.config.delay_start;
    } else if (type == sensor_type::UPS_DELAY_REBOOT && ups_data_.config.delay_reboot != -1) {
      value = ups_data_.config.delay_reboot;
    } else if (type == sensor_type::UPS_TIMER_REBOOT && ups_data_.test.timer_reboot != -1) {
      value = ups_data_.test.timer_reboot;
    } else if (type == sensor_type::UPS_TIMER_SHUTDOWN && ups_data_.test.timer_shutdown != -1) {
      value = ups_data_.test.timer_shutdown;
    } else if (type == sensor_type::UPS_TIMER_START && ups_data_.test.timer_start != -1) {
      value = ups_data_.test.timer_start;
    }
    
    if (!std::isnan(value)) {
      sensor->publish_state(value);
    }
  }
#endif
  
  // Update binary sensors
#ifdef USE_BINARY_SENSOR
  for (auto& sensor_pair : binary_sensors_) {
    const std::string& type = sensor_pair.first;
    binary_sensor::BinarySensor* sensor = sensor_pair.second;
    
    if (type == binary_sensor_type::HID_LINK) continue;   // owned by set_hid_link_()
    bool state = false;
    
    // Review R2-3/R2-4: on_battery could never be ON, and charging/overload were
    // never computed (always OFF on all five boards). On-battery and charging
    // come from the protocol's own status strings -- the same source HA's
    // on-battery templates use -- matched by prefix/containment, because the
    // protocol appends suffixes (" - Overload", " - Time Limit Expired").
    if (type == binary_sensor_type::ONLINE && ups_data_.power.input_voltage_valid()) {
      state = true;
    } else if (type == binary_sensor_type::ON_BATTERY) {
      state = ups_data_.power.status.rfind(status::ON_BATTERY, 0) == 0;
    } else if (type == binary_sensor_type::LOW_BATTERY) {
      state = ups_data_.battery.is_low();
    } else if (type == binary_sensor_type::CHARGING) {
      state = ups_data_.battery.status.rfind(battery_status::CHARGING, 0) == 0;
    } else if (type == binary_sensor_type::OVERLOAD) {
      state = ups_data_.power.is_overloaded() ||
              ups_data_.power.status.find(" - Overload") != std::string::npos;
    }
    
    sensor->publish_state(state);
  }
#endif
  
  // Update text sensors
#ifdef USE_TEXT_SENSOR  
  for (auto& sensor_pair : text_sensors_) {
    const std::string& type = sensor_pair.first;
    text_sensor::TextSensor* sensor = sensor_pair.second;
    
    std::string value = "";
    
    if (type == text_sensor_type::MODEL && !ups_data_.device.model.empty()) {
      value = ups_data_.device.model;
    } else if (type == text_sensor_type::MANUFACTURER && !ups_data_.device.manufacturer.empty()) {
      value = ups_data_.device.manufacturer;
    } else if (type == text_sensor_type::SERIAL_NUMBER && !ups_data_.device.serial_number.empty()) {
      value = ups_data_.device.serial_number;
    } else if (type == text_sensor_type::FIRMWARE_VERSION && !ups_data_.device.firmware_version.empty()) {
      value = ups_data_.device.firmware_version;
    } else if (type == text_sensor_type::BATTERY_STATUS && !ups_data_.battery.status.empty()) {
      value = ups_data_.battery.status;
    } else if (type == text_sensor_type::UPS_TEST_RESULT && !ups_data_.test.ups_test_result.empty()) {
      value = ups_data_.test.ups_test_result;
    } else if (type == text_sensor_type::UPS_BEEPER_STATUS && !ups_data_.config.beeper_status.empty()) {
      value = ups_data_.config.beeper_status;
    } else if (type == text_sensor_type::INPUT_SENSITIVITY && !ups_data_.config.input_sensitivity.empty()) {
      value = ups_data_.config.input_sensitivity;
    } else if (type == text_sensor_type::STATUS && !ups_data_.power.status.empty()) {
      value = ups_data_.power.status;
    } else if (type == text_sensor_type::PROTOCOL) {
      value = get_protocol_name();
    } else if (type == text_sensor_type::BATTERY_MFR_DATE && !ups_data_.battery.mfr_date.empty()) {
      value = ups_data_.battery.mfr_date;
    } else if (type == text_sensor_type::UPS_MFR_DATE && !ups_data_.device.mfr_date.empty()) {
      value = ups_data_.device.mfr_date;
    } else if (type == text_sensor_type::BATTERY_TYPE && !ups_data_.battery.type.empty()) {
      value = ups_data_.battery.type;
    } else if (type == text_sensor_type::UPS_FIRMWARE_AUX && !ups_data_.device.firmware_aux.empty()) {
      value = ups_data_.device.firmware_aux;
    } else if (type == text_sensor_type::USB_ID && transport_ && transport_->is_connected()) {
      // Static for the life of the connection, but published like any other
      // value: the IDs are logged only at USB init, which happens before the
      // network is up, so a log line can never carry them off the device.
      char usb_id_buf[16];
      snprintf(usb_id_buf, sizeof(usb_id_buf), "%04X:%04X",
               transport_->get_vendor_id(), transport_->get_product_id());
      value = usb_id_buf;
    }
    
    if (!value.empty()) {
      sensor->publish_state(value);
    }
  }
#endif
  
  // Update delay number components
  for (auto* delay_number : delay_numbers_) {
    if (delay_number != nullptr) {
      // Determine which delay value to use based on the delay type
      // This will be handled by the number component itself
      // We just need to trigger an update with the current config values
      // The number component will query the appropriate value
    }
  }
  
  // Log sensor counts (conditional on platform availability)
#ifdef USE_SENSOR
  size_t sensor_count = sensors_.size();
#else
  size_t sensor_count = 0;
#endif
#ifdef USE_BINARY_SENSOR
  size_t binary_sensor_count = binary_sensors_.size(); 
#else
  size_t binary_sensor_count = 0;
#endif
#ifdef USE_TEXT_SENSOR
  size_t text_sensor_count = text_sensors_.size();
#else
  size_t text_sensor_count = 0;
#endif
  
  ESP_LOGV(TAG, "Updated %zu sensors, %zu binary sensors, %zu text sensors", 
           sensor_count, binary_sensor_count, text_sensor_count);
}

// Sensor registration methods (conditional on platform availability)
#ifdef USE_SENSOR
void UpsHidComponent::register_sensor(sensor::Sensor *sens, const std::string &type) {
  sensors_[type] = sens;
  ESP_LOGD(TAG, "Registered sensor: %s", type.c_str());
}
#endif

#ifdef USE_BINARY_SENSOR
void UpsHidComponent::register_binary_sensor(binary_sensor::BinarySensor *sens, const std::string &type) {
  binary_sensors_[type] = sens;
  ESP_LOGD(TAG, "Registered binary sensor: %s", type.c_str());
}
#endif

#ifdef USE_TEXT_SENSOR
void UpsHidComponent::register_text_sensor(text_sensor::TextSensor *sens, const std::string &type) {
  text_sensors_[type] = sens;
  ESP_LOGD(TAG, "Registered text sensor: %s", type.c_str());
}
#endif

void UpsHidComponent::register_delay_number(UpsDelayNumber *number) {
  delay_numbers_.push_back(number);
  ESP_LOGD(TAG, "Registered delay number component");
}

// Test control methods
bool UpsHidComponent::start_battery_test_quick() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for battery test");
    return false;
  }
  return active_protocol_->start_battery_test_quick();
}

bool UpsHidComponent::start_battery_test_deep() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for battery test");
    return false;
  }
  return active_protocol_->start_battery_test_deep();
}

bool UpsHidComponent::stop_battery_test() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for battery test");
    return false;
  }
  return active_protocol_->stop_battery_test();
}

bool UpsHidComponent::start_ups_test() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for UPS test");
    return false;
  }
  return active_protocol_->start_ups_test();
}

bool UpsHidComponent::stop_ups_test() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for UPS test");
    return false;
  }
  return active_protocol_->stop_ups_test();
}

// Beeper control methods
bool UpsHidComponent::beeper_enable() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for beeper control");
    return false;
  }
  return active_protocol_->beeper_enable();
}

bool UpsHidComponent::beeper_disable() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for beeper control");
    return false;
  }
  return active_protocol_->beeper_disable();
}

bool UpsHidComponent::beeper_mute() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for beeper control");
    return false;
  }
  return active_protocol_->beeper_mute();
}

bool UpsHidComponent::beeper_test() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for beeper control");
    return false;
  }
  return active_protocol_->beeper_test();
}

// Delay configuration methods
bool UpsHidComponent::set_shutdown_delay(int seconds) {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for delay configuration");
    return false;
  }
  return active_protocol_->set_shutdown_delay(seconds);
}

bool UpsHidComponent::set_start_delay(int seconds) {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for delay configuration");
    return false;
  }
  return active_protocol_->set_start_delay(seconds);
}

bool UpsHidComponent::set_reboot_delay(int seconds) {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for delay configuration");
    return false;
  }
  return active_protocol_->set_reboot_delay(seconds);
}

// Additional protocol access method
std::string UpsHidComponent::get_protocol_name() const {
  if (active_protocol_) {
    return active_protocol_->get_protocol_name();
  }
  return protocol::NONE;
}


// Error rate limiting helpers.
//
// *** BOTH FUNCTIONS ARE DEAD -- nothing calls either, here or upstream. ***
// They are kept only because deleting them silently would leave the next reader with no
// record of WHY: the limiters they take are private to UpsHidComponent, while the USB
// warnings they were meant to throttle are emitted by Esp32UsbTransport, a different class.
// Full reasoning, the spam measurement and the options are on the ErrorRateLimit struct in
// ups_hid.h. Do not wire these without fixing that layering first.
bool UpsHidComponent::should_log_error(ErrorRateLimit& limiter) {
  uint32_t now = millis();
  
  if (limiter.error_count < ErrorRateLimit::MAX_BURST) {
    limiter.error_count++;
    limiter.last_error_time = now;
    return true;
  }
  
  if (now - limiter.last_error_time > ErrorRateLimit::RATE_LIMIT_MS) {
    limiter.error_count = 1;
    limiter.suppressed_count = 0;
    limiter.last_error_time = now;
    return true;
  }
  
  limiter.suppressed_count++;
  return false;
}

void UpsHidComponent::log_suppressed_errors(ErrorRateLimit& limiter) {
  if (limiter.suppressed_count > 0) {
    ESP_LOGW(TAG, "Suppressed %u similar errors in the last %u ms", 
             (unsigned) limiter.suppressed_count, (unsigned) ErrorRateLimit::RATE_LIMIT_MS);
    limiter.suppressed_count = 0;
  }
}

void UpsHidComponent::cleanup() {
  if (transport_) {
    transport_->deinitialize();
    transport_.reset();
  }
  
  active_protocol_.reset();
  connected_ = false;
  
  ESP_LOGD(TAG, "Component cleanup completed");
}

// Timer polling implementation
void UpsHidComponent::check_and_update_timers() {
  if (!active_protocol_) return;
  
  uint32_t now = millis();
  
  // Check if we need to poll timers
  bool should_poll_timers = false;
  
  if (fast_polling_mode_) {
    // In fast polling mode, check every 2 seconds
    if (now - last_timer_poll_ >= FAST_POLL_INTERVAL_MS) {
      should_poll_timers = true;
    }
  } else {
    // Check if any timers might be active (less frequent check)
    if (now - last_timer_poll_ >= get_update_interval()) {
      should_poll_timers = true;
    }
  }
  
  if (should_poll_timers) {
    last_timer_poll_ = now;
    
    // Try to read timer data
    UpsData timer_data = ups_data_;  // Copy current data
    if (active_protocol_->read_timer_data(timer_data)) {
      // Update only timer-related fields
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        ups_data_.test.timer_shutdown = timer_data.test.timer_shutdown;
        ups_data_.test.timer_start = timer_data.test.timer_start;
        ups_data_.test.timer_reboot = timer_data.test.timer_reboot;
      }
      
      // Update fast polling mode based on timer activity
      bool timers_active = has_active_timers();
      if (timers_active != fast_polling_mode_) {
        set_fast_polling_mode(timers_active);
      }
      
      // Update timer sensors immediately when values change
      update_sensors();
    }
  }
}

bool UpsHidComponent::has_active_timers() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return (ups_data_.test.timer_shutdown > 0 || 
          ups_data_.test.timer_start > 0 || 
          ups_data_.test.timer_reboot > 0);
}

void UpsHidComponent::set_fast_polling_mode(bool enable) {
  if (enable != fast_polling_mode_) {
    fast_polling_mode_ = enable;
    if (enable) {
      ESP_LOGI(TAG, "Enabled fast polling for timer countdown");
    } else {
      ESP_LOGI(TAG, "Disabled fast polling, returning to normal interval");
    }
  }
}

// Convenient state getters for lambda expressions (no sensor entities required).
// They read the last COMPLETE good pass, never the live struct (review R4-2/R4-3).
bool UpsHidComponent::is_online() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // UPS is online when input voltage is valid (same logic as binary sensor update)
  return last_good_data_.power.input_voltage_valid();
}

bool UpsHidComponent::is_on_battery() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // UPS is on battery when NOT online (opposite of online state)
  return !last_good_data_.power.input_voltage_valid();
}

bool UpsHidComponent::is_low_battery() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // Use battery's built-in low battery detection
  return last_good_data_.battery.is_low();
}

bool UpsHidComponent::is_charging() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // Charging when online AND battery level is not 100%
  return last_good_data_.power.input_voltage_valid() && 
         last_good_data_.battery.is_valid() && 
         !std::isnan(last_good_data_.battery.level) && 
         last_good_data_.battery.level < 100.0f;
}

bool UpsHidComponent::has_fault() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // Check for various fault conditions based on available data
  return last_good_data_.power.is_input_out_of_range() || 
         (!last_good_data_.power.is_valid() && !last_good_data_.battery.is_valid());
}

bool UpsHidComponent::is_overloaded() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // Use power's built-in overload detection
  return last_good_data_.power.is_overloaded();
}

float UpsHidComponent::get_battery_level() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return last_good_data_.battery.is_valid() ? last_good_data_.battery.level : NAN;
}

float UpsHidComponent::get_input_voltage() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return last_good_data_.power.input_voltage;
}

float UpsHidComponent::get_output_voltage() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return last_good_data_.power.output_voltage;
}

float UpsHidComponent::get_load_percent() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return last_good_data_.power.load_percent;
}

float UpsHidComponent::get_runtime_minutes() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return last_good_data_.battery.runtime_minutes;
}


} // namespace ups_hid
} // namespace esphome