#pragma once

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

// Forward declarations for optional sensor platforms
#ifdef USE_SENSOR
#include "sensor_numeric.h"
namespace esphome { namespace sensor { class Sensor; } }
#endif

#ifdef USE_BINARY_SENSOR  
#include "sensor_binary.h"
namespace esphome { namespace binary_sensor { class BinarySensor; } }
#endif

#ifdef USE_TEXT_SENSOR
#include "sensor_text.h" 
namespace esphome { namespace text_sensor { class TextSensor; } }
#endif

#include <memory>
#include <vector>
#include <unordered_map>
#include <string>
#include <mutex>
#include <atomic>

#ifdef USE_ESP32
#include "esp_err.h"
#include "usb/usb_host.h"
#include "usb/usb_types_ch9.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"
#include "driver/gpio.h"
#include <set>
#include <map>

// USB HID Class defines
// USB HID Class constant is now defined in hid_constants.h

#endif

// Include the clean refactored architecture
#include "data_composite.h"
#include "transport_interface.h"
#include "protocol_factory.h"
#include "constants_hid.h"

namespace esphome
{
  namespace ups_hid
  {

    static const char *const TAG = "ups_hid";
    
    // Forward declarations
    class UpsProtocolBase;
    class IUsbTransport;

    class UpsHidComponent : public PollingComponent
    {
    public:
      UpsHidComponent() = default;
      ~UpsHidComponent() = default;

      void setup() override;
      void update() override;
      void dump_config() override;
      float get_setup_priority() const override { return setup_priority::DATA; }

      // Configuration setters with validation
      void set_simulation_mode(bool simulation_mode) { simulation_mode_ = simulation_mode; }
      void set_usb_vendor_id(uint16_t vendor_id) { 
        usb_vendor_id_ = vendor_id; 
      }
      void set_usb_product_id(uint16_t product_id) { 
        usb_product_id_ = product_id; 
      }
      void set_protocol_timeout(uint32_t timeout_ms) { 
        // Bound timeout between 5 seconds and 5 minutes for safety
        protocol_timeout_ms_ = std::max(static_cast<uint32_t>(5000), 
                                       std::min(timeout_ms, static_cast<uint32_t>(300000)));
      }
      void set_protocol_selection(const std::string &protocol) { protocol_selection_ = protocol; }
      void set_fallback_nominal_voltage(float voltage) { fallback_nominal_voltage_ = voltage; }

      // HID stall handling (fail-fast + recovery). All off by default, which keeps
      // the pre-existing behaviour. Design: Home Automation repo,
      // docs/plans/ups-monitor-usb-stall.md, "P2 + P3 build design".
      void set_stall_fail_fast(bool v) { stall_fail_fast_ = v; }
      void set_stall_auto_recover(bool v) { stall_auto_recover_ = v; }
      void set_stall_recover_after(uint32_t ms) { stall_recover_after_ms_ = ms; }
      void set_stall_escalate_after(uint32_t ms) { stall_escalate_after_ms_ = ms; }
      void set_stall_min_interval(uint32_t ms) { stall_min_interval_ms_ = ms; }
      void set_stall_max_attempts(uint32_t n) { stall_max_attempts_ = n; }

      // Manual recovery and fault injection (recovery_action buttons). Manual
      // actions bypass the rate limit -- a human pressed them.
      void manual_usb_port_reset();
      void manual_reboot();
      void inject_stall();
      void clear_injected_stall();

      // Data getters for sensors (thread-safe)
      // LIVE struct -- may be mid-pass or cleared. Only for the detected protocol.
      UpsData get_ups_data() const { 
        std::lock_guard<std::mutex> lock(data_mutex_);
        return ups_data_; 
      }
      // The last complete good pass: what any consumer of READINGS should use.
      UpsData get_last_good_data() const {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return last_good_data_;
      }
      std::string get_protocol_name() const;
      uint32_t get_protocol_timeout() const { return protocol_timeout_ms_; }
      float get_fallback_nominal_voltage() const { return fallback_nominal_voltage_; }
      
      // Convenient state getters for lambda expressions (no sensor entities required)
      bool is_online() const;
      bool is_on_battery() const;  
      bool is_low_battery() const;
      bool is_charging() const;
      bool has_fault() const;
      bool is_overloaded() const;
      float get_battery_level() const;
      float get_input_voltage() const;
      float get_output_voltage() const;
      float get_load_percent() const;
      float get_runtime_minutes() const;
      
      // Test control methods
      bool start_battery_test_quick();
      bool start_battery_test_deep();
      bool stop_battery_test();
      bool start_ups_test();
      bool stop_ups_test();
      
      // Beeper control methods
      bool beeper_enable();
      bool beeper_disable();
      bool beeper_mute();
      bool beeper_test();
      
      // Delay configuration methods
      bool set_shutdown_delay(int seconds);
      bool set_start_delay(int seconds);
      bool set_reboot_delay(int seconds);
      void request_delay_refresh() { /* No-op for now - could trigger update if needed */ }

      // Sensor registration methods (conditional on platform availability)
#ifdef USE_SENSOR      
      void register_sensor(sensor::Sensor *sens, const std::string &type);
#endif
#ifdef USE_BINARY_SENSOR
      void register_binary_sensor(binary_sensor::BinarySensor *sens, const std::string &type);
#endif
#ifdef USE_TEXT_SENSOR
      void register_text_sensor(text_sensor::TextSensor *sens, const std::string &type);
#endif
      void register_delay_number(class UpsDelayNumber *number);
      
      // Protocol access for button components
      UpsProtocolBase* get_active_protocol() const { return active_protocol_.get(); }

    protected:
      bool simulation_mode_{false};
      uint16_t usb_vendor_id_{0};  // 0 means auto-detect
      uint16_t usb_product_id_{0}; // 0 means auto-detect
      uint32_t protocol_timeout_ms_{10000};
      std::string protocol_selection_{"auto"};
      float fallback_nominal_voltage_{230.0f};  // European standard (230V) for international compatibility

      bool connected_{false};
      uint32_t last_successful_read_{0};
      uint32_t consecutive_failures_{0};
      uint32_t max_consecutive_failures_{5};  // Limit re-detection attempts
      UpsData ups_data_;
      mutable std::mutex data_mutex_;  // Protect ups_data_ access
      
      // Fast polling for timer countdown
      bool fast_polling_mode_{false};
      uint32_t last_timer_poll_{0};
      static constexpr uint32_t FAST_POLL_INTERVAL_MS = 2000;  // 2 seconds during countdown
      
      // *** DEAD CODE -- NEVER CALLED, in this fork or upstream. ***
      //
      // Do NOT read this as "USB error logging is rate limited". It is not, anywhere. This
      // block is a false guardrail; that is the only reason it is still here rather than
      // deleted, and the comment is the fix for it.
      //
      //   * Zero call sites, and that is STRUCTURAL rather than the result of a grep: all
      //     four names below are private to UpsHidComponent, only ups_hid.cpp defines that
      //     class's methods, and there are no friend declarations. Nothing else CAN reach them.
      //   * Inherited, not a regression. psarossy/esphome-components@main carries byte-identical
      //     code at these same line numbers and is likewise uncalled. There is no commit that
      //     removed the callers -- do not go looking for one.
      //   * It was never wired because it cannot reach what it is named for: the USB warnings
      //     are emitted by Esp32UsbTransport, a DIFFERENT class behind IUsbTransport with no
      //     back-pointer to the component. Wiring this means fixing that layering first.
      //
      // The unthrottled spam path, for whoever picks this up: a CyberPower poll issues ~13
      // read_hid_report() calls, each able to warn from transport_esp32.cpp (~262/267/271),
      // plus one each from read_ups_data() and update() => ~15 lines per FAILED poll. It is
      // unbounded because update()'s READ_FAILED branch never calls mark_failed() -- unlike
      // the detection branch, which does. That asymmetry is deliberate and correct for a UPS
      // monitor (it must not stop watching), so do not "fix" it to quiet the log.
      // Bounded in practice by two things: a clean disconnect is silent (update() returns
      // early on !is_connected), and the timeout path trips the task watchdog long before 13
      // timeouts accumulate, so sustained spam needs the fast-fail paths specifically.
      // Never observed on the fleet as of 2026-08-24.
      //
      // Options, deferral rationale and evidence: Home Automation repo,
      // docs/reference/esphome-ups-monitor.md, "ErrorRateLimit IS DEAD CODE".
      struct ErrorRateLimit {
        uint32_t last_error_time{0};
        uint32_t error_count{0};
        uint32_t suppressed_count{0};
        static constexpr uint32_t RATE_LIMIT_MS = 5000;  // 5 seconds between repeated errors
        static constexpr uint32_t MAX_BURST = 3;         // Allow 3 errors before rate limiting
      };
      ErrorRateLimit usb_error_limiter_;       // UNUSED -- see the DEAD CODE note above
      ErrorRateLimit protocol_error_limiter_;  // UNUSED -- see the DEAD CODE note above

      // Clean architecture members
      std::unique_ptr<IUsbTransport> transport_;
      std::unique_ptr<UpsProtocolBase> active_protocol_;
      
      // Sensor storage (conditional on platform availability)
#ifdef USE_SENSOR      
      std::unordered_map<std::string, sensor::Sensor *> sensors_;
#endif
#ifdef USE_BINARY_SENSOR
      std::unordered_map<std::string, binary_sensor::BinarySensor *> binary_sensors_;
#endif
#ifdef USE_TEXT_SENSOR
      std::unordered_map<std::string, text_sensor::TextSensor *> text_sensors_;
#endif
      std::vector<class UpsDelayNumber *> delay_numbers_;

      // ── HID stall state ──
      bool stall_fail_fast_{false};
      bool stall_auto_recover_{false};
      uint32_t stall_recover_after_ms_{45000};     // D1: ~3 timeouts at the fleet's 15 s
      uint32_t stall_escalate_after_ms_{60000};    // port cycle -> reboot if still down
      uint32_t stall_min_interval_ms_{600000};     // D1: one attempt per 10 min
      uint32_t stall_max_attempts_{3};             // then stay degraded; never boot-loop

      enum class RecoveryPhase : uint8_t { NONE, PORT_CYCLED };
      RecoveryPhase recovery_phase_{RecoveryPhase::NONE};
      bool recovery_manual_{false};
      uint32_t recovery_started_ms_{0};
      uint32_t last_recovery_ms_{0};               // 0 = none since boot
      uint32_t recovery_attempts_{0};              // since the last good read; survives reboots
      bool booted_from_recovery_{false};
      bool restored_log_pending_{false};           // log "restored" on the first good read
      const char *recovery_path_{"none"};
      bool hid_link_known_{false};
      bool hid_link_up_{false};
      bool stall_gave_up_logged_{false};
      bool stall_limited_logged_{false};
      bool boot_log_pending_{false};               // "booted from a recovery reboot", deferred
      bool port_cycle_disabled_{false};            // a port cycle crashed the board once
      uint32_t last_down_log_ms_{0};
      bool readings_published_{false};             // a good read has published since boot
      bool readings_invalidated_{false};           // invalidated since the last good read
      // Written on the main loop, read by nut_server's own FreeRTOS task. Cleared
      // UNDER data_mutex_ before a pass resets the struct (review R4-2).
      std::atomic<bool> readings_valid_{false};
      // The last COMPLETE good pass. Every public getter reads this, never the
      // live struct, which is reset at the start of each pass and half-filled
      // during a failed or stalled one (reviews R2-1, R4-2, R4-3).
      UpsData last_good_data_;
      bool leak_spent_logged_{false};
      void mark_link_down_();                      // link OFF + readings unknown (fail-fast)
      void clear_port_cycle_flag_();
      // Lines logged in setup() or the first polls never reach syslog (WiFi and
      // the forwarder are not up yet), so the ones the alerting keys on wait.
      static constexpr uint32_t LOG_SHIP_DELAY_MS = 30000;
      // While the link is down, WARN at this cadence -- fail-fast leaves no
      // repeating timeout lines, and the log alert needs a recurring signal.
      static constexpr uint32_t DOWN_LOG_INTERVAL_MS = 60000;
      void flush_deferred_logs_();

      bool handle_stall_();                        // true => skip this update's read pass
      void set_hid_link_(bool up);
      void invalidate_ups_sensors_();
      void start_port_recovery_(bool manual, uint32_t stall_age_ms);
      void reboot_recovery_(bool manual, const char *why);
      void note_good_read_();
      void load_stall_rtc_();
      void save_stall_rtc_(bool recovery_reboot);

      // Core methods
      bool initialize_transport();
      bool detect_protocol();
      bool read_ups_data();
      void update_sensors();
      
      // Timer polling methods
      void check_and_update_timers();
      bool has_active_timers() const;
      void set_fast_polling_mode(bool enable);
      
      // Error rate limiting helpers -- BOTH UNUSED; see the DEAD CODE note on ErrorRateLimit.
      bool should_log_error(ErrorRateLimit& limiter);
      void log_suppressed_errors(ErrorRateLimit& limiter);

    public:
      // Transport abstraction methods (accessible by protocol classes)
      esp_err_t hid_get_report(uint8_t report_type, uint8_t report_id, 
                             uint8_t* data, size_t* data_len, 
                             uint32_t timeout_ms = 1000);
      esp_err_t hid_set_report(uint8_t report_type, uint8_t report_id,
                             const uint8_t* data, size_t data_len,
                             uint32_t timeout_ms = 1000);

      // Descriptor-driven lookup: "which report declares this usage?" -- the
      // replacement for guessing report IDs. False also means AMBIGUOUS (declared
      // by more than one report), which is deliberate; see transport_interface.h.
      bool find_report_for_usage(uint16_t usage_page, uint8_t usage, uint8_t* report_id);
      uint8_t usage_report_count(uint16_t usage_page, uint8_t usage) {
        return transport_ ? transport_->usage_report_count(usage_page, usage) : 0xFF;
      }
      bool usage_map_known();
      esp_err_t get_string_descriptor(uint8_t string_index, std::string& result);
      
      // Transport information
      bool is_connected() const;
      // Connected AND the last read pass succeeded AND the link is not down.
      // Consumers that DERIVE state from the data (nut_server, the status LED)
      // must use this: after a failed read or a stall the struct is cleared, and
      // a cleared struct reads as "on battery + fault". Review R2-1.
      bool readings_valid() const { return is_connected() && readings_valid_; }
      uint16_t get_vendor_id() const; 
      uint16_t get_product_id() const;
      
      // Legacy compatibility for protocols
      bool is_device_connected() const { return is_connected(); }
      esp_err_t usb_get_string_descriptor(uint8_t string_index, std::string& result) {
        return get_string_descriptor(string_index, result);
      }
      

    private:
      // Internal helper methods
      void cleanup();
    };

    // Base class for UPS protocols
    class UpsProtocolBase
    {
    public:
      explicit UpsProtocolBase(UpsHidComponent *parent) : parent_(parent) {}
      virtual ~UpsProtocolBase() = default;

      virtual bool detect() = 0;
      virtual bool initialize() = 0;
      virtual bool read_data(UpsData &data) = 0;
      virtual DeviceInfo::DetectedProtocol get_protocol_type() const = 0;
      virtual std::string get_protocol_name() const = 0;
      
      // Beeper control methods
      virtual bool beeper_enable() { return false; }
      virtual bool beeper_disable() { return false; }
      virtual bool beeper_mute() { return false; }
      virtual bool beeper_test() { return false; }
      
      // UPS and battery test methods
      virtual bool start_battery_test_quick() { return false; }
      virtual bool start_battery_test_deep() { return false; }
      virtual bool stop_battery_test() { return false; }
      virtual bool start_ups_test() { return false; }
      virtual bool stop_ups_test() { return false; }
      
      // Timer polling method for real-time countdown
      virtual bool read_timer_data(UpsData &data) { return false; }
      
      // Delay configuration methods
      virtual bool set_shutdown_delay(int seconds) { return false; }
      virtual bool set_start_delay(int seconds) { return false; }
      virtual bool set_reboot_delay(int seconds) { return false; }

    protected:
      UpsHidComponent *parent_;

      bool send_command(const std::vector<uint8_t> &cmd, std::vector<uint8_t> &response, uint32_t timeout_ms = 1000);
      std::string bytes_to_string(const std::vector<uint8_t> &data);
    };


  } // namespace ups_hid
} // namespace esphome