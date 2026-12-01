#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>

#include "moto/ble_protocol/ble_protocol.hpp"
#include "moto_nav_presenter.hpp"
#include "motion_heading_fusion.hpp"

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif

class PhoneNavBridge {
 public:
  using SendCallback = bool (*)(const moto::ble::Message& message,
                                std::uint8_t frame_flags,
                                void* context);

  explicit PhoneNavBridge(moto::nav::NavPresenter& presenter);

  void set_sender(SendCallback callback, void* context) noexcept;
  void install_ui_callbacks();
  // Starts the sole background owner of NavPresenter and all LVGL writes.
  // BLE/IMU callbacks only retain state and signal this low-priority task.
  bool start_renderer();
#ifndef ESP_PLATFORM
  // Deterministic pump for native tests. Production firmware always uses the
  // task created by start_renderer().
  void render_pending_for_test();
#endif
  void on_link_state(bool active);
  void on_imu_sample(float heading_rate_dps, std::uint64_t sample_ms);
  void update_demo(std::uint64_t now_ms);
  // Full-rate phone sensor stream (0x18-0x1E), one slot per message family.
  enum class SensorFamily : std::size_t {
    Fix = 0,
    RawMotion = 1,
    FusedMotion = 2,
    Barometer = 3,
    Pedometer = 4,
    Activity = 5,
    Environment = 6,
    Count = 7,
  };
  struct SensorStreamState {
    moto::ble::SensorFix fix{};
    moto::ble::MotionRaw raw{};
    moto::ble::MotionFused fused{};
    moto::ble::BarometerState barometer{};
    moto::ble::PedometerState pedometer{};
    moto::ble::ActivityState activity{};
    moto::ble::EnvironmentState environment{};
    // Monotonic time of the latest frame, frame counter, and whether the
    // family went silent after having reported (logged once per silence).
    std::uint64_t last_ms[static_cast<std::size_t>(SensorFamily::Count)] = {};
    std::uint32_t received[static_cast<std::size_t>(SensorFamily::Count)] = {};
    bool stale[static_cast<std::size_t>(SensorFamily::Count)] = {};
  };
  // Requires state_mutex_. Copy of the latest frames for tests/diagnostics.
  // Thread-safe copy of the latest full-rate sensor frames (0x18-0x1E).
  SensorStreamState sensor_stream() const;
  moto::ble::AckStatus on_message(
      const moto::ble::ReassembledMessage& message);

 private:
  struct GeometryAssembly {
    bool active = false;
    bool complete = false;
    std::uint32_t route_token = 0;
    std::uint32_t route_generation = 0;
    std::uint16_t chunk_count = 0;
    std::uint16_t next_chunk = 0;
    std::uint16_t total_point_count = 0;
    std::uint16_t point_count = 0;
    moto::ble::GeoPointE6 origin_e6{};
    moto::nav::Gcj02Point origin{};
    std::array<moto::nav::Gcj02Point,
               moto::nav::kRouteViewPointCapacity>
        points{};
  };

  static void page_changed(moto_ui_page_t page, void* context);
  static void music_command(moto_music_command_t command, void* context);
  static void demo_changed(uint8_t enabled, void* context);

  void consume_navigation(const moto::ble::NavigationSnapshot& input);
  moto::ble::AckStatus consume_geometry(
      const moto::ble::RouteGeometry& input);
  void consume_traffic(const moto::ble::TrafficDeviation& input);
  void consume_media(const moto::ble::MediaState& input);
  void consume_altitude(const moto::ble::AltitudeState& input);
  // Idle phone GNSS fix (no route active). Feeds the weather page only; the
  // navigation snapshot keeps reporting that no route is running.
  void consume_location(const moto::ble::LocationFix& input);
  // Continuous idle phone sensor stream (about 1 Hz): anchors the compass to
  // the phone heading, feeds phone speed and keeps the weather page positioned.
  // Live guidance (NavigationSnapshot with a destination) always wins.
  void consume_telemetry(const moto::ble::RiderTelemetry& input);
  // Full-rate phone sensor stream (0x18-0x1E). The round screen keeps the
  // latest frame of every family for the serial log and for future pages;
  // none of them changes the compass, weather or altitude pages, which stay
  // driven by RiderTelemetry and AltitudeState.
  void consume_sensor_fix(const moto::ble::SensorFix& input);
  void consume_motion_raw(const moto::ble::MotionRaw& input);
  void consume_motion_fused(const moto::ble::MotionFused& input);
  void consume_barometer(const moto::ble::BarometerState& input);
  void consume_pedometer(const moto::ble::PedometerState& input);
  void consume_activity(const moto::ble::ActivityState& input);
  void consume_environment(const moto::ble::EnvironmentState& input);
  void sensor_stream_locked(SensorStreamState& out) const;
  // Requires state_mutex_. Marks families silent for kTelemetryStaleMs.
  void expire_sensor_stream_locked(std::uint64_t now_ms);
  // Requires state_mutex_. Records a frame and returns true when the caller
  // should log it (first frame, then once per log_interval_ms).
  bool note_sensor_frame_locked(SensorFamily family, std::uint64_t now_ms,
                                std::uint64_t log_interval_ms);
  // Requires state_mutex_. True while a NavigationSnapshot carrying a
  // destination arrived recently, i.e. the navigation app owns speed/heading.
  bool guidance_live_locked(std::uint64_t now_ms) const noexcept;
  moto::ble::AckStatus consume_map_scene(const moto::ble::MapScene& input);
  // Requires state_mutex_. This helper never calls LVGL or the BLE sender.
  void apply_geometry_locked(moto::nav::NavSnapshot& target);
  moto::nav::NavSnapshot& phone_snapshot_locked() noexcept;
  void present_navigation();
  void present_motion();
  void request_render(std::uint32_t flags) noexcept;
  void render_pending();
#ifdef ESP_PLATFORM
  static void render_task(void* context);
  void run_renderer();
#endif
  void send_page_command(moto_ui_page_t page);
  void send_music_command(moto_music_command_t command);
  void send_device_command(moto::ble::DeviceCommand command);
  void set_demo_active(bool active);
  // Fill an existing member in place. NavSnapshot contains the bounded map
  // window and is intentionally several kilobytes; returning one by value can
  // overflow the small FreeRTOS demo-task stack as road density grows.
  static void fill_demo_snapshot(moto::nav::NavSnapshot& output,
                                 std::uint64_t elapsed_ms);

  moto::nav::NavPresenter& presenter_;
  moto::nav::NavSnapshot snapshot_{};
  // Only the render task writes these retained copies. They let state_mutex_
  // be released before waiting for LVGL or running the relatively expensive
  // road/building projection.
  moto::nav::NavSnapshot render_snapshot_{};
  GeometryAssembly geometry_{};
  SendCallback sender_ = nullptr;
  void* sender_context_ = nullptr;
  // BLE decoding runs on moto_ble_rx while touch callbacks run on the LVGL
  // worker. Protect every access to the shared navigation/session/command
  // state, and release this mutex before calling LVGL or the BLE sender.
  mutable std::mutex state_mutex_;
  std::uint32_t phone_session_id_ = 0;
  std::uint16_t next_command_id_ = 1;
  bool link_active_ = false;
  moto_ui_phone_connection_t ui_phone_connection_ = MOTO_UI_PHONE_OFFLINE;
  moto::ble::MediaState media_state_{};
  moto::ble::MediaState render_media_state_{};
  bool music_page_enabled_ = false;
  bool render_music_page_enabled_ = false;
  bool altitude_page_enabled_ = false;
  bool render_altitude_page_enabled_ = false;
  moto_ui_phone_connection_t render_phone_connection_ =
      MOTO_UI_PHONE_OFFLINE;
  bool render_demo_active_ = false;
  enum RenderFlag : std::uint32_t {
    RenderNavigation = 1U << 0U,
    RenderMotion = 1U << 1U,
    RenderMedia = 1U << 2U,
  };
  std::atomic<std::uint32_t> pending_render_flags_{0};
#ifdef ESP_PLATFORM
  std::atomic<TaskHandle_t> render_task_handle_{nullptr};
#endif
  MotionHeadingFusion heading_fusion_;
  std::uint64_t last_motion_present_ms_ = 0;
  moto::nav::NavSnapshot snapshot_before_demo_{};
  std::uint64_t demo_started_ms_ = 0;
  bool demo_active_ = false;
  // Navigation-frame watchdog. A connected phone that never starts navigating
  // otherwise leaves the compass page at zero. The built-in demo fixture acts
  // as a fallback until a real frame arrives; a manual demo toggle suppresses
  // the automatic path for the current link.
  std::uint64_t link_since_ms_ = 0;
  std::uint64_t last_nav_frame_ms_ = 0;
  bool fallback_auto_ = false;
  bool fallback_suppressed_ = false;
  // RiderTelemetry bookkeeping. Monotonic timestamp of the last idle sensor
  // frame; zero means no frame on this link. Values are retained so an idle
  // navigation app's periodic snapshot cannot blank them between frames.
  std::uint64_t last_telemetry_ms_ = 0;
  std::uint64_t last_telemetry_log_ms_ = 0;
  float telemetry_speed_mps_ = 0.0F;
  float telemetry_accuracy_m_ = 0.0F;
  bool telemetry_has_fix_ = false;
  // Latest full-rate sensor frames (0x18-0x1E) and their bookkeeping.
  SensorStreamState sensor_stream_{};
  std::uint64_t sensor_log_ms_[static_cast<std::size_t>(SensorFamily::Count)] = {};
  bool nav_frame_has_destination_ = false;
};
