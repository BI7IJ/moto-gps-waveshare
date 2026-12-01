#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace moto::ble {

using Bytes = std::vector<std::uint8_t>;
using TimestampMs = std::uint64_t;

constexpr std::uint8_t kFrameMagic = 0xB7;
constexpr std::uint8_t kProtocolVersion = 1;
constexpr std::uint8_t kPayloadRevision = 1;
// ESP32 is the GATT server/peripheral. The phone writes PhoneToDevice and
// subscribes to DeviceToPhone notifications.
inline constexpr char kServiceUuid[] =
    "7e57a000-b50c-4b6a-9c57-40a54e8e1000";
inline constexpr char kPhoneToDeviceUuid[] =
    "7e57a001-b50c-4b6a-9c57-40a54e8e1000";
inline constexpr char kDeviceToPhoneUuid[] =
    "7e57a002-b50c-4b6a-9c57-40a54e8e1000";
inline constexpr char kCccdUuid[] =
    "00002902-0000-1000-8000-00805f9b34fb";

enum GattRequirement : std::uint8_t {
  GattWrite = 1U << 0U,
  GattWriteWithoutResponse = 1U << 1U,
  GattNotify = 1U << 2U,
  GattCccd = 1U << 3U,
  GattEncryptedPermission = 1U << 4U,
};

constexpr std::uint8_t kPhoneToDeviceGattRequirements =
    GattWrite | GattWriteWithoutResponse | GattEncryptedPermission;
constexpr std::uint8_t kDeviceToPhoneGattRequirements =
    GattNotify | GattCccd | GattEncryptedPermission;
constexpr std::size_t kFrameHeaderSize = 10;
constexpr std::size_t kFrameCrcSize = 2;
constexpr std::size_t kFrameOverhead =
    kFrameHeaderSize + kFrameCrcSize;
constexpr std::size_t kMaxBleAttributeValueSize = 512;
constexpr std::size_t kDefaultMaxMessageSize = 4'096;
// Matches nav::kRouteViewPointCapacity. RouteGeometry is the bounded local
// display window, not the phone's complete provider route.
constexpr std::size_t kMaxRoutePointsPerChunk = 24;
constexpr std::size_t kMaxTrafficSegments = 64;
// One replaceable, rider-centred minimap window.  The complete Jinan database
// remains on the phone; these limits bound ESP32 RAM and LVGL object counts.
constexpr std::size_t kMaxMapSceneRoads = 24;
constexpr std::size_t kMaxMapSceneRoadPoints = 192;
constexpr std::size_t kMaxMapSceneBuildings = 16;
constexpr std::size_t kMaxMapSceneBuildingPoints = 128;

struct ByteView {
  const std::uint8_t* data = nullptr;
  std::size_t size = 0;

  constexpr ByteView() = default;
  constexpr ByteView(const std::uint8_t* bytes, std::size_t byte_count)
      : data(bytes), size(byte_count) {}
  explicit ByteView(const Bytes& bytes) : data(bytes.data()), size(bytes.size()) {}
};

enum class Error : std::uint8_t {
  None = 0,
  InvalidArgument,
  FrameTooShort,
  FrameTooLarge,
  BadMagic,
  UnsupportedVersion,
  ReservedFlags,
  SequenceZero,
  InvalidFragment,
  LengthMismatch,
  CrcMismatch,
  MessageTooLarge,
  MissingStart,
  UnexpectedFragment,
  FragmentConflict,
  StaleSequence,
  ReassemblyTimeout,
  UnknownMessageType,
  UnsupportedPayloadRevision,
  TruncatedPayload,
  TrailingPayload,
  InvalidEnum,
  OutOfRange,
  StringTooLong,
  TooManyItems,
  InvalidVarint,
};

const char* to_string(Error error) noexcept;

template <typename T>
struct Result {
  T value{};
  Error error = Error::None;
  std::size_t offset = 0;

  [[nodiscard]] constexpr bool ok() const noexcept {
    return error == Error::None;
  }
};

enum class MessageType : std::uint8_t {
  ConnectionStatus = 0x01,
  Heartbeat = 0x02,
  Ack = 0x03,
  NavigationSnapshot = 0x10,
  RouteGeometry = 0x11,
  TrafficDeviation = 0x12,
  MediaState = 0x13,
  MapScene = 0x14,
  AltitudeState = 0x15,
  LocationFix = 0x16,
  RiderTelemetry = 0x17,
  SensorFix = 0x18,
  MotionRaw = 0x19,
  MotionFused = 0x1A,
  BarometerState = 0x1B,
  PedometerState = 0x1C,
  ActivityState = 0x1D,
  EnvironmentState = 0x1E,
  DeviceCommand = 0x20,
};

enum FrameFlag : std::uint8_t {
  FrameStart = 1U << 0U,
  FrameEnd = 1U << 1U,
  AckRequested = 1U << 2U,
  Urgent = 1U << 3U,
};

constexpr std::uint8_t kKnownFrameFlags =
    FrameStart | FrameEnd | AckRequested | Urgent;
constexpr std::uint8_t kApplicationFrameFlags = AckRequested | Urgent;

struct Frame {
  std::uint8_t version = kProtocolVersion;
  MessageType type = MessageType::Heartbeat;
  std::uint8_t flags = 0;
  std::uint16_t sequence = 0;
  std::uint16_t fragment_offset = 0;
  std::uint16_t message_length = 0;
  Bytes payload;
};

using BytesResult = Result<Bytes>;
using FrameResult = Result<Frame>;
using FramesResult = Result<std::vector<Bytes>>;

[[nodiscard]] std::uint16_t crc16_ccitt_false(ByteView bytes) noexcept;
[[nodiscard]] BytesResult encode_frame(const Frame& frame);
[[nodiscard]] FrameResult decode_frame(ByteView bytes);

// max_frame_size is the complete GATT characteristic value size, not the ATT
// MTU. For an ATT MTU of 23, pass 20. Start/End are assigned by this function;
// application_flags may contain only AckRequested and Urgent.
[[nodiscard]] FramesResult fragment_message(
    MessageType type,
    std::uint16_t sequence,
    ByteView payload,
    std::size_t max_frame_size,
    std::uint8_t application_flags = 0,
    std::uint8_t version = kProtocolVersion);

[[nodiscard]] bool sequence_is_newer(std::uint16_t candidate,
                                     std::uint16_t reference) noexcept;

class SequenceGenerator {
 public:
  explicit SequenceGenerator(std::uint16_t first = 1) noexcept;
  [[nodiscard]] std::uint16_t next() noexcept;
  void reset(std::uint16_t first = 1) noexcept;

 private:
  std::uint16_t next_ = 1;
};

enum class ReassemblyState : std::uint8_t {
  InProgress,
  Complete,
  DuplicateFragment,
  DuplicateMessage,
  Error,
};

struct ReassembledMessage {
  MessageType type = MessageType::Heartbeat;
  std::uint8_t version = kProtocolVersion;
  std::uint8_t flags = 0;
  std::uint16_t sequence = 0;
  Bytes payload;
};

struct ReassemblyResult {
  ReassemblyState state = ReassemblyState::Error;
  Error error = Error::None;
  std::size_t error_offset = 0;
  bool dropped_incomplete = false;
  ReassembledMessage message;

  [[nodiscard]] bool complete() const noexcept {
    return state == ReassemblyState::Complete;
  }
};

struct ReassemblerConfig {
  std::size_t max_message_size = kDefaultMaxMessageSize;
  TimestampMs fragment_timeout_ms = 1'000;
  bool enforce_monotonic_sequence = true;
};

// BLE preserves notification/write order. Reassembler therefore accepts one
// in-flight logical message per direction and rejects gaps. A newer START may
// supersede an incomplete message so a lost fragment cannot wedge the link.
class Reassembler {
 public:
  explicit Reassembler(ReassemblerConfig config = {});

  [[nodiscard]] ReassemblyResult push(ByteView encoded_frame,
                                      TimestampMs now_ms);
  [[nodiscard]] bool expire(TimestampMs now_ms) noexcept;
  void reset() noexcept;

 private:
  void clear_active() noexcept;

  ReassemblerConfig config_;
  bool active_ = false;
  bool has_last_sequence_ = false;
  std::uint8_t active_version_ = kProtocolVersion;
  MessageType active_type_ = MessageType::Heartbeat;
  std::uint8_t active_application_flags_ = 0;
  std::uint16_t active_sequence_ = 0;
  std::uint16_t active_message_length_ = 0;
  std::size_t expected_offset_ = 0;
  TimestampMs last_fragment_at_ms_ = 0;
  std::uint16_t last_sequence_ = 0;
  Bytes buffer_;
};

class LinkWatchdog {
 public:
  explicit LinkWatchdog(TimestampMs timeout_ms = 3'000) noexcept;

  void set_timeout(TimestampMs timeout_ms) noexcept;
  void note_valid_frame(TimestampMs now_ms) noexcept;
  void reset() noexcept;
  [[nodiscard]] bool armed() const noexcept;
  [[nodiscard]] bool expired(TimestampMs now_ms) const noexcept;
  [[nodiscard]] TimestampMs deadline_ms() const noexcept;

 private:
  TimestampMs timeout_ms_ = 3'000;
  TimestampMs last_rx_ms_ = 0;
  bool armed_ = false;
};

enum class EndpointRole : std::uint8_t {
  Phone = 1,
  Device = 2,
};

enum class ConnectionState : std::uint8_t {
  Starting = 0,
  Ready = 1,
  Degraded = 2,
  Closing = 3,
};

enum Capability : std::uint32_t {
  CapabilityNavigation = 1U << 0U,
  CapabilityRouteGeometry = 1U << 1U,
  CapabilityTraffic = 1U << 2U,
  CapabilityMediaState = 1U << 3U,
  CapabilityTouchCommands = 1U << 4U,
  CapabilityMusicCommands = 1U << 5U,
  CapabilityCommandAck = 1U << 6U,
  CapabilityMapScene = 1U << 7U,
  // Optional. The phone sends AltitudeState (0x15) and may select the altitude
  // page; devices that do not advertise this bit never see either.
  CapabilityAltitude = 1U << 8U,
};

struct ConnectionStatus {
  EndpointRole role = EndpointRole::Phone;
  ConnectionState state = ConnectionState::Starting;
  std::uint8_t minimum_version = kProtocolVersion;
  std::uint8_t maximum_version = kProtocolVersion;
  std::uint32_t capabilities = 0;
  std::uint32_t session_id = 0;
  std::uint16_t max_frame_size = 20;
  std::uint16_t heartbeat_interval_ms = 1'000;

  bool operator==(const ConnectionStatus& rhs) const noexcept;
};

struct Heartbeat {
  std::uint32_t session_id = 0;
  std::uint32_t monotonic_ms = 0;
  std::uint16_t status_flags = 0;

  bool operator==(const Heartbeat& rhs) const noexcept;
};

enum class AckStatus : std::uint8_t {
  Ok = 0,
  Unsupported = 1,
  InvalidState = 2,
  Failed = 3,
  Duplicate = 4,
};

struct Ack {
  std::uint16_t acknowledged_sequence = 0;
  AckStatus status = AckStatus::Ok;
  std::uint16_t command_id = 0;

  bool operator==(const Ack& rhs) const noexcept;
};

enum class NavigationState : std::uint8_t {
  Idle = 0,
  Acquiring = 1,
  Planning = 2,
  Navigating = 3,
  Rerouting = 4,
  Arrived = 5,
};

enum class Maneuver : std::uint8_t {
  Unknown = 0,
  Continue = 1,
  SlightLeft = 2,
  Left = 3,
  SharpLeft = 4,
  UTurnLeft = 5,
  SlightRight = 6,
  Right = 7,
  SharpRight = 8,
  UTurnRight = 9,
  Roundabout = 10,
  Exit = 11,
  Arrive = 12,
};

enum class TrafficLevel : std::uint8_t {
  Unknown = 0,
  FreeFlow = 1,
  Slow = 2,
  Congested = 3,
  Severe = 4,
};

enum class NetworkState : std::uint8_t {
  Offline = 0,
  Connecting = 1,
  Online = 2,
};

enum class DisplayPage : std::uint8_t {
  Navigation = 0,
  Speed = 1,
  Compass = 2,
  Music = 3,
};

enum NavigationFlag : std::uint16_t {
  NavigationHasDestination = 1U << 0U,
  NavigationHasFix = 1U << 1U,
  NavigationGnssStale = 1U << 2U,
  NavigationOffRoute = 1U << 3U,
  NavigationHasNextManeuver = 1U << 4U,
  NavigationRouteRequestInFlight = 1U << 5U,
  NavigationTrafficRequestInFlight = 1U << 6U,
  NavigationHasRouteView = 1U << 7U,
};

constexpr std::uint16_t kKnownNavigationFlags =
    NavigationHasDestination | NavigationHasFix | NavigationGnssStale |
    NavigationOffRoute | NavigationHasNextManeuver |
    NavigationRouteRequestInFlight | NavigationTrafficRequestInFlight |
    NavigationHasRouteView;

struct NavigationSnapshot {
  NavigationState state = NavigationState::Idle;
  NetworkState network = NetworkState::Offline;
  DisplayPage display_page = DisplayPage::Navigation;
  Maneuver maneuver = Maneuver::Unknown;
  TrafficLevel traffic = TrafficLevel::Unknown;
  std::uint16_t flags = 0;
  std::uint32_t route_token = 0;
  std::uint32_t route_generation = 0;
  std::uint32_t maneuver_id = 0;
  std::uint32_t distance_to_maneuver_m = 0;
  std::uint32_t remaining_distance_m = 0;
  std::uint32_t remaining_duration_s = 0;
  std::uint32_t route_progress_m = 0;
  std::uint32_t total_distance_m = 0;
  std::uint16_t speed_deci_kph = 0;
  std::uint16_t speed_limit_kph = 0;
  std::uint16_t heading_cdeg = 0;
  std::uint16_t accuracy_dm = 0;
  std::uint16_t cross_track_dm = 0;
  std::uint8_t roundabout_exit = 0;
  std::string road_name;
  std::string instruction;

  bool operator==(const NavigationSnapshot& rhs) const noexcept;
};

enum class CoordinateSystem : std::uint8_t {
  Wgs84 = 1,
  Gcj02 = 2,
};

struct GeoPointE6 {
  std::int32_t latitude_e6 = 0;
  std::int32_t longitude_e6 = 0;

  bool operator==(const GeoPointE6& rhs) const noexcept;
};

struct RouteGeometry {
  CoordinateSystem coordinate_system = CoordinateSystem::Gcj02;
  std::uint32_t route_token = 0;
  std::uint32_t route_generation = 0;
  std::uint16_t chunk_index = 0;
  std::uint16_t chunk_count = 1;
  std::uint16_t first_point_index = 0;
  std::uint16_t total_point_count = 0;
  GeoPointE6 view_origin;
  std::vector<GeoPointE6> points;

  bool operator==(const RouteGeometry& rhs) const noexcept;
};

enum TrafficDeviationFlag : std::uint16_t {
  TrafficChanged = 1U << 0U,
  OffRoute = 1U << 1U,
  Rerouting = 1U << 2U,
  RouteInvalidated = 1U << 3U,
};

constexpr std::uint16_t kKnownTrafficDeviationFlags =
    TrafficChanged | OffRoute | Rerouting | RouteInvalidated;

struct TrafficSegment {
  std::uint32_t start_offset_m = 0;
  std::uint32_t length_m = 0;
  TrafficLevel level = TrafficLevel::Unknown;

  bool operator==(const TrafficSegment& rhs) const noexcept;
};

struct TrafficDeviation {
  std::uint32_t route_token = 0;
  std::uint32_t route_generation = 0;
  std::uint16_t flags = 0;
  std::uint32_t observed_at_ms = 0;
  std::uint32_t remaining_duration_s = 0;
  std::uint16_t cross_track_dm = 0;
  std::vector<TrafficSegment> segments;

  bool operator==(const TrafficDeviation& rhs) const noexcept;
};

enum MediaFlag : std::uint8_t {
  MediaConnected = 1U << 0U,
  MediaPlaying = 1U << 1U,
  MediaLikeAvailable = 1U << 2U,
  MediaLiked = 1U << 3U,
};

constexpr std::uint8_t kKnownMediaFlags =
    MediaConnected | MediaPlaying | MediaLikeAvailable | MediaLiked;

struct MediaState {
  std::uint8_t flags = 0;
  std::uint32_t track_token = 0;
  std::uint16_t position_s = 0;
  std::uint16_t duration_s = 0;
  std::string source_name;
  std::string track_title;
  std::string artist_name;

  bool operator==(const MediaState& rhs) const noexcept;
};

// A low-frequency, atomically replaceable GTA-style local map window.  Points
// use GCJ-02 so they align with the AMap route already rendered by the device.
// The phone clips and simplifies its offline database before encoding this
// message; the ESP32 never performs a city-wide spatial query.
enum class MapRoadClass : std::uint8_t {
  Motorway = 0,
  Primary = 1,
  Secondary = 2,
  Residential = 3,
  Service = 4,
  Other = 5,
};

enum class MapBuildingClass : std::uint8_t {
  Generic = 0,
  Landmark = 1,
  Parking = 2,
};

struct MapRoadPolyline {
  MapRoadClass road_class = MapRoadClass::Other;
  std::vector<GeoPointE6> points;

  bool operator==(const MapRoadPolyline& rhs) const noexcept;
};

struct MapBuildingFootprint {
  MapBuildingClass building_class = MapBuildingClass::Generic;
  // The closing point is implicit and must not repeat points.front().
  std::vector<GeoPointE6> points;

  bool operator==(const MapBuildingFootprint& rhs) const noexcept;
};

struct MapScene {
  CoordinateSystem coordinate_system = CoordinateSystem::Gcj02;
  std::uint32_t scene_revision = 0;
  GeoPointE6 view_origin;
  std::uint16_t radius_m = 0;
  std::vector<MapRoadPolyline> roads;
  std::vector<MapBuildingFootprint> buildings;

  bool operator==(const MapScene& rhs) const noexcept;
};

enum AltitudeFlag : std::uint8_t {
  AltitudeHasReading = 1U << 0U,
};

constexpr std::uint8_t kKnownAltitudeFlags = AltitudeHasReading;

// Smoothed GNSS altitude plus session totals. The phone owns the smoothing and
// the accumulation so both endpoints show identical numbers; the device only
// renders. Ascent/descent are metres and saturate at 65535 (65 km is far above
// any realistic ride).
struct AltitudeState {
  std::uint8_t flags = 0;
  std::int16_t altitude_m = 0;
  std::uint16_t ascent_m = 0;
  std::uint16_t descent_m = 0;

  bool operator==(const AltitudeState& rhs) const noexcept;
};

constexpr std::int16_t kAltitudeMinM = -1200;
constexpr std::int16_t kAltitudeMaxM = 9000;

// Phone GNSS fix sent while the device is connected but no route is active.
// The weather page uses it to resolve the rider's city from the phone's own
// position instead of the hotspot's carrier IP. Accuracy is decimetres and 0
// means unknown. Sent at most every few minutes, so the device must keep the
// last fix and let it expire on its own.
struct LocationFix {
  CoordinateSystem coordinate_system = CoordinateSystem::Wgs84;
  GeoPointE6 point;
  std::uint16_t accuracy_dm = 0;

  bool operator==(const LocationFix& rhs) const noexcept;
};

enum class TelemetryFlag : std::uint8_t {
  // The point is a usable fix. Without it the coordinates are informational
  // and the weather page must ignore them.
  TelemetryHasFix = 1U << 0U,
  TelemetryHasSpeed = 1U << 1U,
  TelemetryHasHeading = 1U << 2U,
};

constexpr std::uint8_t kKnownTelemetryFlags =
    static_cast<std::uint8_t>(TelemetryFlag::TelemetryHasFix) |
    static_cast<std::uint8_t>(TelemetryFlag::TelemetryHasSpeed) |
    static_cast<std::uint8_t>(TelemetryFlag::TelemetryHasHeading);

// How the phone produced the heading. A GNSS course is absolute only while
// moving; a magnetic heading also points north at standstill but is affected
// by nearby steel and magnets, so the device treats the two differently.
enum class HeadingSource : std::uint8_t {
  None = 0,
  GnssCourse = 1,
  Magnetic = 2,
};

// Continuous phone sensor stream (about 1 Hz) sent while a phone is connected
// and no route is active. The compass page anchors its gyroscope to the phone
// heading and shows the phone speed; the weather page resolves the rider's
// city from the point. A live NavigationSnapshot always takes precedence over
// this frame. Speed is in tenths of a kilometre per hour, heading is in
// centidegrees in [0, 36000), accuracy is decimetres and heading accuracy is
// whole degrees.
struct RiderTelemetry {
  CoordinateSystem coordinate_system = CoordinateSystem::Wgs84;
  GeoPointE6 point;
  std::uint16_t accuracy_dm = 0;
  std::uint16_t speed_deci_kph = 0;
  std::uint16_t heading_cdeg = 0;
  std::uint8_t flags = 0;
  HeadingSource heading_source = HeadingSource::None;
  std::uint8_t heading_accuracy_deg = 0;

  bool operator==(const RiderTelemetry& rhs) const noexcept;
};

constexpr std::uint16_t kTelemetryMaxHeadingCdeg = 36'000;

// ---------------------------------------------------------------------------
// Full-rate phone sensor stream (0x18-0x1E). Every struct opens with a flag
// word; a cleared flag means the phone does not know that field and the device
// must keep whatever it had. All values are fixed point so no endianness or
// floating-point ABI leaks onto the wire. A phone that only sends
// RiderTelemetry stays valid; these frames are additive.
// ---------------------------------------------------------------------------

enum class FixFlag : std::uint16_t {
  FixHasAltitude = 1U << 0U,
  FixHasVerticalAccuracy = 1U << 1U,
  FixHasSpeedAccuracy = 1U << 2U,
  FixHasCourseAccuracy = 1U << 3U,
  FixHasFloor = 1U << 4U,
  FixHasTimestamp = 1U << 5U,
  FixHasTrueHeading = 1U << 6U,
  FixHasMagneticHeading = 1U << 7U,
  FixHasMagneticField = 1U << 8U,
};

constexpr std::uint16_t kKnownFixFlags =
    static_cast<std::uint16_t>(FixFlag::FixHasAltitude) |
    static_cast<std::uint16_t>(FixFlag::FixHasVerticalAccuracy) |
    static_cast<std::uint16_t>(FixFlag::FixHasSpeedAccuracy) |
    static_cast<std::uint16_t>(FixFlag::FixHasCourseAccuracy) |
    static_cast<std::uint16_t>(FixFlag::FixHasFloor) |
    static_cast<std::uint16_t>(FixFlag::FixHasTimestamp) |
    static_cast<std::uint16_t>(FixFlag::FixHasTrueHeading) |
    static_cast<std::uint16_t>(FixFlag::FixHasMagneticHeading) |
    static_cast<std::uint16_t>(FixFlag::FixHasMagneticField);

// How the phone obtained a fix. iOS does not expose GNSS/Wi-Fi/cell directly;
// the phone reports the value it inferred and the raw "simulated" and
// "accessory" facts separately, so the device can decide how much to trust it.
enum class FixSource : std::uint8_t {
  Unknown = 0,
  Gnss = 1,
  Wifi = 2,
  Cell = 3,
  Accessory = 4,
  Simulated = 5,
};

// Location detail that RiderTelemetry leaves out: altitude, the accuracy of
// every measurement, the fix time, the floor, both phone headings and the raw
// magnetometer vector from CLHeading. Altitudes are decimetres, speed is
// centimetres per second (negative = unknown), headings and course are
// centidegrees in [0, 36000) (a course is known exactly when FixHasCourseAccuracy
// is set), heading accuracy is whole degrees, the magnetic vector is tenths of
// a microtesla and the timestamp is Unix seconds (UTC).
struct SensorFix {
  CoordinateSystem coordinate_system = CoordinateSystem::Wgs84;
  GeoPointE6 point;
  std::uint16_t flags = 0;
  std::int32_t altitude_dm = 0;
  std::uint16_t vertical_accuracy_dm = 0;
  std::int16_t speed_cms = 0;
  std::uint16_t speed_accuracy_cms = 0;
  std::uint16_t course_cdeg = 0;
  std::uint16_t course_accuracy_cdeg = 0;
  std::int16_t floor = 0;
  FixSource source = FixSource::Unknown;
  std::uint32_t timestamp_s = 0;
  std::uint16_t true_heading_cdeg = 0;
  std::uint16_t magnetic_heading_cdeg = 0;
  std::uint8_t heading_accuracy_deg = 0;
  std::int16_t magnetic_field_x = 0;
  std::int16_t magnetic_field_y = 0;
  std::int16_t magnetic_field_z = 0;

  bool operator==(const SensorFix& rhs) const noexcept;
};

constexpr std::uint16_t kFixMaxHeadingCdeg = 36'000;

enum class RawMotionFlag : std::uint16_t {
  RawHasAcceleration = 1U << 0U,
  RawHasRotation = 1U << 1U,
  RawHasMagnetometer = 1U << 2U,
};

constexpr std::uint16_t kKnownRawMotionFlags =
    static_cast<std::uint16_t>(RawMotionFlag::RawHasAcceleration) |
    static_cast<std::uint16_t>(RawMotionFlag::RawHasRotation) |
    static_cast<std::uint16_t>(RawMotionFlag::RawHasMagnetometer);

// Unfiltered Core Motion data in the phone's body frame: acceleration in
// milli-g, rotation rate in tenths of a degree per second and the raw
// magnetometer in tenths of a microtesla. x, y, z order.
struct MotionRaw {
  std::uint16_t flags = 0;
  std::array<std::int16_t, 3> acceleration_mg{};
  std::array<std::int16_t, 3> rotation_dps{};
  std::array<std::int16_t, 3> magnetic_ut{};

  bool operator==(const MotionRaw& rhs) const noexcept;
};

enum class FusedMotionFlag : std::uint16_t {
  FusedHasAttitude = 1U << 0U,
  FusedHasQuaternion = 1U << 1U,
  FusedHasRotationRate = 1U << 2U,
  FusedHasGravity = 1U << 3U,
  FusedHasUserAcceleration = 1U << 4U,
};

constexpr std::uint16_t kKnownFusedMotionFlags =
    static_cast<std::uint16_t>(FusedMotionFlag::FusedHasAttitude) |
    static_cast<std::uint16_t>(FusedMotionFlag::FusedHasQuaternion) |
    static_cast<std::uint16_t>(FusedMotionFlag::FusedHasRotationRate) |
    static_cast<std::uint16_t>(FusedMotionFlag::FusedHasGravity) |
    static_cast<std::uint16_t>(FusedMotionFlag::FusedHasUserAcceleration);

// Core Motion's fused CMDeviceMotion: attitude as roll/pitch/yaw in tenths of
// a degree, the matching unit quaternion scaled by 10 000 in w, x, y, z order,
// rotation rate in tenths of a degree per second, gravity and user
// acceleration in milli-g.
struct MotionFused {
  std::uint16_t flags = 0;
  std::array<std::int16_t, 3> euler_dps{};
  std::array<std::int16_t, 4> quaternion{};
  std::array<std::int16_t, 3> rotation_dps{};
  std::array<std::int16_t, 3> gravity_mg{};
  std::array<std::int16_t, 3> user_acceleration_mg{};

  bool operator==(const MotionFused& rhs) const noexcept;
};

enum class BarometerFlag : std::uint16_t {
  BaroHasPressure = 1U << 0U,
  BaroHasRelativeAltitude = 1U << 1U,
  BaroHasAbsoluteAltitude = 1U << 2U,
};

constexpr std::uint16_t kKnownBarometerFlags =
    static_cast<std::uint16_t>(BarometerFlag::BaroHasPressure) |
    static_cast<std::uint16_t>(BarometerFlag::BaroHasRelativeAltitude) |
    static_cast<std::uint16_t>(BarometerFlag::BaroHasAbsoluteAltitude);

// CMAltimeter: pressure in pascals, altitudes in decimetres. The relative
// altitude is measured from the start of the phone's altimeter session; the
// absolute altitude is only present on devices that report it.
struct BarometerState {
  std::uint16_t flags = 0;
  std::uint32_t pressure_pa = 0;
  std::int32_t relative_altitude_dm = 0;
  std::int32_t absolute_altitude_dm = 0;

  bool operator==(const BarometerState& rhs) const noexcept;
};

enum class PedometerFlag : std::uint16_t {
  PedHasSteps = 1U << 0U,
  PedHasDistance = 1U << 1U,
  PedHasFloors = 1U << 2U,
  PedHasCadence = 1U << 3U,
  PedHasPace = 1U << 4U,
};

constexpr std::uint16_t kKnownPedometerFlags =
    static_cast<std::uint16_t>(PedometerFlag::PedHasSteps) |
    static_cast<std::uint16_t>(PedometerFlag::PedHasDistance) |
    static_cast<std::uint16_t>(PedometerFlag::PedHasFloors) |
    static_cast<std::uint16_t>(PedometerFlag::PedHasCadence) |
    static_cast<std::uint16_t>(PedometerFlag::PedHasPace);

// CMPedometer totals for the current session: distance in decimetres,
// cadence in steps per minute and pace in centiseconds per metre (0 = unknown).
struct PedometerState {
  std::uint16_t flags = 0;
  std::uint32_t steps = 0;
  std::uint32_t distance_dm = 0;
  std::uint16_t floors_ascended = 0;
  std::uint16_t floors_descended = 0;
  std::uint16_t cadence_spm = 0;
  std::uint32_t pace_cs_per_m = 0;

  bool operator==(const PedometerState& rhs) const noexcept;
};

enum class ActivityKind : std::uint8_t {
  Unknown = 0,
  Stationary = 1,
  Walking = 2,
  Running = 3,
  Cycling = 4,
  Automotive = 5,
};

enum class ActivityFlag : std::uint16_t {
  ActHasActivity = 1U << 0U,
  ActFallDetected = 1U << 1U,
  ActCrashDetected = 1U << 2U,
  ActFallDetectionAvailable = 1U << 3U,
  ActCrashDetectionAvailable = 1U << 4U,
};

constexpr std::uint16_t kKnownActivityFlags =
    static_cast<std::uint16_t>(ActivityFlag::ActHasActivity) |
    static_cast<std::uint16_t>(ActivityFlag::ActFallDetected) |
    static_cast<std::uint16_t>(ActivityFlag::ActCrashDetected) |
    static_cast<std::uint16_t>(ActivityFlag::ActFallDetectionAvailable) |
    static_cast<std::uint16_t>(ActivityFlag::ActCrashDetectionAvailable);

// CMMotionActivity classification with its confidence, plus impact events.
// The phone detects falls and crashes itself from the accelerometer (iOS does
// not expose the system fall/crash detectors to third-party apps), so the
// availability bits say whether this phone is running that detector at all.
struct ActivityState {
  std::uint16_t flags = 0;
  ActivityKind activity = ActivityKind::Unknown;
  std::uint8_t confidence_pct = 0;
  std::uint32_t event_time_s = 0;

  bool operator==(const ActivityState& rhs) const noexcept;
};

enum class EnvironmentFlag : std::uint16_t {
  EnvHasSun = 1U << 0U,
  EnvHasMoon = 1U << 1U,
  EnvHasRssi = 1U << 2U,
  EnvHasLinkQuality = 1U << 3U,
};

constexpr std::uint16_t kKnownEnvironmentFlags =
    static_cast<std::uint16_t>(EnvironmentFlag::EnvHasSun) |
    static_cast<std::uint16_t>(EnvironmentFlag::EnvHasMoon) |
    static_cast<std::uint16_t>(EnvironmentFlag::EnvHasRssi) |
    static_cast<std::uint16_t>(EnvironmentFlag::EnvHasLinkQuality);

// Slow-changing context: sunrise/sunset (Unix seconds, computed on the phone
// for reference_point on day_number = days since 1970-01-01 UTC), moon phase
// on a 0-255 wheel (0 new, 127 full) with illuminated percentage, and the
// BLE link as seen from the phone: RSSI in dBm and a 0-100 quality score.
struct EnvironmentState {
  std::uint16_t flags = 0;
  GeoPointE6 reference_point;
  std::uint32_t day_number = 0;
  std::uint32_t sunrise_s = 0;
  std::uint32_t sunset_s = 0;
  std::uint8_t moon_phase = 0;
  std::uint8_t moon_illumination_pct = 0;
  std::int16_t rssi_dbm = 0;
  std::uint8_t link_quality_pct = 0;

  bool operator==(const EnvironmentState& rhs) const noexcept;
};

enum class DeviceCommandKind : std::uint8_t {
  PageSelected = 0,
  Tap = 1,
  LongPress = 2,
  SwipeLeft = 3,
  SwipeRight = 4,
  SwipeUp = 5,
  SwipeDown = 6,
  MusicPrevious = 16,
  MusicTogglePlayback = 17,
  MusicNext = 18,
  MusicLike = 19,
};

constexpr std::uint16_t kUnknownTouchCoordinate = 0xFFFFU;

struct DeviceCommand {
  DeviceCommandKind kind = DeviceCommandKind::PageSelected;
  std::uint16_t command_id = 0;
  DisplayPage page = DisplayPage::Navigation;
  std::uint16_t x = kUnknownTouchCoordinate;
  std::uint16_t y = kUnknownTouchCoordinate;
  std::uint32_t event_time_ms = 0;

  bool operator==(const DeviceCommand& rhs) const noexcept;
};

using Message = std::variant<ConnectionStatus,
                             Heartbeat,
                             Ack,
                             NavigationSnapshot,
                             RouteGeometry,
                             TrafficDeviation,
                             MediaState,
                             MapScene,
                             AltitudeState,
                             LocationFix,
                             RiderTelemetry,
                             SensorFix,
                             MotionRaw,
                             MotionFused,
                             BarometerState,
                             PedometerState,
                             ActivityState,
                             EnvironmentState,
                             DeviceCommand>;

using MessageResult = Result<Message>;

[[nodiscard]] MessageType message_type(const Message& message) noexcept;
[[nodiscard]] BytesResult encode_message(const Message& message);
[[nodiscard]] MessageResult decode_message(MessageType type,
                                           ByteView payload);

// Stable non-cryptographic association token for the existing string
// RouteBundle::route_id. Both endpoints hash the exact UTF-8 bytes.
[[nodiscard]] std::uint32_t route_token(std::string_view route_id) noexcept;

}  // namespace moto::ble
