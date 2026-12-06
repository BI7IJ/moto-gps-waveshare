#import "MotoSensorProtocolBridge.h"

#include <algorithm>
#include <cmath>

#include "moto/ble_protocol/ble_protocol.hpp"

namespace {

NSString *const kMotoSensorErrorDomain = @"org.example.peripheraldataflow.ble-protocol";

NSError *ProtocolError(moto::ble::Error error, std::size_t offset = 0) {
  NSString *message = [NSString stringWithFormat:@"BLE v1: %s (offset %zu)",
                                                moto::ble::to_string(error),
                                                offset];
  return [NSError errorWithDomain:kMotoSensorErrorDomain
                             code:static_cast<NSInteger>(error)
                         userInfo:@{NSLocalizedDescriptionKey : message}];
}

struct CodecStorage {
  explicit CodecStorage(std::size_t frame_size)
      : maximum_frame_size(std::clamp<std::size_t>(
            frame_size, moto::ble::kFrameOverhead + 1,
            moto::ble::kMaxBleAttributeValueSize)),
        reassembler(moto::ble::ReassemblerConfig{}) {}

  std::size_t maximum_frame_size;
  moto::ble::SequenceGenerator sequence;
  moto::ble::Reassembler reassembler;
};

NSArray<NSData *> *EncodeMessage(CodecStorage *storage,
                                 const moto::ble::Message &message,
                                 std::uint8_t flags,
                                 NSError **error) {
  auto payload = moto::ble::encode_message(message);
  if (!payload.ok()) {
    if (error != nullptr) *error = ProtocolError(payload.error, payload.offset);
    return nil;
  }
  const auto sequence = storage->sequence.next();
  auto frames = moto::ble::fragment_message(
      moto::ble::message_type(message), sequence,
      moto::ble::ByteView(payload.value), storage->maximum_frame_size, flags);
  if (!frames.ok()) {
    if (error != nullptr) *error = ProtocolError(frames.error, frames.offset);
    return nil;
  }

  NSMutableArray<NSData *> *result =
      [NSMutableArray arrayWithCapacity:frames.value.size()];
  for (const auto &frame : frames.value) {
    [result addObject:[NSData dataWithBytes:frame.data() length:frame.size()]];
  }
  return result;
}

moto::ble::ConnectionStatus PhoneConnectionStatus(
    CodecStorage *storage,
    moto::ble::ConnectionState state,
    std::uint32_t session_id) {
  moto::ble::ConnectionStatus status;
  status.role = moto::ble::EndpointRole::Phone;
  status.state = state;
  // The sensor app sends no navigation, map or media data. It only needs the
  // altitude page and the page-select commands the round screen emits.
  status.capabilities = moto::ble::CapabilityAltitude |
                        moto::ble::CapabilityTouchCommands |
                        moto::ble::CapabilityCommandAck;
  status.session_id = session_id;
  status.max_frame_size =
      static_cast<std::uint16_t>(storage->maximum_frame_size);
  status.heartbeat_interval_ms = 1'000;
  return status;
}

moto::ble::AltitudeState AltitudeFromInput(MotoSensorAltitudeInput *input) {
  moto::ble::AltitudeState state;
  if (input.hasReading) {
    state.flags |= moto::ble::AltitudeHasReading;
  }
  state.altitude_m = input.altitudeM;
  state.ascent_m = input.ascentM;
  state.descent_m = input.descentM;
  return state;
}

moto::ble::RiderTelemetry TelemetryFromInput(MotoSensorTelemetryInput *input) {
  moto::ble::RiderTelemetry telemetry;
  telemetry.coordinate_system = moto::ble::CoordinateSystem::Wgs84;
  telemetry.point.latitude_e6 = input.latitudeE6;
  telemetry.point.longitude_e6 = input.longitudeE6;
  telemetry.accuracy_dm = input.accuracyDm;
  if (input.hasFix) {
    telemetry.flags |= static_cast<std::uint8_t>(
        moto::ble::TelemetryFlag::TelemetryHasFix);
  }
  if (input.speedDeciKPH >= 0) {
    telemetry.flags |= static_cast<std::uint8_t>(
        moto::ble::TelemetryFlag::TelemetryHasSpeed);
    telemetry.speed_deci_kph = static_cast<std::uint16_t>(
        std::min<std::int32_t>(input.speedDeciKPH, 6'553));
  }
  if (input.headingCentiDegrees >= 0) {
    telemetry.flags |= static_cast<std::uint8_t>(
        moto::ble::TelemetryFlag::TelemetryHasHeading);
    telemetry.heading_cdeg = static_cast<std::uint16_t>(
        std::min<std::int32_t>(input.headingCentiDegrees,
                               static_cast<std::int32_t>(
                                   moto::ble::kTelemetryMaxHeadingCdeg - 1)));
    switch (input.headingSource) {
      case 2:
        telemetry.heading_source = moto::ble::HeadingSource::Magnetic;
        break;
      default:
        telemetry.heading_source = moto::ble::HeadingSource::GnssCourse;
        break;
    }
    telemetry.heading_accuracy_deg = input.headingAccuracyDeg;
  }
  return telemetry;
}
template <typename T>
std::uint16_t ClampU16(T value) {
  return static_cast<std::uint16_t>(std::clamp<T>(value, 0, 65'535));
}

moto::ble::SensorFix SensorFixFromInput(MotoSensorFixInput *input) {
  using moto::ble::FixFlag;
  moto::ble::SensorFix value;
  value.coordinate_system = moto::ble::CoordinateSystem::Wgs84;
  value.point.latitude_e6 = input.latitudeE6;
  value.point.longitude_e6 = input.longitudeE6;
  std::uint16_t flags = 0;
  auto set = [&flags](FixFlag flag, BOOL on) {
    if (on) flags |= static_cast<std::uint16_t>(flag);
  };
  set(FixFlag::FixHasAltitude, input.hasAltitude);
  value.altitude_dm = input.altitudeDm;
  set(FixFlag::FixHasVerticalAccuracy, input.hasVerticalAccuracy);
  value.vertical_accuracy_dm = input.verticalAccuracyDm;
  // A negative speed means "unknown" on the wire; speed never goes negative.
  value.speed_cms = input.hasSpeed ? input.speedCms : -1;
  set(FixFlag::FixHasSpeedAccuracy, input.hasSpeedAccuracy);
  value.speed_accuracy_cms = input.speedAccuracyCms;
  value.course_cdeg = input.courseCdeg;
  set(FixFlag::FixHasCourseAccuracy, input.hasCourseAccuracy);
  value.course_accuracy_cdeg = ClampU16(static_cast<std::int32_t>(
      std::lround(static_cast<double>(input.courseAccuracyDdeg) * 10.0)));
  set(FixFlag::FixHasFloor, input.hasFloor);
  value.floor = input.floor;
  value.source = static_cast<moto::ble::FixSource>(input.source);
  set(FixFlag::FixHasTimestamp, input.hasTimestamp);
  value.timestamp_s = input.timestampS;
  value.true_heading_cdeg = input.hasTrueHeading ? input.trueHeadingCdeg : 0;
  value.magnetic_heading_cdeg =
      input.hasMagneticHeading ? input.magneticHeadingCdeg : 0;
  set(FixFlag::FixHasTrueHeading, input.hasTrueHeading);
  set(FixFlag::FixHasMagneticHeading, input.hasMagneticHeading);
  value.heading_accuracy_deg = static_cast<std::uint8_t>(
      std::clamp<int>(input.headingAccuracyDeg, 0, 255));
  value.magnetic_field_x = input.magneticFieldX;
  value.magnetic_field_y = input.magneticFieldY;
  value.magnetic_field_z = input.magneticFieldZ;
  set(FixFlag::FixHasMagneticField, input.hasMagneticField);
  // A course is known exactly when its accuracy is; the phone leaves an
  // unknown course at 0 with FixHasCourseAccuracy cleared.
  value.flags = flags;
  return value;
}

moto::ble::MotionRaw MotionRawFromInput(MotoSensorMotionRawInput *input) {
  using moto::ble::RawMotionFlag;
  moto::ble::MotionRaw value;
  value.acceleration_mg = {input.accelerationX, input.accelerationY,
                           input.accelerationZ};
  value.rotation_dps = {input.rotationX, input.rotationY, input.rotationZ};
  value.magnetic_ut = {input.magneticX, input.magneticY, input.magneticZ};
  if (input.hasAcceleration) {
    value.flags |= static_cast<std::uint16_t>(RawMotionFlag::RawHasAcceleration);
  }
  if (input.hasRotation) {
    value.flags |= static_cast<std::uint16_t>(RawMotionFlag::RawHasRotation);
  }
  if (input.hasMagnetometer) {
    value.flags |= static_cast<std::uint16_t>(RawMotionFlag::RawHasMagnetometer);
  }
  return value;
}

moto::ble::MotionFused MotionFusedFromInput(MotoSensorMotionFusedInput *input) {
  using moto::ble::FusedMotionFlag;
  moto::ble::MotionFused value;
  value.euler_dps = {input.rollDdeg, input.pitchDdeg, input.yawDdeg};
  value.quaternion = {input.quaternionW, input.quaternionX, input.quaternionY,
                      input.quaternionZ};
  value.rotation_dps = {input.rotationX, input.rotationY, input.rotationZ};
  value.gravity_mg = {input.gravityX, input.gravityY, input.gravityZ};
  value.user_acceleration_mg = {input.userAccelerationX, input.userAccelerationY,
                                input.userAccelerationZ};
  if (input.hasAttitude) {
    value.flags |= static_cast<std::uint16_t>(FusedMotionFlag::FusedHasAttitude);
  }
  if (input.hasQuaternion) {
    value.flags |= static_cast<std::uint16_t>(FusedMotionFlag::FusedHasQuaternion);
  }
  if (input.hasRotationRate) {
    value.flags |= static_cast<std::uint16_t>(FusedMotionFlag::FusedHasRotationRate);
  }
  if (input.hasGravity) {
    value.flags |= static_cast<std::uint16_t>(FusedMotionFlag::FusedHasGravity);
  }
  if (input.hasUserAcceleration) {
    value.flags |= static_cast<std::uint16_t>(FusedMotionFlag::FusedHasUserAcceleration);
  }
  return value;
}

moto::ble::BarometerState BarometerFromInput(MotoSensorBarometerInput *input) {
  using moto::ble::BarometerFlag;
  moto::ble::BarometerState value;
  value.pressure_pa = input.pressurePa;
  value.relative_altitude_dm = input.relativeAltitudeDm;
  value.absolute_altitude_dm = input.absoluteAltitudeDm;
  if (input.hasPressure) {
    value.flags |= static_cast<std::uint16_t>(BarometerFlag::BaroHasPressure);
  }
  if (input.hasRelativeAltitude) {
    value.flags |= static_cast<std::uint16_t>(BarometerFlag::BaroHasRelativeAltitude);
  }
  if (input.hasAbsoluteAltitude) {
    value.flags |= static_cast<std::uint16_t>(BarometerFlag::BaroHasAbsoluteAltitude);
  }
  return value;
}

moto::ble::PedometerState PedometerFromInput(MotoSensorPedometerInput *input) {
  using moto::ble::PedometerFlag;
  moto::ble::PedometerState value;
  value.steps = input.steps;
  value.distance_dm = input.distanceDm;
  value.floors_ascended = input.floorsAscended;
  value.floors_descended = input.floorsDescended;
  value.cadence_spm = input.cadenceSpm;
  value.pace_cs_per_m = input.paceCsPerM;
  if (input.hasSteps) value.flags |= static_cast<std::uint16_t>(PedometerFlag::PedHasSteps);
  if (input.hasDistance) value.flags |= static_cast<std::uint16_t>(PedometerFlag::PedHasDistance);
  if (input.hasFloors) value.flags |= static_cast<std::uint16_t>(PedometerFlag::PedHasFloors);
  if (input.hasCadence) value.flags |= static_cast<std::uint16_t>(PedometerFlag::PedHasCadence);
  if (input.hasPace) value.flags |= static_cast<std::uint16_t>(PedometerFlag::PedHasPace);
  return value;
}

moto::ble::ActivityState ActivityFromInput(MotoSensorActivityInput *input) {
  using moto::ble::ActivityFlag;
  moto::ble::ActivityState value;
  value.activity = static_cast<moto::ble::ActivityKind>(input.activity);
  value.confidence_pct = static_cast<std::uint8_t>(
      std::clamp<int>(input.confidencePct, 0, 100));
  value.event_time_s = input.eventTimeS;
  if (input.hasActivity) {
    value.flags |= static_cast<std::uint16_t>(ActivityFlag::ActHasActivity);
  }
  if (input.fallDetected) {
    value.flags |= static_cast<std::uint16_t>(ActivityFlag::ActFallDetected);
  }
  if (input.crashDetected) {
    value.flags |= static_cast<std::uint16_t>(ActivityFlag::ActCrashDetected);
  }
  if (input.fallDetectionAvailable) {
    value.flags |= static_cast<std::uint16_t>(ActivityFlag::ActFallDetectionAvailable);
  }
  if (input.crashDetectionAvailable) {
    value.flags |= static_cast<std::uint16_t>(ActivityFlag::ActCrashDetectionAvailable);
  }
  return value;
}

moto::ble::EnvironmentState EnvironmentFromInput(MotoSensorEnvironmentInput *input) {
  using moto::ble::EnvironmentFlag;
  moto::ble::EnvironmentState value;
  value.reference_point.latitude_e6 = input.referenceLatitudeE6;
  value.reference_point.longitude_e6 = input.referenceLongitudeE6;
  value.day_number = input.dayNumber;
  value.sunrise_s = input.sunriseS;
  value.sunset_s = input.sunsetS;
  value.moon_phase = input.moonPhase;
  value.moon_illumination_pct = static_cast<std::uint8_t>(
      std::clamp<int>(input.moonIlluminationPct, 0, 100));
  value.rssi_dbm = input.rssiDbm;
  value.link_quality_pct = static_cast<std::uint8_t>(
      std::clamp<int>(input.linkQualityPct, 0, 100));
  if (input.hasSun) value.flags |= static_cast<std::uint16_t>(EnvironmentFlag::EnvHasSun);
  if (input.hasMoon) value.flags |= static_cast<std::uint16_t>(EnvironmentFlag::EnvHasMoon);
  if (input.hasRssi) value.flags |= static_cast<std::uint16_t>(EnvironmentFlag::EnvHasRssi);
  if (input.hasLinkQuality) {
    value.flags |= static_cast<std::uint16_t>(EnvironmentFlag::EnvHasLinkQuality);
  }
  return value;
}

}  // namespace

@implementation MotoSensorAltitudeInput
@end

@implementation MotoSensorTelemetryInput
- (instancetype)init {
  if ((self = [super init])) {
    _speedDeciKPH = -1;
    _headingCentiDegrees = -1;
  }
  return self;
}
@end

@implementation MotoSensorFixInput
@end

@implementation MotoSensorMotionRawInput
@end

@implementation MotoSensorMotionFusedInput
@end

@implementation MotoSensorBarometerInput
@end

@implementation MotoSensorPedometerInput
@end

@implementation MotoSensorActivityInput
@end

@implementation MotoSensorEnvironmentInput
@end

@interface MotoSensorDeviceCommand ()
@property(nonatomic, readwrite) uint16_t sequence;
@property(nonatomic, readwrite) BOOL ackRequested;
@property(nonatomic, readwrite) uint8_t kind;
@property(nonatomic, readwrite) uint16_t commandID;
@property(nonatomic, readwrite) uint8_t page;
@end

@implementation MotoSensorDeviceCommand
@end

@interface MotoSensorConnectionStatus ()
@property(nonatomic, readwrite) uint8_t role;
@property(nonatomic, readwrite) uint8_t state;
@property(nonatomic, readwrite) uint8_t minimumVersion;
@property(nonatomic, readwrite) uint8_t maximumVersion;
@property(nonatomic, readwrite) uint32_t capabilities;
@property(nonatomic, readwrite) uint32_t sessionID;
@property(nonatomic, readwrite) uint16_t maximumFrameSize;
@property(nonatomic, readwrite) uint16_t heartbeatIntervalMs;
@end

@implementation MotoSensorConnectionStatus
@end

@interface MotoSensorHeartbeat ()
@property(nonatomic, readwrite) uint32_t sessionID;
@end

@implementation MotoSensorHeartbeat
@end

@interface MotoSensorAcknowledgement ()
@property(nonatomic, readwrite) uint16_t acknowledgedSequence;
@property(nonatomic, readwrite) uint8_t status;
@end

@implementation MotoSensorAcknowledgement
@end

@interface MotoSensorInboundMessage ()
@property(nonatomic, readwrite) uint16_t sequence;
@property(nonatomic, readwrite) BOOL ackRequested;
@property(nonatomic, readwrite) BOOL complete;
@property(nonatomic, readwrite) BOOL duplicate;
@property(nonatomic, readwrite, nullable) MotoSensorConnectionStatus *connectionStatus;
@property(nonatomic, readwrite, nullable) MotoSensorHeartbeat *heartbeat;
@property(nonatomic, readwrite, nullable) MotoSensorAcknowledgement *acknowledgement;
@property(nonatomic, readwrite, nullable) MotoSensorDeviceCommand *deviceCommand;
@end

@implementation MotoSensorInboundMessage
@end

@implementation MotoSensorProtocolCodec {
  void *_storage;
}

+ (NSString *)serviceUUIDString {
  return [NSString stringWithUTF8String:moto::ble::kServiceUuid];
}

+ (NSString *)phoneToDeviceUUIDString {
  return [NSString stringWithUTF8String:moto::ble::kPhoneToDeviceUuid];
}

+ (NSString *)deviceToPhoneUUIDString {
  return [NSString stringWithUTF8String:moto::ble::kDeviceToPhoneUuid];
}

- (instancetype)initWithMaximumFrameSize:(NSUInteger)maximumFrameSize {
  self = [super init];
  if (self) {
    _storage = new CodecStorage(maximumFrameSize);
  }
  return self;
}

- (void)setMaximumFrameSize:(NSUInteger)maximumFrameSize {
  auto *storage = static_cast<CodecStorage *>(_storage);
  storage->maximum_frame_size = std::clamp<std::size_t>(
      maximumFrameSize, moto::ble::kFrameOverhead + 1,
      moto::ble::kMaxBleAttributeValueSize);
}

- (void)resetInboundState {
  auto *storage = static_cast<CodecStorage *>(_storage);
  storage->reassembler.reset();
}

- (void)dealloc {
  delete static_cast<CodecStorage *>(_storage);
}

- (NSArray<NSData *> *)encodePhoneStartingWithSessionID:(uint32_t)sessionID
                                                  error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  const auto status = PhoneConnectionStatus(
      storage, moto::ble::ConnectionState::Starting, sessionID);
  return EncodeMessage(storage, moto::ble::Message{status}, 0, error);
}

- (NSArray<NSData *> *)encodePhoneReadyWithSessionID:(uint32_t)sessionID
                                               error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  const auto status = PhoneConnectionStatus(
      storage, moto::ble::ConnectionState::Ready, sessionID);
  return EncodeMessage(storage, moto::ble::Message{status}, 0, error);
}

- (NSArray<NSData *> *)encodeHeartbeatWithSessionID:(uint32_t)sessionID
                                      monotonicMs:(uint32_t)monotonicMs
                                            error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  moto::ble::Heartbeat heartbeat;
  heartbeat.session_id = sessionID;
  heartbeat.monotonic_ms = monotonicMs;
  heartbeat.status_flags = 0;
  return EncodeMessage(storage, moto::ble::Message{heartbeat}, 0, error);
}

- (NSArray<NSData *> *)encodeAckForSequence:(uint16_t)sequence
                                     status:(uint8_t)status
                                 commandID:(uint16_t)commandID
                                     error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  moto::ble::Ack ack;
  ack.acknowledged_sequence = sequence;
  ack.status = static_cast<moto::ble::AckStatus>(status);
  ack.command_id = commandID;
  return EncodeMessage(storage, moto::ble::Message{ack}, 0, error);
}

- (NSArray<NSData *> *)encodeAltitudeState:(MotoSensorAltitudeInput *)input
                                     error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  return EncodeMessage(storage,
                       moto::ble::Message{AltitudeFromInput(input)},
                       0, error);
}

- (NSArray<NSData *> *)encodeTelemetry:(MotoSensorTelemetryInput *)input
                                 error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  return EncodeMessage(storage,
                       moto::ble::Message{TelemetryFromInput(input)},
                       0, error);
}

- (NSArray<NSData *> *)encodeSensorFix:(MotoSensorFixInput *)input
                                 error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  return EncodeMessage(storage,
                       moto::ble::Message{SensorFixFromInput(input)},
                       0, error);
}

- (NSArray<NSData *> *)encodeMotionRaw:(MotoSensorMotionRawInput *)input
                                 error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  return EncodeMessage(storage,
                       moto::ble::Message{MotionRawFromInput(input)},
                       0, error);
}

- (NSArray<NSData *> *)encodeMotionFused:(MotoSensorMotionFusedInput *)input
                                   error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  return EncodeMessage(storage,
                       moto::ble::Message{MotionFusedFromInput(input)},
                       0, error);
}

- (NSArray<NSData *> *)encodeBarometer:(MotoSensorBarometerInput *)input
                                 error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  return EncodeMessage(storage,
                       moto::ble::Message{BarometerFromInput(input)},
                       0, error);
}

- (NSArray<NSData *> *)encodePedometer:(MotoSensorPedometerInput *)input
                                 error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  return EncodeMessage(storage,
                       moto::ble::Message{PedometerFromInput(input)},
                       0, error);
}

- (NSArray<NSData *> *)encodeActivity:(MotoSensorActivityInput *)input
                                error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  return EncodeMessage(storage,
                       moto::ble::Message{ActivityFromInput(input)},
                       0, error);
}

- (NSArray<NSData *> *)encodeEnvironment:(MotoSensorEnvironmentInput *)input
                                   error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  return EncodeMessage(storage,
                       moto::ble::Message{EnvironmentFromInput(input)},
                       0, error);
}

- (MotoSensorInboundMessage *)pushDeviceFrame:(NSData *)frame
                                receivedAtMs:(uint64_t)receivedAtMs
                                       error:(NSError **)error {
  auto *storage = static_cast<CodecStorage *>(_storage);
  auto result = storage->reassembler.push(
      moto::ble::ByteView(static_cast<const std::uint8_t *>(frame.bytes), frame.length),
      receivedAtMs);
  if (!result.complete()) {
    if (result.state == moto::ble::ReassemblyState::InProgress ||
        result.state == moto::ble::ReassemblyState::DuplicateFragment ||
        result.state == moto::ble::ReassemblyState::DuplicateMessage) {
      MotoSensorInboundMessage *value = [[MotoSensorInboundMessage alloc] init];
      value.sequence = result.message.sequence;
      value.ackRequested =
          (result.message.flags & moto::ble::AckRequested) != 0U;
      value.complete = NO;
      value.duplicate =
          result.state == moto::ble::ReassemblyState::DuplicateMessage;
      return value;
    }
    if (error != nullptr) *error = ProtocolError(result.error, result.error_offset);
    return nil;
  }

  auto decoded = moto::ble::decode_message(
      result.message.type, moto::ble::ByteView(result.message.payload));
  if (!decoded.ok()) {
    if (error != nullptr) *error = ProtocolError(decoded.error, decoded.offset);
    return nil;
  }
  MotoSensorInboundMessage *inbound = [[MotoSensorInboundMessage alloc] init];
  inbound.sequence = result.message.sequence;
  inbound.ackRequested =
      (result.message.flags & moto::ble::AckRequested) != 0U;
  inbound.complete = YES;
  inbound.duplicate = NO;

  if (const auto *status =
          std::get_if<moto::ble::ConnectionStatus>(&decoded.value)) {
    MotoSensorConnectionStatus *value = [[MotoSensorConnectionStatus alloc] init];
    value.role = static_cast<uint8_t>(status->role);
    value.state = static_cast<uint8_t>(status->state);
    value.minimumVersion = status->minimum_version;
    value.maximumVersion = status->maximum_version;
    value.capabilities = status->capabilities;
    value.sessionID = status->session_id;
    value.maximumFrameSize = status->max_frame_size;
    value.heartbeatIntervalMs = status->heartbeat_interval_ms;
    inbound.connectionStatus = value;
    return inbound;
  }

  if (const auto *heartbeat =
          std::get_if<moto::ble::Heartbeat>(&decoded.value)) {
    MotoSensorHeartbeat *value = [[MotoSensorHeartbeat alloc] init];
    value.sessionID = heartbeat->session_id;
    inbound.heartbeat = value;
    return inbound;
  }

  if (const auto *ack = std::get_if<moto::ble::Ack>(&decoded.value)) {
    MotoSensorAcknowledgement *value = [[MotoSensorAcknowledgement alloc] init];
    value.acknowledgedSequence = ack->acknowledged_sequence;
    value.status = static_cast<uint8_t>(ack->status);
    inbound.acknowledgement = value;
    return inbound;
  }

  const auto *command = std::get_if<moto::ble::DeviceCommand>(&decoded.value);
  if (command == nullptr) return inbound;

  MotoSensorDeviceCommand *value = [[MotoSensorDeviceCommand alloc] init];
  value.sequence = result.message.sequence;
  value.ackRequested = inbound.ackRequested;
  value.kind = static_cast<uint8_t>(command->kind);
  value.commandID = command->command_id;
  value.page = static_cast<uint8_t>(command->page);
  inbound.deviceCommand = value;
  return inbound;
}

@end
