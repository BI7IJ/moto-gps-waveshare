#ifndef MOTO_SENSOR_PROTOCOL_BRIDGE_H
#define MOTO_SENSOR_PROTOCOL_BRIDGE_H

#import <Foundation/Foundation.h>

NS_ASSUME_NONNULL_BEGIN

/// Altitude page input. The tracker in Swift already smooths and throttles to
/// 1 Hz; this only carries the three displayed numbers.
@interface MotoSensorAltitudeInput : NSObject
@property(nonatomic) BOOL hasReading;
@property(nonatomic) int16_t altitudeM;
@property(nonatomic) uint16_t ascentM;
@property(nonatomic) uint16_t descentM;
@end

/// One idle sensor frame (RiderTelemetry, 0x17). Coordinates are WGS-84 in
/// 1e-6 degrees. Flags are derived from which values are present: a negative
/// speed or heading means "unknown" and clears the matching wire flag.
@interface MotoSensorTelemetryInput : NSObject
@property(nonatomic) BOOL hasFix;
@property(nonatomic) int32_t latitudeE6;
@property(nonatomic) int32_t longitudeE6;
@property(nonatomic) uint16_t accuracyDm;
@property(nonatomic) int32_t speedDeciKPH;
@property(nonatomic) int32_t headingCentiDegrees;
/// 1 = GNSS course over ground, 2 = phone compass (magnetometer).
@property(nonatomic) uint8_t headingSource;
@property(nonatomic) uint8_t headingAccuracyDeg;
@end

/// Location detail (SensorFix, 0x18). Every "has" property maps to one wire
/// flag; the matching value is sent as-is (0 when absent). Units: altitude and
/// vertical accuracy in decimetres, speed and its accuracy in centimetres per
/// second, course and both headings in centidegrees, course accuracy in
/// tenths of a degree, heading accuracy in whole degrees, magnetic field in
/// tenths of a microtesla, timestamp in Unix seconds.
@interface MotoSensorFixInput : NSObject
@property(nonatomic) int32_t latitudeE6;
@property(nonatomic) int32_t longitudeE6;
@property(nonatomic) BOOL hasAltitude;
@property(nonatomic) int32_t altitudeDm;
@property(nonatomic) BOOL hasVerticalAccuracy;
@property(nonatomic) uint16_t verticalAccuracyDm;
@property(nonatomic) BOOL hasSpeed;
@property(nonatomic) int16_t speedCms;
@property(nonatomic) BOOL hasSpeedAccuracy;
@property(nonatomic) uint16_t speedAccuracyCms;
@property(nonatomic) BOOL hasCourse;
@property(nonatomic) uint16_t courseCdeg;
@property(nonatomic) BOOL hasCourseAccuracy;
@property(nonatomic) uint16_t courseAccuracyDdeg;
@property(nonatomic) BOOL hasFloor;
@property(nonatomic) int16_t floor;
/// 0 unknown, 1 GNSS, 2 Wi-Fi, 3 cell, 4 accessory, 5 simulated.
@property(nonatomic) uint8_t source;
@property(nonatomic) BOOL hasTimestamp;
@property(nonatomic) uint32_t timestampS;
@property(nonatomic) BOOL hasTrueHeading;
@property(nonatomic) uint16_t trueHeadingCdeg;
@property(nonatomic) BOOL hasMagneticHeading;
@property(nonatomic) uint16_t magneticHeadingCdeg;
@property(nonatomic) uint8_t headingAccuracyDeg;
@property(nonatomic) BOOL hasMagneticField;
@property(nonatomic) int16_t magneticFieldX;
@property(nonatomic) int16_t magneticFieldY;
@property(nonatomic) int16_t magneticFieldZ;
@end

/// Unfiltered motion (MotionRaw, 0x19): acceleration in milli-g, rotation
/// rate in tenths of a degree per second, magnetometer in tenths of a
/// microtesla, all in the phone body frame.
@interface MotoSensorMotionRawInput : NSObject
@property(nonatomic) BOOL hasAcceleration;
@property(nonatomic) int16_t accelerationX;
@property(nonatomic) int16_t accelerationY;
@property(nonatomic) int16_t accelerationZ;
@property(nonatomic) BOOL hasRotation;
@property(nonatomic) int16_t rotationX;
@property(nonatomic) int16_t rotationY;
@property(nonatomic) int16_t rotationZ;
@property(nonatomic) BOOL hasMagnetometer;
@property(nonatomic) int16_t magneticX;
@property(nonatomic) int16_t magneticY;
@property(nonatomic) int16_t magneticZ;
@end

/// Fused device motion (MotionFused, 0x1A): roll/pitch/yaw in tenths of a
/// degree, the unit quaternion scaled by 10 000, rotation rate in tenths of a
/// degree per second, gravity and user acceleration in milli-g.
@interface MotoSensorMotionFusedInput : NSObject
@property(nonatomic) BOOL hasAttitude;
@property(nonatomic) int16_t rollDdeg;
@property(nonatomic) int16_t pitchDdeg;
@property(nonatomic) int16_t yawDdeg;
@property(nonatomic) BOOL hasQuaternion;
@property(nonatomic) int16_t quaternionW;
@property(nonatomic) int16_t quaternionX;
@property(nonatomic) int16_t quaternionY;
@property(nonatomic) int16_t quaternionZ;
@property(nonatomic) BOOL hasRotationRate;
@property(nonatomic) int16_t rotationX;
@property(nonatomic) int16_t rotationY;
@property(nonatomic) int16_t rotationZ;
@property(nonatomic) BOOL hasGravity;
@property(nonatomic) int16_t gravityX;
@property(nonatomic) int16_t gravityY;
@property(nonatomic) int16_t gravityZ;
@property(nonatomic) BOOL hasUserAcceleration;
@property(nonatomic) int16_t userAccelerationX;
@property(nonatomic) int16_t userAccelerationY;
@property(nonatomic) int16_t userAccelerationZ;
@end

/// Barometer (BarometerState, 0x1B): pressure in pascals, altitudes in
/// decimetres.
@interface MotoSensorBarometerInput : NSObject
@property(nonatomic) BOOL hasPressure;
@property(nonatomic) uint32_t pressurePa;
@property(nonatomic) BOOL hasRelativeAltitude;
@property(nonatomic) int32_t relativeAltitudeDm;
@property(nonatomic) BOOL hasAbsoluteAltitude;
@property(nonatomic) int32_t absoluteAltitudeDm;
@end

/// Pedometer (PedometerState, 0x1C): distance in decimetres, cadence in
/// steps per minute, pace in centiseconds per metre.
@interface MotoSensorPedometerInput : NSObject
@property(nonatomic) BOOL hasSteps;
@property(nonatomic) uint32_t steps;
@property(nonatomic) BOOL hasDistance;
@property(nonatomic) uint32_t distanceDm;
@property(nonatomic) BOOL hasFloors;
@property(nonatomic) uint16_t floorsAscended;
@property(nonatomic) uint16_t floorsDescended;
@property(nonatomic) BOOL hasCadence;
@property(nonatomic) uint16_t cadenceSpm;
@property(nonatomic) BOOL hasPace;
@property(nonatomic) uint32_t paceCsPerM;
@end

/// Activity classification and impact events (ActivityState, 0x1D).
/// activity: 0 unknown, 1 stationary, 2 walking, 3 running, 4 cycling,
/// 5 automotive. confidencePct is 0-100. eventTimeS is the Unix time of the
/// latest fall or crash (0 = none).
@interface MotoSensorActivityInput : NSObject
@property(nonatomic) BOOL hasActivity;
@property(nonatomic) uint8_t activity;
@property(nonatomic) uint8_t confidencePct;
@property(nonatomic) BOOL fallDetected;
@property(nonatomic) BOOL crashDetected;
@property(nonatomic) BOOL fallDetectionAvailable;
@property(nonatomic) BOOL crashDetectionAvailable;
@property(nonatomic) uint32_t eventTimeS;
@end

/// Environment and link (EnvironmentState, 0x1E). referencePoint is the
/// WGS-84 point the sun times were computed for on dayNumber (days since
/// 1970-01-01 UTC). rssiDbm and linkQualityPct are the BLE link as seen
/// from the phone.
@interface MotoSensorEnvironmentInput : NSObject
@property(nonatomic) BOOL hasSun;
@property(nonatomic) int32_t referenceLatitudeE6;
@property(nonatomic) int32_t referenceLongitudeE6;
@property(nonatomic) uint32_t dayNumber;
@property(nonatomic) uint32_t sunriseS;
@property(nonatomic) uint32_t sunsetS;
@property(nonatomic) BOOL hasMoon;
/// 0-255 around the phase wheel: 0 new, 63 first quarter, 127 full,
/// 191 last quarter.
@property(nonatomic) uint8_t moonPhase;
@property(nonatomic) uint8_t moonIlluminationPct;
@property(nonatomic) BOOL hasRssi;
@property(nonatomic) int16_t rssiDbm;
@property(nonatomic) BOOL hasLinkQuality;
@property(nonatomic) uint8_t linkQualityPct;
@end

@interface MotoSensorDeviceCommand : NSObject
@property(nonatomic, readonly) uint16_t sequence;
@property(nonatomic, readonly) BOOL ackRequested;
@property(nonatomic, readonly) uint8_t kind;
@property(nonatomic, readonly) uint16_t commandID;
@property(nonatomic, readonly) uint8_t page;
@end

@interface MotoSensorConnectionStatus : NSObject
@property(nonatomic, readonly) uint8_t role;
@property(nonatomic, readonly) uint8_t state;
@property(nonatomic, readonly) uint8_t minimumVersion;
@property(nonatomic, readonly) uint8_t maximumVersion;
@property(nonatomic, readonly) uint32_t capabilities;
@property(nonatomic, readonly) uint32_t sessionID;
@property(nonatomic, readonly) uint16_t maximumFrameSize;
@property(nonatomic, readonly) uint16_t heartbeatIntervalMs;
@end

@interface MotoSensorHeartbeat : NSObject
@property(nonatomic, readonly) uint32_t sessionID;
@end

@interface MotoSensorAcknowledgement : NSObject
@property(nonatomic, readonly) uint16_t acknowledgedSequence;
@property(nonatomic, readonly) uint8_t status;
@end

/// One decoded device-to-phone message, or one valid partial/duplicate frame.
@interface MotoSensorInboundMessage : NSObject
@property(nonatomic, readonly) uint16_t sequence;
@property(nonatomic, readonly) BOOL ackRequested;
@property(nonatomic, readonly) BOOL complete;
@property(nonatomic, readonly) BOOL duplicate;
@property(nonatomic, readonly, nullable) MotoSensorConnectionStatus *connectionStatus;
@property(nonatomic, readonly, nullable) MotoSensorHeartbeat *heartbeat;
@property(nonatomic, readonly, nullable) MotoSensorAcknowledgement *acknowledgement;
@property(nonatomic, readonly, nullable) MotoSensorDeviceCommand *deviceCommand;
@end

/// Objective-C++ bridge over shared/ble_protocol for the sensor app. Only the
/// session control messages and the two idle sensor frames are exposed; no
/// wire constants or payload layouts are reimplemented in Swift.
@interface MotoSensorProtocolCodec : NSObject

+ (NSString *)serviceUUIDString;
+ (NSString *)phoneToDeviceUUIDString;
+ (NSString *)deviceToPhoneUUIDString;

- (instancetype)initWithMaximumFrameSize:(NSUInteger)maximumFrameSize;
- (void)setMaximumFrameSize:(NSUInteger)maximumFrameSize;
/// Drops device-to-phone fragment/sequence history only; outbound sequence
/// numbers are preserved so a new session is not seen as a retransmission.
- (void)resetInboundState;

- (nullable NSArray<NSData *> *)encodePhoneStartingWithSessionID:(uint32_t)sessionID
                                                           error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodePhoneReadyWithSessionID:(uint32_t)sessionID
                                                        error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodeHeartbeatWithSessionID:(uint32_t)sessionID
                                                 monotonicMs:(uint32_t)monotonicMs
                                                       error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodeAckForSequence:(uint16_t)sequence
                                               status:(uint8_t)status
                                           commandID:(uint16_t)commandID
                                               error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodeAltitudeState:(MotoSensorAltitudeInput *)input
                                              error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodeTelemetry:(MotoSensorTelemetryInput *)input
                                           error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodeSensorFix:(MotoSensorFixInput *)input
                                           error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodeMotionRaw:(MotoSensorMotionRawInput *)input
                                           error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodeMotionFused:(MotoSensorMotionFusedInput *)input
                                             error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodeBarometer:(MotoSensorBarometerInput *)input
                                           error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodePedometer:(MotoSensorPedometerInput *)input
                                           error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodeActivity:(MotoSensorActivityInput *)input
                                          error:(NSError **)error;
- (nullable NSArray<NSData *> *)encodeEnvironment:(MotoSensorEnvironmentInput *)input
                                             error:(NSError **)error;

- (nullable MotoSensorInboundMessage *)pushDeviceFrame:(NSData *)frame
                                         receivedAtMs:(uint64_t)receivedAtMs
                                                error:(NSError **)error;
@end

NS_ASSUME_NONNULL_END

#endif  // MOTO_SENSOR_PROTOCOL_BRIDGE_H
