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

- (nullable MotoSensorInboundMessage *)pushDeviceFrame:(NSData *)frame
                                         receivedAtMs:(uint64_t)receivedAtMs
                                                error:(NSError **)error;
@end

NS_ASSUME_NONNULL_END

#endif  // MOTO_SENSOR_PROTOCOL_BRIDGE_H
