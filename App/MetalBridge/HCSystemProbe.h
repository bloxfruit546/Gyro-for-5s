#import <Foundation/Foundation.h>

NS_ASSUME_NONNULL_BEGIN

@interface HCSystemProbe : NSObject
+ (uint64_t)currentPhysFootprintBytes;
+ (double)currentPhysFootprintMB;
+ (double)currentMachBootTimeSeconds;
+ (BOOL)supportsA7MetalGPU;
@end

NS_ASSUME_NONNULL_END
