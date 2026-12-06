#import "HCSystemProbe.h"

#import <Metal/Metal.h>
#import <mach/mach.h>
#import <mach/mach_time.h>

@implementation HCSystemProbe

+ (uint64_t)currentPhysFootprintBytes {
    task_vm_info_data_t vmInfo;
    mach_msg_type_number_t count = TASK_VM_INFO_COUNT;
    kern_return_t kr = task_info(mach_task_self(), TASK_VM_INFO, (task_info_t)&vmInfo, &count);
    if (kr == KERN_SUCCESS) {
        return (uint64_t)vmInfo.phys_footprint;
    }
    return 0;
}

+ (double)currentPhysFootprintMB {
    return (double)[self currentPhysFootprintBytes] / (1024.0 * 1024.0);
}

+ (double)currentMachBootTimeSeconds {
    static mach_timebase_info_data_t sTimebase;
    if (sTimebase.denom == 0) {
        mach_timebase_info(&sTimebase);
    }
    const uint64_t ticks = mach_absolute_time();
    const double nanos = ((double)ticks * (double)sTimebase.numer) / (double)sTimebase.denom;
    return nanos * 1e-9;
}

+ (BOOL)supportsA7MetalGPU {
    id<MTLDevice> dev = MTLCreateSystemDefaultDevice();
    if (!dev) return NO;
    return [dev supportsFeatureSet:MTLFeatureSet_iOS_GPUFamily1_v2];
}

@end
