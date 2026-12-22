// vkbd-test TEXT: a user-space keyboard (IOHIDUserDevice) types TEXT into the front application, then goes away.
// Proves that macOS takes keys from a virtual keyboard without a kernel change. Needs the entitlement
// com.apple.hid.manager.user-access-device and its code hash in the owner's trust bundle.
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

typedef struct __IOHIDUserDevice *IOHIDUserDeviceRef;   // IOKit exports these without a public header
extern IOHIDUserDeviceRef IOHIDUserDeviceCreateWithOptions(CFAllocatorRef, CFDictionaryRef, IOOptionBits);
extern IOReturn IOHIDUserDeviceHandleReport(IOHIDUserDeviceRef, const uint8_t *report, CFIndex length);

static const uint8_t kDescriptor[] = {   // the boot keyboard: modifiers, a spare byte, six keys
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01, 0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x26, 0xff, 0x00, 0x05, 0x07, 0x19, 0x00, 0x2a, 0xff, 0x00,
    0x81, 0x00, 0xc0};

static void set(CFMutableDictionaryRef d, const char *key, int value) {
    CFStringRef k = CFStringCreateWithCString(NULL, key, kCFStringEncodingUTF8);
    CFNumberRef n = CFNumberCreate(NULL, kCFNumberIntType, &value);
    CFDictionarySetValue(d, k, n);
    CFRelease(k);
    CFRelease(n);
}

static int usage(char c, int *shift) {   // ANSI layout
    static const char plain[] = "1234567890\n\033\b\t -=[]\\\0;'`,./", shifted[] = "!@#$%^&*()\0\0\0\0\0_+{}|\0:\"~<>?";
    const char *at;
    *shift = 0;
    if (c >= 'a' && c <= 'z') return 4 + c - 'a';
    if (c >= 'A' && c <= 'Z') { *shift = 1; return 4 + c - 'A'; }
    if (!c) return 0;
    if ((at = memchr(plain, c, sizeof plain - 1))) return 0x1e + (int)(at - plain);
    if ((at = memchr(shifted, c, sizeof shifted - 1))) { *shift = 1; return 0x1e + (int)(at - shifted); }
    return 0;
}

int main(int argc, char **argv) {
    if (argc != 2) { fprintf(stderr, "usage: vkbd-test TEXT\n"); return 2; }
    CFMutableDictionaryRef p = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    CFDataRef d = CFDataCreate(NULL, kDescriptor, sizeof kDescriptor);
    CFDictionarySetValue(p, CFSTR(kIOHIDReportDescriptorKey), d);
    CFDictionarySetValue(p, CFSTR(kIOHIDProductKey), CFSTR("Wuji Touch Keyboard"));
    set(p, kIOHIDVendorIDKey, 0x0627);   // the pair the keyboard type list can name (com.apple.keyboardtype "1-1575-0")
    set(p, kIOHIDProductIDKey, 1);
    set(p, kIOHIDCountryCodeKey, 0);
    IOHIDUserDeviceRef dev = IOHIDUserDeviceCreateWithOptions(NULL, p, 0);
    printf("device %s\n", dev ? "made" : "REFUSED");
    if (!dev) return 1;
    sleep(2);   // the event system matches the new service
    IOReturn worst = 0;
    for (const char *c = argv[1]; *c; c++) {
        int shift, key = usage(*c, &shift);
        uint8_t down[8] = {shift ? 2 : 0, 0, (uint8_t)key}, up[8] = {0};
        IOReturn a = IOHIDUserDeviceHandleReport(dev, down, sizeof down);
        usleep(20000);
        IOReturn b = IOHIDUserDeviceHandleReport(dev, up, sizeof up);
        usleep(20000);
        if (a || b) worst = a ? a : b;
    }
    printf("typed %zu characters, worst result 0x%x\n", strlen(argv[1]), worst);
    sleep(1);
    CFRelease(dev);
    return worst != 0;
}
