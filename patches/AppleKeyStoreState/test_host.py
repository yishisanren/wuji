#!/usr/bin/env python3
"""test_host.py COMPONENT_CHECKOUT: the component's own host test on a patched copy, for iPadOS and for macOS with selector 31 added.

The component's test runs unchanged but for its stand-in for IOMemoryDescriptor, which now refuses a write while it is not prepared.
"""
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

here = Path(__file__).resolve().parent
component = Path(sys.argv[1]).resolve()

def once(text, old, new):
    assert text.count(old) == 1, old
    return text.replace(old, new)

CONFIGURATION = '''
    {
        uint8_t big[0x100];
        std::map<std::string, int64_t> config;
        IOExternalMethodArguments c{in, 1, nullptr, 0, big, sizeof big};
        assert(client->externalMethod(31, &c) == kIOReturnSuccess && c.structureOutputSize == 73 && decode(big, 73, config));
        assert(config.size() == 7 && config["gp"] == 0 && config["cpg"] == 0 && config["etp"] == 172800 && config["epp"] == 604800 &&
               config["mua"] == 10 && config["cf"] == 1 && config["bd"] == 5);
        IOMemoryDescriptor memory;
        IOExternalMethodArguments d{nullptr, 0, nullptr, 0, nullptr, 0, &memory, 0};
        assert(client->externalMethod(31, &d) == kIOReturnSuccess && d.structureOutputDescriptorSize == 73 && !memcmp(memory.bytes, big, 73));
        assert(memory.prepared == 0 && memory.times == 1);
        IOMemoryDescriptor refused; refused.answer = kIOReturnNoMemory;
        IOExternalMethodArguments r{in, 1, nullptr, 0, nullptr, 0, &refused, 0};
        assert(client->externalMethod(31, &r) == kIOReturnNoMemory && refused.prepared == 0);
        IOMemoryDescriptor part; part.most = 72;
        IOExternalMethodArguments p{in, 1, nullptr, 0, nullptr, 0, &part, 0};
        assert(client->externalMethod(31, &p) == kIOReturnVMError && part.prepared == 0 && p.structureOutputDescriptorSize == 0);
        IOExternalMethodArguments small{in, 1, nullptr, 0, big, 72}, scalar{in, 1, outScalar, 1, big, sizeof big}, two{in, 2, nullptr, 0, big, sizeof big};
        assert(client->externalMethod(31, &small) == kIOReturnNoSpace && client->externalMethod(31, &scalar) == kIOReturnBadArgument &&
               client->externalMethod(31, &two) == kIOReturnBadArgument);
        uint64_t user[1] = {(uint64_t)(uint32_t)-501}, device[1] = {(uint64_t)(uint32_t)-3};
        IOExternalMethodArguments u{user, 1, nullptr, 0, big, sizeof big}, v{device, 1, nullptr, 0, big, sizeof big};
        assert(client->externalMethod(31, &u) == (IOReturn)0xe00002f0 && client->externalMethod(31, &v) == kIOReturnSuccess);
    }
'''
for macos in (False, True):
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory) / 'src'
        shutil.copytree(component, work, ignore=shutil.ignore_patterns('.git'))
        for patch in sorted(here.glob('*.patch')):
            subprocess.run(['patch', '-p1', '--forward', '--quiet', '-i', str(patch)], cwd=work, check=True)
        text = (work / 'test_closed_boundary.py').read_text()
        text = once(text, 'constexpr IOReturn kIOReturnError = -11;', 'constexpr IOReturn kIOReturnError = -11;\nconstexpr IOReturn kIOReturnVMError = -12;')
        text = once(text, 'uint8_t bytes[512]; size_t length = 512;', '''uint8_t bytes[512]; size_t length = 512, most = 512; int prepared = 0, times = 0; IOReturn answer = 0;
    IOReturn prepare() { if (!answer) { ++prepared; ++times; } return answer; }
    IOReturn complete() { --prepared; return 0; }''')
        text = once(text, 'size_t writeBytes(size_t offset, const void *p, size_t n) { for', 'size_t writeBytes(size_t offset, const void *p, size_t n) { if (prepared != 1) __builtin_trap(); if (n > most) n = most; for')
        if macos:
            text = once(text, '    // Everything else is unsupported', CONFIGURATION + '    // Everything else is unsupported')
        else:
            text = once(text, '18u, 36u,', '18u, 31u, 36u,')
        text = once(text, '["c++", "-std=c++17"', '["clang++", "-std=c++17", "-include", "cstdint", "-include", "cstddef"')
        text = once(text, '"-Werror",\n', f'"-Werror", "-fsanitize=address,undefined", "-DXNU_TARGET_OS_OSX={int(macos)}",\n')
        (work / 'test_closed_boundary.py').write_text(text)
        subprocess.run([sys.executable, '-B', 'test_closed_boundary.py'], cwd=work, check=True)
        print('macOS' if macos else 'iPadOS', 'ok')
