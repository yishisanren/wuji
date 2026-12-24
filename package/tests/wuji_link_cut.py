# usage: wuji_link_cut.py <WujiDsiLink.c> <out>: the file as it is, with each register access and barrier the tests' own.
import sys
s = open(sys.argv[1]).read()
for a, b, n in (('__asm__ volatile ("dsb ld" ::: "memory");', '', 2), ('__asm__ volatile ("dsb sy" ::: "memory");', '', 2), ('= link_phy[at / 4u];', '= phyRead(at);', 1),
                ('link_phy[at / 4u] = v;', 'phyWrite(at, v);', 1), ('= link_cc[at / 4u];', '= linkCcRead(at);', 1), ('link_cc[at / 4u] = v;', 'linkCcWrite(at, v);', 1),
                ('extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);\nuint32_t wuji_backlight_dsi0_read(uint32_t reg);', '//', 1)):
    assert s.count(a) == n, (s.count(a), a)
    s = s.replace(a, b)
open(sys.argv[2], 'w').write(s)
