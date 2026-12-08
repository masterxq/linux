#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise the actual RXD counter functions with synthetic descriptors.

Uses the driver's descriptor layout and macros. Kernel atomics are stubbed for
this single-threaded test; firmware routing and concurrency are not tested.
"""
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / 'wlan/core/gen4m'
rx = (root / 'include/nic/nic_rx.h').read_text()
diag = (root / 'os/linux/hif/axi/connac1_diag_net.c').read_text()
regs = (root / 'os/linux/hif/axi/include/connac1_regs.h').read_text()
macros = {}
for line in rx.replace('\\\n', '').splitlines():
    m = re.match(r'#define\s+(\w+)', line)
    if m:
        macros[m[1]] = line
needed = {'HAL_RX_STATUS_IS_BC', 'HAL_RX_STATUS_IS_MC',
          'HAL_RX_STATUS_IS_PF_CHECKED', 'HAL_RX_STATUS_IS_PF_BLOCK_LIST',
          'HAL_RX_STATUS_IS_LLC_MIS', 'HAL_RX_STATUS_GET_CLS_BITMAP'}
pending = list(needed)
while pending:
    for name in re.findall(r'\b[A-Z][A-Z_0-9]+\b', macros[pending.pop()]):
        if name in macros and name not in needed:
            needed.add(name)
            pending.append(name)
layout = re.search(r'struct HW_MAC_RX_DESC \{.*?\n\};', rx, re.S)[0]
count = re.search(r'^#define CONNAC1_WF_PF_CLASSIFIER_COUNT\s+\d+', regs, re.M)[0]
code = diag[diag.index('struct c1_filter_counts {'):diag.index('static int c1_filter_show')]
preamble = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
typedef uint8_t u8;
typedef struct { long long counter; } atomic64_t;
typedef atomic64_t atomic_t;
#define atomic_inc(p) (++(p)->counter)
#define atomic_read(p) ((p)->counter)
#define WRITE_ONCE(x, v) ((x) = (v))
#define atomic64_inc(p) (++(p)->counter)
#define atomic64_read(p) ((p)->counter)
#define READ_ONCE(x) (x)
#define BIT(n) (1U << (n))
#define BITS(lo, hi) ((~0U >> (31 - (hi))) & (~0U << (lo)))
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define TRUE true
#define FALSE false
static bool rx_filter_stats;
'''
main = r'''
int main(void)
{
    const unsigned int groups[] = {0, RX_STATUS_MC_FRAME, RX_STATUS_BC_FRAME};
    struct HW_MAC_RX_DESC r = {0};
    unsigned int cases = 0;

    /* Disabled collection must not dereference the descriptor. */
    connac1_diag_rx_filter(NULL, true);
    rx_filter_stats = true;
    for (unsigned int g = 0; g < 3; g++)
    for (unsigned int flags = 0; flags < 16; flags++)
    for (unsigned int bitmap = 0; bitmap < 1024; bitmap++) {
        memset(c1_filter, 0, sizeof(c1_filter));
        r.ucMatchPacket = groups[g];
        r.u2StatusFlag = flags & 4 ? RX_STATUS_LLC_MIS : 0;
        r.u4PatternFilterInfo = (bitmap << RX_STATUS_CLS_BITMAP_OFFSET) |
            (flags & 1 ? RX_STATUS_PF_STS_CHECKED : 0) |
            (flags & 2 ? RX_STATUS_PF_MODE_BLOCK_LIST : 0) | 0xa5;
        connac1_diag_rx_filter(&r, flags & 8);
        for (unsigned int h = 0; h < 3; h++) {
            struct c1_filter_counts *c = &c1_filter[h];
            assert(atomic64_read(&c->received) == (h == g));
            assert(atomic64_read(&c->checked) == (h == g && (flags & 1)));
            assert(atomic64_read(&c->block_list) == (h == g && (flags & 2)));
            assert(atomic64_read(&c->llc_mismatch) == (h == g && (flags & 4)));
            assert(atomic64_read(&c->sanity_drop) == (h == g && (flags & 8)));
            for (unsigned int i = 0; i < 10; i++)
                assert(atomic64_read(&c->classifier[i]) ==
                       (h == g && (bitmap & BIT(i))));
        }
        cases++;
    }
    /* Raw firmware reasons remain distinct, including undocumented values. */
    for (unsigned int i = 0; i < 256; i++)
        connac1_diag_wake_reason(i);
    connac1_diag_wake_reason(20);
    for (unsigned int i = 0; i < 256; i++)
        assert(atomic64_read(&c1_wake_reasons[i]) == (i == 20 ? 2 : 1));
    connac1_diag_pfcr(false, true, 0x00f10300);
    connac1_diag_pfcr(true, true, 0x00f10300);
    connac1_diag_pfcr(true, false, 0);
    assert(c1_pfcr_saved == 0x00f10300 && c1_pfcr_restored == 0x00f10300);
    assert(atomic_read(&c1_pfcr_saves) == 1);
    assert(atomic_read(&c1_pfcr_restores) == 1);
    assert(atomic_read(&c1_pfcr_errors) == 1);
    printf("%u RXD cases and 256 wake-reason buckets passed\n", cases);
}
'''
with tempfile.TemporaryDirectory(prefix='connac1-filter-') as tmp:
    source = Path(tmp) / 'test.c'
    executable = Path(tmp) / 'test'
    source.write_text(preamble + '\n'.join(macros[n] for n in sorted(needed)) +
                      '\n' + layout + '\n' + count + '\n' + code + main)
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Wno-sign-compare',
                    '-Werror', '-O2', str(source), '-o', str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
