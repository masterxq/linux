#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check address/mask packing and interface validation using driver functions.

Kernel device and firmware interfaces are mocked; this does not exercise RCU,
address notifications or firmware responses.
"""
from pathlib import Path
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
source = Path(sys.argv[1]) if len(sys.argv) > 1 else (
    root / 'wlan/core/gen4m/os/linux/gl_kal.c')
text = source.read_text()

def function(name):
    start = text.index(name + '(')
    opening = text.index('{', start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]

preamble = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint8_t u_int8_t;
#define TRUE 1
#define FALSE 0
#define IPV4_ADDR_LEN 4
#define IPV6_ADDR_LEN 16
#define CFG_PF_ARP_NS_MAX_NUM 3
#define CFG_ENABLE_WIFI_DIRECT 0
#define DBGLOG(...) ((void)0)
#define kalMemCopy memcpy
struct in_ifaddr {
 uint32_t ifa_local, ifa_mask;
 struct in_ifaddr *ifa_next;
};
struct in_device { struct in_ifaddr *ifa_list; };
struct BSS_INFO { int unused; };
struct GLUE_INFO { void *prAdapter; };
struct NETDEV_PRIVATE_GLUE_INFO {
 uint8_t ucBssIdx;
 struct GLUE_INFO *prGlueInfo;
};
struct net_device {
 struct in_device *ip_ptr;
 struct NETDEV_PRIVATE_GLUE_INFO private;
};
static struct BSS_INFO bss;
static void *netdev_priv(struct net_device *dev)
{
 assert(dev);
 return &dev->private;
}
#define GET_BSS_INFO_BY_INDEX(adapter, idx) (&bss)
static unsigned int calls, expected_count;
static uint8_t expected[24];
static void kalGetIPv6Address(struct net_device *dev, uint32_t max,
                             uint8_t *addresses, uint32_t *count)
{
 (void)dev; (void)max; (void)addresses;
 *count = 0;
}
static void kalSetNetAddress(struct GLUE_INFO *glue, uint8_t index,
                            uint8_t *v4, uint32_t n4,
                            uint8_t *v6, uint32_t n6)
{
 (void)glue; (void)v6;
 assert(index == 1 && n6 == 0);
 assert(n4 == expected_count);
 assert(memcmp(v4, expected, n4 * 8) == 0);
 calls++;
}
'''
main = r'''
int main(void)
{
 struct in_ifaddr addresses[4] = {0};
 struct in_device ip = { .ifa_list = addresses };
 struct GLUE_INFO glue = {0};
 struct net_device dev = { .ip_ptr = &ip,
                          .private = {1, &glue} };
 uint8_t output[32];
 uint32_t count;
 unsigned int cases = 0;
 for (unsigned int i = 0; i < 4; i++) {
  addresses[i].ifa_local = 0x01000000 + i;
  addresses[i].ifa_mask = 0xffffff00 - i;
  if (i < 3) addresses[i].ifa_next = &addresses[i + 1];
  if (i < 3) {
   memcpy(expected + i * 8, &addresses[i].ifa_local, 4);
   memcpy(expected + i * 8 + 4, &addresses[i].ifa_mask, 4);
  }
 }
 for (unsigned int length = 0; length <= 4; length++) {
  ip.ifa_list = length ? addresses : NULL;
  for (unsigned int i = 0; i < 4; i++)
   addresses[i].ifa_next = i + 1 < length ? &addresses[i + 1] : NULL;
  for (unsigned int limit = 0; limit <= 3; limit++) {
   memset(output, 0xa5, sizeof(output));
   count = 99;
   assert(kalGetIPv4Address(&dev, limit, output, &count) == !!length);
   assert(count == (length < limit ? length : limit));
   assert(memcmp(output, expected, count * 8) == 0);
   for (unsigned int i = count * 8; i < sizeof(output); i++)
    assert(output[i] == 0xa5);
   cases++;
  }
  expected_count = length < 3 ? length : 3;
  kalSetNetAddressFromInterface(&glue, &dev, TRUE);
  expected_count = 0;
  kalSetNetAddressFromInterface(&glue, &dev, FALSE);
 }
 assert(calls == 10);
 kalSetNetAddressFromInterface(&glue, NULL, TRUE);
 assert(calls == 10);
 count = 99;
 assert(!kalGetIPv4Address(NULL, 3, output, &count) && count == 0);
 dev.ip_ptr = NULL;
 count = 99;
 assert(!kalGetIPv4Address(&dev, 3, output, &count) && count == 0);
 printf("%u packing cases, 10 interface updates and NULL guards passed\n", cases);
}
'''
code = (preamble + '\nu_int8_t\n' + function('kalGetIPv4Address')
        + '\nvoid\n' + function('kalSetNetAddressFromInterface') + main)
with tempfile.TemporaryDirectory(prefix='network-address-') as tmp:
    c = Path(tmp) / 'test.c'
    executable = Path(tmp) / 'test'
    c.write_text(code)
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                    str(c), '-o', str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
