/**
 * @file test_system_services.c
 * @brief 消息中心和Daemon的静态容量、复制及超时回归。
 * @details
 * 由tests/run_offline_tests.py选择编译执行，合成物理参数只在fixtures/；通过不代表实车已验收。
 * @copyright Copyright (c) 2026 Richaelma.
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "message_center.h"
#include "daemon.h"

static uint32_t irq_mask;
uint32_t __get_PRIMASK(void) { return irq_mask; }
void __disable_irq(void) { irq_mask = 1; }
void __set_PRIMASK(uint32_t mask) { irq_mask = mask; }
static unsigned timeouts;
static void Expired(void *owner) { assert(owner == &timeouts && !irq_mask); ++timeouts; }

int main(void)
{
    Publisher_t *alpha = PubRegister("alpha", 8);
    Subscriber_t *one = SubRegister("alpha", 8);
    Subscriber_t *two = SubRegister("alpha", 8);
    assert(alpha && one && two);
    assert(!PubRegister("alpha", 4));
    uint64_t value = 5, output = 0;
    assert(!SubGetMessage(one, &output));
    PubPushMessage(alpha, &value);
    value = 9;
    PubPushMessage(alpha, &value);
    assert(SubGetMessage(one, &output) && output == 9);
    assert(SubGetMessage(two, &output) && output == 9);
    assert(!SubGetMessage(one, &output));
    Publisher_t *large = PubRegister("large", UINT8_MAX);
    Subscriber_t *large_sub = SubRegister("large", UINT8_MAX);
    unsigned char input[UINT8_MAX], result[UINT8_MAX];
    memset(input, 0xa5, sizeof(input));
    PubPushMessage(large, input);
    assert(SubGetMessage(large_sub, result) && !memcmp(input, result, sizeof(input)));
    char name[32];
    for (unsigned i = 2; i < MAX_TOPIC_COUNT; ++i)
    {
        snprintf(name, sizeof(name), "topic%u", i);
        assert(PubRegister(name, 1));
    }
    assert(!PubRegister("excess", 1));
    assert(!SubRegister("new_topic", 8));
    for (unsigned i = 3; i < MAX_SUBSCRIBER_COUNT; ++i)
        assert(SubRegister("alpha", 8));
    assert(!SubRegister("alpha", 8));
    assert(mc02_message_registration_errors == 4);
    irq_mask = 1;
    PubPushMessage(alpha, &value);
    assert(irq_mask == 1 && SubGetMessage(one, &output) && irq_mask == 1);
    irq_mask = 0;

    Daemon_Init_Config_s config = {.init_count = 3, .reload_count = 2,
                                  .callback = Expired, .owner_id = &timeouts};
    DaemonInstance *daemon = DaemonRegister(&config);
    assert(daemon && daemon->temp_count == 3);
    DaemonTask(); DaemonTask();
    assert(DaemonIsOnline(daemon) && !timeouts);
    DaemonTask();
    assert(!DaemonIsOnline(daemon) && !timeouts);
    DaemonTask();
    assert(timeouts == 1);
    DaemonReload(daemon);
    assert(DaemonIsOnline(daemon) && daemon->temp_count == 2);
    DaemonTask(); DaemonTask(); DaemonTask();
    assert(timeouts == 2);
    config = (Daemon_Init_Config_s){0};
    DaemonInstance *defaults = DaemonRegister(&config);
    assert(defaults && defaults->temp_count == 100 && defaults->reload_count == 100);
    for (unsigned i = 2; i < DAEMON_MX_CNT; ++i)
        assert(DaemonRegister(&config));
    assert(!DaemonRegister(&config) && mc02_daemon_registration_errors == 1);
    puts("Message Center capacity, payload lengths, overwrite and Daemon init/timeout passed");
    return 0;
}
