/**
 * @file message_center.c
 * @brief 保留跃鹿发布订阅API的静态消息中心实现。
 * @details
 * 初始化登记话题/订阅者，运行时按值复制到各订阅者队列；QUEUE_SIZE=1覆盖旧参考。
 * 不是可靠事件总线，不深拷贝结构体内指针，主题长度必须一致。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
/* YueLu Message Center API, static storage and latest-message delivery. */
#include "message_center.h"
#include "main.h"
#include <string.h>

static Publisher_t topics[MAX_TOPIC_COUNT];
static Subscriber_t subscribers[MAX_SUBSCRIBER_COUNT];
static uint8_t payloads[MAX_SUBSCRIBER_COUNT][QUEUE_SIZE][UINT8_MAX];
static uint8_t topic_count, subscriber_count;
volatile uint32_t mc02_message_registration_errors;

/* Registration is performed at startup, before the scheduler starts. */
static Publisher_t *FindTopic(char *name, uint8_t length)
{
    if (strlen(name) > MAX_TOPIC_NAME_LEN || !length)
    {
        ++mc02_message_registration_errors;
        return NULL;
    }
    for (unsigned i = 0; i < topic_count; ++i)
        if (strcmp(topics[i].topic_name, name) == 0)
        {
            if (topics[i].data_len == length)
                return &topics[i];
            ++mc02_message_registration_errors;
            return NULL;
        }
    if (topic_count == MAX_TOPIC_COUNT)
    {
        ++mc02_message_registration_errors;
        return NULL;
    }
    Publisher_t *topic = &topics[topic_count++];
    topic->data_len = length;
    strcpy(topic->topic_name, name);
    if (topic_count > 1u)
        topics[topic_count - 2u].next_topic_node = topic;
    return topic;
}

/**
 * @brief 登记指定名称和固定长度的话题发布者。
 * @note 启动期调用，静态池容量有限；名称相同但结构长度不同记注册错误。
 */
Publisher_t *PubRegister(char *name, uint8_t length)
{
    Publisher_t *topic = FindTopic(name, length);
    if (topic)
        topic->pub_registered_flag = 1;
    return topic;
}

/**
 * @brief 登记订阅者并绑定静态消息队列。
 * @note 启动期调用，消息按data_len字节复制，不保存调用方临时结构地址。
 */
Subscriber_t *SubRegister(char *name, uint8_t length)
{
    if (subscriber_count == MAX_SUBSCRIBER_COUNT)
    {
        ++mc02_message_registration_errors;
        return NULL;
    }
    Publisher_t *topic = FindTopic(name, length);
    if (!topic)
        return NULL;
    Subscriber_t *subscriber = &subscribers[subscriber_count];
    subscriber->data_len = length;
    for (unsigned i = 0; i < QUEUE_SIZE; ++i)
        subscriber->queue[i] = payloads[subscriber_count][i];
    ++subscriber_count;
    subscriber->next_subs_queue = topic->first_subs;
    topic->first_subs = subscriber;
    return subscriber;
}

/**
 * @brief 原子取出一份未消费消息到调用方存储。
 * @note 无新消息返回0；当前队列长度1，新发布会覆盖旧参考，不能借此判断连续在线。
 */
uint8_t SubGetMessage(Subscriber_t *subscriber, void *data)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!subscriber->temp_size)
    {
        __set_PRIMASK(mask);
        return 0;
    }
    memcpy(data, subscriber->queue[subscriber->front_idx], subscriber->data_len);
    subscriber->front_idx = (subscriber->front_idx + 1u) % QUEUE_SIZE;
    --subscriber->temp_size;
    __set_PRIMASK(mask);
    return 1;
}

/**
 * @brief 向每个订阅者按值复制最新消息，满队列丢最旧项。
 * @note 当前成功路径固定返回1，并非订阅者个数；每个订阅者复制在短临界区内。
 */
uint8_t PubPushMessage(Publisher_t *topic, void *data)
{
    for (Subscriber_t *subscriber = topic->first_subs; subscriber; subscriber = subscriber->next_subs_queue)
    {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        if (subscriber->temp_size == QUEUE_SIZE)
        {
            subscriber->front_idx = (subscriber->front_idx + 1u) % QUEUE_SIZE;
            --subscriber->temp_size;
        }
        memcpy(subscriber->queue[subscriber->back_idx], data, topic->data_len);
        subscriber->back_idx = (subscriber->back_idx + 1u) % QUEUE_SIZE;
        ++subscriber->temp_size;
        __set_PRIMASK(mask);
    }
    return 1;
}
