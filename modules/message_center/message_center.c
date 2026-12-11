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

Publisher_t *PubRegister(char *name, uint8_t length)
{
    Publisher_t *topic = FindTopic(name, length);
    if (topic)
        topic->pub_registered_flag = 1;
    return topic;
}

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
