/* SPDX-License-Identifier: GPL-3.0-or-later */
#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <mqueue.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

enum {
    SAMPLE_COUNT = 16,
    MESSAGE_SIZE = 8,
    PERIOD_NS = 5000000,
    QUEUE_WAIT_SECONDS = 2,
    NS_PER_SECOND = 1000000000
};

typedef enum { NOMINAL, DUPLICATE, MISSING } Scenario;

typedef struct {
    mqd_t queue;
    uint32_t samples;
    unsigned duplicates;
    int error;
} Receiver;

static void write_word(unsigned char *bytes, uint32_t word)
{
    for (unsigned i = 0; i < 4; ++i) {
        bytes[i] = (unsigned char)(word >> (24u - 8u * i));
    }
}

static uint32_t read_word(const unsigned char *bytes)
{
    uint32_t word = 0;
    for (unsigned i = 0; i < 4; ++i) {
        word = (word << 8u) | bytes[i];
    }
    return word;
}

static int expiration(struct timespec *limit)
{
    if (clock_gettime(CLOCK_REALTIME, limit) != 0) {
        return errno;
    }
    limit->tv_sec += QUEUE_WAIT_SECONDS;
    return 0;
}

static void *receive_samples(void *argument)
{
    Receiver *receiver = static_cast<Receiver *>(argument);
    while (receiver->samples < SAMPLE_COUNT) {
        struct timespec limit;
        unsigned char message[MESSAGE_SIZE];
        int error = expiration(&limit);
        if (error != 0) {
            receiver->error = error;
            break;
        }
        ssize_t length;
        do {
            length = mq_timedreceive(receiver->queue, (char *)message,
                                     sizeof(message), NULL, &limit);
        } while (length < 0 && errno == EINTR);
        if (length < 0) {
            receiver->error = errno;
            break;
        }
        if (length != MESSAGE_SIZE) {
            receiver->error = EINVAL;
            break;
        }
        uint32_t sequence = read_word(message);
        if (read_word(message + 4) != (uint32_t)~sequence) {
            receiver->error = EINVAL;
            break;
        }
        if (sequence == receiver->samples) {
            ++receiver->samples;
        } else if (receiver->samples > 0 && sequence == receiver->samples - 1u
                   && receiver->duplicates == 0) {
            ++receiver->duplicates;
        } else {
            receiver->error = EINVAL;
            break;
        }
    }
    return NULL;
}

static int send_sample(mqd_t queue, uint32_t sequence)
{
    struct timespec limit;
    int error = expiration(&limit);
    if (error != 0) {
        return error;
    }
    unsigned char message[MESSAGE_SIZE];
    write_word(message, sequence);
    write_word(message + 4, (uint32_t)~sequence);
    int outcome;
    do {
        outcome = mq_timedsend(queue, (const char *)message, sizeof(message), 0, &limit);
    } while (outcome != 0 && errno == EINTR);
    return outcome == 0 ? 0 : errno;
}

static void next_release(struct timespec *release)
{
    release->tv_nsec += PERIOD_NS;
    if (release->tv_nsec >= NS_PER_SECOND) {
        release->tv_nsec -= NS_PER_SECOND;
        ++release->tv_sec;
    }
}

static int wait_until(const struct timespec *release)
{
    for (;;) {
        struct timespec now;
        if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
            return errno;
        }
        if (now.tv_sec > release->tv_sec ||
            (now.tv_sec == release->tv_sec && now.tv_nsec >= release->tv_nsec)) {
            return 0;
        }
        struct timespec remaining = {
            .tv_sec = release->tv_sec - now.tv_sec,
            .tv_nsec = release->tv_nsec - now.tv_nsec,
        };
        if (remaining.tv_nsec < 0) {
            remaining.tv_nsec += NS_PER_SECOND;
            --remaining.tv_sec;
        }
        if (nanosleep(&remaining, NULL) != 0 && errno != EINTR) {
            return errno;
        }
    }
}

static int send_samples(mqd_t queue, Scenario scenario)
{
    struct timespec release;
    if (clock_gettime(CLOCK_MONOTONIC, &release) != 0) {
        return errno;
    }
    for (uint32_t sequence = 0; sequence < SAMPLE_COUNT; ++sequence) {
        next_release(&release);
        int error = wait_until(&release);
        if (error != 0) {
            return error;
        }
        if (scenario == MISSING && sequence == SAMPLE_COUNT - 1u) {
            continue;
        }
        if (scenario == DUPLICATE && sequence == 4u) {
            error = send_sample(queue, sequence - 1u);
            if (error != 0) {
                return error;
            }
        }
        error = send_sample(queue, sequence);
        if (error != 0) {
            return error;
        }
    }
    return 0;
}

static bool matches(Scenario scenario, const Receiver *receiver)
{
    if (scenario == MISSING) {
        return receiver->samples == SAMPLE_COUNT - 1u &&
               receiver->duplicates == 0u && receiver->error == ETIMEDOUT;
    }
    unsigned duplicates = scenario == DUPLICATE ? 1u : 0u;
    return receiver->samples == SAMPLE_COUNT && receiver->duplicates == duplicates &&
           receiver->error == 0;
}

static bool run_case(Scenario scenario, const char *label)
{
    char name[48];
    int size = snprintf(name, sizeof(name), "/otprobe-%ld-%d", (long)getpid(), (int)scenario);
    if (size <= 0 || (size_t)size >= sizeof(name)) {
        return false;
    }
    struct mq_attr capacity = {.mq_maxmsg = 4, .mq_msgsize = MESSAGE_SIZE};
    mqd_t queue = mq_open(name, O_CREAT | O_EXCL | O_RDWR, 0600, &capacity);
    if (queue == (mqd_t)-1) {
        printf("OTLAB %s open errno=%d\n", label, errno);
        return false;
    }
    Receiver receiver = {.queue = queue};
    pthread_t reader;
    int start = pthread_create(&reader, NULL, receive_samples, &receiver);
    int sent = start == 0 ? send_samples(queue, scenario) : start;
    int joined = start == 0 ? pthread_join(reader, NULL) : start;
    int closed = mq_close(queue);
    int unlinked = mq_unlink(name);
    bool passed = sent == 0 && joined == 0 && closed == 0 && unlinked == 0 &&
                  matches(scenario, &receiver);
    printf("OTLAB %s %s samples=%" PRIu32 " duplicates=%u status=%d sender=%d join=%d close=%d unlink=%d\n",
           label, passed ? "PASS" : "FAIL", receiver.samples, receiver.duplicates,
           receiver.error, sent, joined, closed, unlinked);
    return passed;
}

int main(void)
{
    bool nominal = run_case(NOMINAL, "nominal");
    bool duplicate = run_case(DUPLICATE, "duplicate");
    bool missing = run_case(MISSING, "missing");
    bool passed = nominal && duplicate && missing;
    printf("OTLAB RESULT %s\n", passed ? "PASS" : "FAIL");
    return passed ? EXIT_SUCCESS : EXIT_FAILURE;
}
