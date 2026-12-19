/* Minimal test double. These local definitions are not a vendor ABI. */
#ifndef T10_APEX_HOST_TEST
#error T10_MOCK_FOR_HOST_TEST_ONLY
#endif
#ifdef T10_APEX_BINDING
#error T10_APEX_MIXED_BINDINGS
#endif
#ifndef T10_MOCK_HEADER
#define T10_MOCK_HEADER
#include <stdint.h>

#define T10_STACK_SIZE 65536
#define T10_PRIORITY 20
#define T10_TIME_IS_NS 1
#ifdef __cplusplus
extern "C" {
#endif

typedef int64_t SYSTEM_TIME_TYPE;
typedef unsigned PROCESS_ID_TYPE;
typedef enum { NO_ERROR, INVALID_MODE, TIMED_OUT } RETURN_CODE_TYPE;
typedef enum { NORMAL } OPERATING_MODE_TYPE;
typedef enum { HARD } DEADLINE_TYPE;
typedef struct {
    SYSTEM_TIME_TYPE PERIOD,TIME_CAPACITY;
    void (*ENTRY_POINT)(void);
    unsigned STACK_SIZE,BASE_PRIORITY;
    DEADLINE_TYPE DEADLINE;
    char NAME[32];
} PROCESS_ATTRIBUTE_TYPE;

void CREATE_PROCESS(PROCESS_ATTRIBUTE_TYPE *,PROCESS_ID_TYPE *,RETURN_CODE_TYPE *);
void START(PROCESS_ID_TYPE,RETURN_CODE_TYPE *);
void SET_PARTITION_MODE(OPERATING_MODE_TYPE,RETURN_CODE_TYPE *);
void GET_TIME(SYSTEM_TIME_TYPE *,RETURN_CODE_TYPE *);
void PERIODIC_WAIT(RETURN_CODE_TYPE *);
void STOP_SELF(void);

#ifdef __cplusplus
}
#endif
#endif
