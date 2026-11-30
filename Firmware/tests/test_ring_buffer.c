#include "unity.h"
#include "tests.h"
#include "ring_buffer.h"

static void test_rejects_non_power_of_two(void) {
    uint8_t mem[12];
    RingBuf_t rb;
    TEST_ASSERT_FALSE(RingBuf_Init(&rb, mem, 12U));
    TEST_ASSERT_FALSE(RingBuf_Init(&rb, mem, 0U));
    TEST_ASSERT_TRUE(RingBuf_Init(&rb, mem, 8U));
}

static void test_fifo_order_and_full_empty(void) {
    uint8_t mem[4];
    RingBuf_t rb;
    uint8_t b = 0U;
    TEST_ASSERT_TRUE(RingBuf_Init(&rb, mem, 4U));
    TEST_ASSERT_FALSE(RingBuf_Get(&rb, &b));
    for (uint8_t i = 1U; i <= 4U; i++) {
        TEST_ASSERT_TRUE(RingBuf_Put(&rb, i));
    }
    TEST_ASSERT_FALSE(RingBuf_Put(&rb, 5U)); /* full */
    TEST_ASSERT_EQUAL_UINT16(4U, RingBuf_Count(&rb));
    for (uint8_t i = 1U; i <= 4U; i++) {
        TEST_ASSERT_TRUE(RingBuf_Get(&rb, &b));
        TEST_ASSERT_EQUAL_UINT8(i, b);
    }
    TEST_ASSERT_FALSE(RingBuf_Get(&rb, &b));
}

static void test_index_wraparound(void) {
    uint8_t mem[8];
    RingBuf_t rb;
    uint8_t b = 0U;
    TEST_ASSERT_TRUE(RingBuf_Init(&rb, mem, 8U));
    rb.head = 65533U; /* force the free-running indices to wrap */
    rb.tail = 65533U;
    for (uint8_t i = 0U; i < 6U; i++) {
        TEST_ASSERT_TRUE(RingBuf_Put(&rb, i));
    }
    TEST_ASSERT_EQUAL_UINT16(6U, RingBuf_Count(&rb));
    for (uint8_t i = 0U; i < 6U; i++) {
        TEST_ASSERT_TRUE(RingBuf_Get(&rb, &b));
        TEST_ASSERT_EQUAL_UINT8(i, b);
    }
    TEST_ASSERT_EQUAL_UINT16(0U, RingBuf_Count(&rb));
}

void run_ring_buffer_tests(void) {
    RUN_TEST(test_rejects_non_power_of_two);
    RUN_TEST(test_fifo_order_and_full_empty);
    RUN_TEST(test_index_wraparound);
}
