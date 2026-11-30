#include "unity.h"
#include "tests.h"

void setUp(void) {
}
void tearDown(void) {
}

int main(void) {
    UNITY_BEGIN();
    run_line_algo_tests();
    run_pid_tests();
    run_cmd_tests();
    run_ring_buffer_tests();
    run_scheduler_tests();
    run_debounce_tests();
    run_color_algo_tests();
    run_mission_tests();
    return UNITY_END();
}
