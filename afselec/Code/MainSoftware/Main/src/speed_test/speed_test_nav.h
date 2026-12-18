/**
 * speed_test_nav.h - The navigation calculations inside the speed test (RUN_SPEED_TEST_NAV).
 *
 * The nav task's calculations on every snapshot, with its own filter / state machine / roll
 * controller (the real ones start fresh afterwards). Nothing is moved: the roll control output is
 * computed and thrown away. Results go into g_stats.
 */
#pragma once
#include <stdint.h>

struct Sample;

/** One snapshot through the navigation calculations (mirrors navFeed() and the nav task's loop in nav/loop.cpp). */
void speedNavStep(const Sample& s, uint8_t fresh, uint64_t now);
