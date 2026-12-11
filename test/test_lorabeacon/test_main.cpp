#include "MeshTypes.h"
#include "TestUtil.h"
#include "modules/lorabeacon/lb_core.h"
#include <unity.h>

void test_lb_constants()
{
    TEST_ASSERT_EQUAL_INT(300, LB_PORTNUM);
    TEST_ASSERT_EQUAL_INT(22, LB_MAX_TX_POWER_DBM);
}

void test_lb_clamp_tx_power()
{
    TEST_ASSERT_EQUAL_INT(0, lb_clamp_tx_power(-5));
    TEST_ASSERT_EQUAL_INT(0, lb_clamp_tx_power(0));
    TEST_ASSERT_EQUAL_INT(15, lb_clamp_tx_power(15));
    TEST_ASSERT_EQUAL_INT(22, lb_clamp_tx_power(22));
    TEST_ASSERT_EQUAL_INT(22, lb_clamp_tx_power(30));
}

void setUp(void) {}
void tearDown(void) {}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_lb_constants);
    RUN_TEST(test_lb_clamp_tx_power);
    exit(UNITY_END());
}

void loop() {}
