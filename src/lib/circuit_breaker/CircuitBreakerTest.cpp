/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include <gtest/gtest.h>

#include <px4_platform_common/defines.h>
#include <lib/parameters/param.h>

#include "circuit_breaker.h"

struct Breaker {
	const char *name;
	int32_t key;
};

static constexpr Breaker BREAKERS[] = {
	{"CBRK_BUZZER", CBRK_BUZZER_KEY},
	{"CBRK_SUPPLY_CHK", CBRK_SUPPLY_CHK_KEY},
	{"CBRK_IO_SAFETY", CBRK_IO_SAFETY_KEY},
	{"CBRK_FLIGHTTERM", CBRK_FLIGHTTERM_KEY},
	{"CBRK_USB_CHK", CBRK_USB_CHK_KEY},
	{"CBRK_VTOLARMING", CBRK_VTOLARMING_KEY},
	{"CBRK_UAVCAN_FW", CBRK_UAVCAN_FW_KEY},
};

class CircuitBreakerTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();
	}

	void TearDown() override
	{
		param_reset_all();
	}

	static void setBreaker(const char *name, int32_t value)
	{
		const param_t param = param_find(name);
		ASSERT_NE(PARAM_INVALID, param) << name;
		ASSERT_EQ(0, param_set(param, &value)) << name;
	}
};

TEST_F(CircuitBreakerTest, disabledAtZeroDefault)
{
	// GIVEN: the breakers whose parameter default is 0
	static constexpr Breaker ZERO_DEFAULT_BREAKERS[] = {
		{"CBRK_BUZZER", CBRK_BUZZER_KEY},
		{"CBRK_SUPPLY_CHK", CBRK_SUPPLY_CHK_KEY},
		{"CBRK_VTOLARMING", CBRK_VTOLARMING_KEY},
		{"CBRK_UAVCAN_FW", CBRK_UAVCAN_FW_KEY},
	};

	for (const Breaker &breaker : ZERO_DEFAULT_BREAKERS) {
		// WHEN: the parameter is left untouched
		int32_t value = -1;
		ASSERT_EQ(0, param_get(param_find(breaker.name), &value)) << breaker.name;
		ASSERT_EQ(0, value) << breaker.name;

		// THEN: the breaker is not engaged
		EXPECT_FALSE(circuit_breaker_enabled(breaker.name, breaker.key)) << breaker.name;
	}
}

TEST_F(CircuitBreakerTest, disabledWhenSetToZero)
{
	for (const Breaker &breaker : BREAKERS) {
		// WHEN: the parameter is explicitly 0, whatever its default is
		setBreaker(breaker.name, 0);

		// THEN: the breaker is not engaged
		EXPECT_FALSE(circuit_breaker_enabled(breaker.name, breaker.key)) << breaker.name;
	}
}

TEST_F(CircuitBreakerTest, enabledWithMatchingKey)
{
	for (const Breaker &breaker : BREAKERS) {
		// WHEN: the parameter holds the breaker's own key
		setBreaker(breaker.name, breaker.key);

		// THEN: the breaker is engaged
		EXPECT_TRUE(circuit_breaker_enabled(breaker.name, breaker.key)) << breaker.name;
	}
}

TEST_F(CircuitBreakerTest, disabledWithOtherNonZeroValue)
{
	for (const Breaker &breaker : BREAKERS) {
		// WHEN: the parameter holds values next to the key
		for (const int32_t value : {1, breaker.key - 1, breaker.key + 1, -breaker.key}) {
			setBreaker(breaker.name, value);

			// THEN: the breaker is not engaged
			EXPECT_FALSE(circuit_breaker_enabled(breaker.name, breaker.key)) << breaker.name << " = " << value;
		}
	}
}

TEST_F(CircuitBreakerTest, disabledWithOtherBreakersKey)
{
	for (const Breaker &breaker : BREAKERS) {
		for (const Breaker &other : BREAKERS) {
			if (other.key == breaker.key) {
				continue;
			}

			// WHEN: the parameter holds another breaker's key
			setBreaker(breaker.name, other.key);

			// THEN: the breaker is not engaged
			EXPECT_FALSE(circuit_breaker_enabled(breaker.name, breaker.key))
					<< breaker.name << " = " << other.name << " key";
		}
	}
}

TEST_F(CircuitBreakerTest, disabledWhenCallerPassesOtherKey)
{
	for (const Breaker &breaker : BREAKERS) {
		// GIVEN: the parameter holds the breaker's own key
		setBreaker(breaker.name, breaker.key);

		for (const Breaker &other : BREAKERS) {
			if (other.key == breaker.key) {
				continue;
			}

			// THEN: asking with another breaker's key does not report it engaged
			EXPECT_FALSE(circuit_breaker_enabled(breaker.name, other.key))
					<< breaker.name << " asked with " << other.name << " key";
		}
	}
}

TEST_F(CircuitBreakerTest, disabledForUnknownParameter)
{
	// GIVEN: a name that is not a parameter
	const char *unknown = "CBRK_NOT_A_PARAM";
	ASSERT_EQ(PARAM_INVALID, param_find(unknown));

	// THEN: no key engages it, including the lookup's initial value
	EXPECT_FALSE(circuit_breaker_enabled(unknown, CBRK_SUPPLY_CHK_KEY));
	EXPECT_FALSE(circuit_breaker_enabled(unknown, 0));
	EXPECT_FALSE(circuit_breaker_enabled(unknown, -1));
}
