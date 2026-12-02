/****************************************************************************
 *
 *   Copyright (C) 2023 PX4 Development Team. All rights reserved.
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
#include <string>
#include "ModeManagement.hpp"

static bool modeValid(uint8_t mode)
{
	return mode >= Modes::FIRST_EXTERNAL_NAV_STATE && mode <= Modes::LAST_EXTERNAL_NAV_STATE;
}

static int32_t readHash(int idx)
{
	char buffer[20];
	snprintf(buffer, sizeof(buffer), "COM_MODE%u_HASH", idx);
	param_t param = param_find(buffer);
	int32_t value{};
	param_get(param, &value);
	return value;
}

TEST(ModeManagementTest, Hashes)
{
	param_control_autosave(false);

	// Reset parameters
	for (int i = 0; i < Modes::MAX_NUM; ++i) {
		char buffer[20];
		snprintf(buffer, sizeof(buffer), "COM_MODE%u_HASH", i);
		param_t param = param_find(buffer);
		param_reset(param);
	}

	// Add full set of modes, which stores the hashes
	Modes modes;
	Modes::Mode mode;

	for (int i = 0; i < Modes::MAX_NUM; ++i) {
		snprintf(mode.name, sizeof(mode.name), "mode %i", i);
		EXPECT_EQ(modes.addExternalMode(mode), Modes::FIRST_EXTERNAL_NAV_STATE + i);
		EXPECT_EQ(readHash(i), events::util::hash_32_fnv1a_const(mode.name));
	}

	EXPECT_FALSE(modes.hasFreeExternalModes());

	// Remove all modes, except last
	for (int i = 0; i < Modes::MAX_NUM - 1; ++i) {
		snprintf(mode.name, sizeof(mode.name), "mode %i", i);
		EXPECT_TRUE(modes.removeExternalMode(Modes::FIRST_EXTERNAL_NAV_STATE + i, mode.name));
	}

	// Add some mode, ensure it gets the same index
	const int mode_to_add_idx = 3;
	snprintf(mode.name, sizeof(mode.name), "mode %i", mode_to_add_idx);
	EXPECT_EQ(modes.addExternalMode(mode), Modes::FIRST_EXTERNAL_NAV_STATE + mode_to_add_idx);

	// Try to add another one with the same name: should succeed, with the hash of the added index reset
	uint8_t added_mode_nav_state = modes.addExternalMode(mode);
	EXPECT_EQ(readHash(added_mode_nav_state - Modes::FIRST_EXTERNAL_NAV_STATE), 0);

	// 3 Modes are used now. Add N-3 new ones which must overwrite previous hashes
	for (int i = 0; i < Modes::MAX_NUM - 3; ++i) {
		snprintf(mode.name, sizeof(mode.name), "new mode %i", i);
		added_mode_nav_state = modes.addExternalMode(mode);
		EXPECT_TRUE(modeValid(added_mode_nav_state));
		EXPECT_EQ(readHash(added_mode_nav_state - Modes::FIRST_EXTERNAL_NAV_STATE),
			  events::util::hash_32_fnv1a_const(mode.name));
	}

	EXPECT_FALSE(modes.hasFreeExternalModes());
}

TEST(ModeManagementTest, UnterminatedNameIsTruncated)
{
	// Name buffer as it can arrive from an external component: all bytes set, no terminator.
	// Surround it with non-zero bytes so that an over-read would not find a terminator by chance.
	struct {
		char name[sizeof(Modes::Mode::name)];
		char guard[8];
	} source;
	memset(&source, 'x', sizeof(source));
	memset(source.name, 'A', sizeof(source.name));

	Modes::Mode mode;
	memset(mode.name, 'y', sizeof(mode.name));
	mode.setName(source.name);

	EXPECT_EQ(mode.name[sizeof(mode.name) - 1], '\0');
	EXPECT_EQ(strnlen(mode.name, sizeof(mode.name)), sizeof(mode.name) - 1);
	EXPECT_EQ(std::string(mode.name, strnlen(mode.name, sizeof(mode.name))), std::string(sizeof(mode.name) - 1, 'A'));

	// Shorter names are stored unchanged
	mode.setName("short");
	EXPECT_STREQ(mode.name, "short");
}

#ifndef CONSTRAINED_FLASH
TEST(ModeManagementTest, RegistrationWithUnterminatedName)
{
	param_control_autosave(false);

	for (int i = 0; i < Modes::MAX_NUM; ++i) {
		char buffer[20];
		snprintf(buffer, sizeof(buffer), "COM_MODE%u_HASH", i);
		param_reset(param_find(buffer));
	}

	ExternalChecks external_checks;
	external_checks.setExternalNavStates(Modes::FIRST_EXTERNAL_NAV_STATE, Modes::LAST_EXTERNAL_NAV_STATE);
	ModeManagement mode_management(external_checks);

	uORB::Subscription reply_sub{ORB_ID(register_ext_component_reply)};
	uORB::Publication<register_ext_component_request_s> request_pub{ORB_ID(register_ext_component_request)};

	// Register a mode whose name fills all 25 characters, without terminator
	register_ext_component_request_s request{};
	request.timestamp = hrt_absolute_time();
	request.request_id = 1234;
	memset(request.name, 'B', sizeof(request.name));
	request.px4_ros2_api_version = register_ext_component_request_s::LATEST_PX4_ROS2_API_VERSION;
	request.register_arming_check = true;
	request.register_mode = true;
	ASSERT_TRUE(request_pub.publish(request));

	ModeManagement::UpdateRequest update_request{};
	mode_management.update(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false, false,
			       vehicle_status_s::NAVIGATION_STATE_MANUAL, update_request);

	register_ext_component_reply_s reply{};
	ASSERT_TRUE(reply_sub.update(&reply));
	EXPECT_TRUE(reply.success);
	EXPECT_EQ(reply.request_id, request.request_id);
	ASSERT_TRUE(modeValid(reply.mode_id));

	// The stored hash is computed from the stored name, so it must match the name truncated to 24 characters
	const std::string truncated_name(sizeof(request.name) - 1, 'B');
	EXPECT_EQ(readHash(reply.mode_id - Modes::FIRST_EXTERNAL_NAV_STATE),
		  (int32_t)events::util::hash_32_fnv1a_const(truncated_name.c_str()));

	// The name echoed in the reply is terminated as well
	EXPECT_EQ(reply.name[sizeof(reply.name) - 1], '\0');
}
#endif // CONSTRAINED_FLASH

TEST(ModeManagementTest, VtolFixedwingSetpointRegistration)
{
	using mode_util::SetpointType;
	using mode_util::SetpointTypeResult;

	// A plain (non-VTOL) rotary wing cannot register the fixed-wing setpoint type.
	EXPECT_EQ(mode_util::isSetpointTypeValid(SetpointType::FixedwingLateralLongitudinal,
			vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false),
		  SetpointTypeResult::Unsupported);

	// A VTOL currently in multicopter form must still be able to register it, so it
	// can command its own first transition to fixed-wing from an external mode.
	EXPECT_EQ(mode_util::isSetpointTypeValid(SetpointType::FixedwingLateralLongitudinal,
			vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, true),
		  SetpointTypeResult::Success);

	// Already fixed-wing: valid regardless of is_vtol.
	EXPECT_EQ(mode_util::isSetpointTypeValid(SetpointType::FixedwingLateralLongitudinal,
			vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false),
		  SetpointTypeResult::Success);
}
