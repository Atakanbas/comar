/****************************************************************************
 *
 *   Copyright (c) 2024 PX4 Development Team. All rights reserved.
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

/**
 * @file arduino_enc_i2c.h
 *
 * Arduino Encoder I2C Reader - Reads encoder data from Arduino via I2C
 *
 * This module reads encoder data from an Arduino slave device via I2C.
 * The Arduino provides:
 * - Front encoder: Steering angle (relative to home position)
 * - Rear encoder: Drive speed and distance
 */

#pragma once

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <drivers/drv_hrt.h>
#include <drivers/device/i2c.h>
#include <lib/perf/perf_counter.h>
#include <lib/mathlib/mathlib.h>

#include <uORB/Publication.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/wheel_encoders.h>
#include <uORB/topics/parameter_update.h>

using namespace time_literals;

extern "C" __EXPORT int arduino_enc_i2c_main(int argc, char *argv[]);

/**
 * Arduino Payload16 - EXACTLY matches Arduino code (16 bytes)
 */
struct Payload16 {
	int32_t  value1;      // 0-3: ENC=posCounts, HALL=hallSteps
	int32_t  value2;      // 4-7: ENC=velCps, HALL=hallStepsPerSec
	uint32_t timeMs;      // 8-11: Arduino millis()
	uint8_t  flags;       // 12: status/direction flags
	uint8_t  magic;       // 13: 0xA5=ENC, 0x5A=HALL
	uint8_t  seq;         // 14: sequence number
	uint8_t  crc;         // 15: CRC-8 poly 0x31
} __attribute__((packed));

// Arduino I2C commands
#define CMD_SELECT_ENC   0x10
#define CMD_SELECT_HALL  0x11
#define CMD_RESET_ENC    0x20
#define CMD_RESET_HALL   0x21

// Magic bytes
#define MAGIC_ENC  0xA5
#define MAGIC_HALL 0x5A

class ArduinoEncI2C : public ModuleBase<ArduinoEncI2C>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	ArduinoEncI2C();
	~ArduinoEncI2C() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

	int print_status() override;

private:
	void Run() override;

	/**
	 * Send I2C command to Arduino
	 */
	bool send_i2c_command(uint8_t cmd);

	/**
	 * Read Payload16 from Arduino via I2C
	 */
	bool read_payload16(Payload16 &payload);

	/**
	 * Validate CRC8 (poly 0x31, MSB-first)
	 */
	uint8_t calculate_crc8(const uint8_t *data, uint8_t len);

	/**
	 * Read both ENC and HALL data
	 */
	bool read_encoder_and_hall_data();

	// I2C device
	int _i2c_fd{-1};
	uint8_t _i2c_addr{0x10};

	// Publications
	uORB::Publication<wheel_encoders_s> _wheel_encoders_pub{ORB_ID(wheel_encoders)};

	// Subscriptions
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// Parameters
	DEFINE_PARAMETERS(
		(ParamInt<px4::params::AENC_I2C_BUS>) _param_i2c_bus,
		(ParamInt<px4::params::AENC_I2C_ADDR>) _param_i2c_addr,
		(ParamInt<px4::params::AENC_ENC_PPR>) _param_enc_ppr,
		(ParamInt<px4::params::AENC_GEAR_RATIO>) _param_gear_ratio,
		(ParamInt<px4::params::AENC_HALL_SPR>) _param_hall_spr,
		(ParamFloat<px4::params::AENC_REAR_RAD>) _param_rear_radius,
		(ParamFloat<px4::params::AENC_MAX_SPEED>) _param_max_speed,
		(ParamInt<px4::params::AENC_TIMEOUT_MS>) _param_timeout_ms,
		(ParamInt<px4::params::AENC_DEBUG>) _param_debug
	)

	// State
	hrt_abstime _last_valid_time{0};

	// ENC data
	int32_t _last_enc_pos{0};
	hrt_abstime _last_enc_time{0};
	uint8_t _last_enc_seq{0};

	// HALL data
	int32_t _last_hall_steps{0};
	hrt_abstime _last_hall_time{0};
	uint8_t _last_hall_seq{0};
	float _total_distance_m{0.0f};

	// Performance counters
	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _i2c_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": i2c")};
	perf_counter_t _timeout_perf{perf_alloc(PC_COUNT, MODULE_NAME": timeout")};
};
