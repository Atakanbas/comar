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
 * @file arduino_enc_i2c.cpp
 *
 * Arduino Encoder I2C Reader - Implementation
 */

#include "arduino_enc_i2c.h"

#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/i2c_spi_buses.h>

#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>

#ifdef __PX4_LINUX
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#endif

#define MODULE_NAME "arduino_enc_i2c"

ArduinoEncI2C::ArduinoEncI2C() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default)
{
}

ArduinoEncI2C::~ArduinoEncI2C()
{
	if (_i2c_fd >= 0) {
		close(_i2c_fd);
	}

	perf_free(_loop_perf);
	perf_free(_i2c_perf);
	perf_free(_timeout_perf);
}

bool ArduinoEncI2C::init()
{
	// Update parameters
	updateParams();

	// Open I2C device
	char dev_path[20];
	snprintf(dev_path, sizeof(dev_path), "/dev/i2c-%d", _param_i2c_bus.get());

	_i2c_fd = open(dev_path, O_RDWR);

	if (_i2c_fd < 0) {
		PX4_ERR("Failed to open I2C device %s", dev_path);
		return false;
	}

	_i2c_addr = (uint8_t)_param_i2c_addr.get();

	// Set I2C slave address
#ifdef __PX4_LINUX
	if (ioctl(_i2c_fd, I2C_SLAVE, _i2c_addr) < 0) {
		PX4_ERR("Failed to set I2C slave address 0x%02X", _i2c_addr);
		close(_i2c_fd);
		_i2c_fd = -1;
		return false;
	}
#endif

	PX4_INFO("Initialized on I2C bus %d, address 0x%02X", _param_i2c_bus.get(), _i2c_addr);

	// Schedule at 20 Hz
	ScheduleOnInterval(50_ms);

	return true;
}

bool ArduinoEncI2C::send_i2c_command(uint8_t cmd)
{
	int ret = write(_i2c_fd, &cmd, 1);
	if (ret != 1) {
		if (_param_debug.get()) {
			PX4_WARN("I2C command write failed: %d", ret);
		}
		return false;
	}
	// Small delay for Arduino to process
	px4_usleep(500);
	return true;
}

bool ArduinoEncI2C::read_payload16(Payload16 &payload)
{
	perf_begin(_i2c_perf);

	// Read exactly 16 bytes from Arduino
	int ret = read(_i2c_fd, &payload, sizeof(Payload16));

	perf_end(_i2c_perf);

	if (ret != sizeof(Payload16)) {
		if (_param_debug.get()) {
			PX4_WARN("I2C read failed: expected %zu bytes, got %d", sizeof(Payload16), ret);
		}
		return false;
	}

	// Validate CRC8
	uint8_t calc_crc = calculate_crc8((const uint8_t*)&payload, 13);
	if (calc_crc != payload.crc) {
		if (_param_debug.get()) {
			PX4_WARN("CRC mismatch: calc=0x%02X, recv=0x%02X", calc_crc, payload.crc);
		}
		return false;
	}

	return true;
}

uint8_t ArduinoEncI2C::calculate_crc8(const uint8_t *data, uint8_t len)
{
	// CRC-8 poly 0x31, MSB-first (matches Arduino)
	uint8_t crc = 0x00;
	for (uint8_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (uint8_t b = 0; b < 8; b++) {
			crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
		}
	}
	return crc;
}

bool ArduinoEncI2C::read_encoder_and_hall_data()
{
	// 1. Request ENC data
	if (!send_i2c_command(CMD_SELECT_ENC)) {
		return false;
	}

	Payload16 enc_payload;
	if (!read_payload16(enc_payload)) {
		return false;
	}

	// Validate magic byte
	if (enc_payload.magic != MAGIC_ENC) {
		if (_param_debug.get()) {
			PX4_WARN("Invalid ENC magic: 0x%02X", enc_payload.magic);
		}
		return false;
	}

	// 2. Request HALL data
	if (!send_i2c_command(CMD_SELECT_HALL)) {
		return false;
	}

	Payload16 hall_payload;
	if (!read_payload16(hall_payload)) {
		return false;
	}

	// Validate magic byte
	if (hall_payload.magic != MAGIC_HALL) {
		if (_param_debug.get()) {
			PX4_WARN("Invalid HALL magic: 0x%02X", hall_payload.magic);
		}
		return false;
	}

	// 3. Process ENC data (front motor - steering)
	// value1 = posCounts (with gear ratio)
	// value2 = velCountsPerSec
	// flags: bit0 = indexSeen

	int32_t enc_pos_counts = enc_payload.value1;
	int32_t enc_vel_cps = enc_payload.value2;
	bool index_seen = (enc_payload.flags & 0x01);

	// Calculate steering angle (degrees)
	// Arduino: COUNTS_PER_REV_OUTPUT = 4096 * 100 = 409,600 counts/rev (output shaft)
	int32_t counts_per_rev_motor = _param_enc_ppr.get() * 4;  // Quadrature x4
	int32_t counts_per_rev_output = counts_per_rev_motor * _param_gear_ratio.get();

	float output_revs = (counts_per_rev_output > 0) ? ((float)enc_pos_counts / (float)counts_per_rev_output) : 0.0f;
	float steering_angle_deg = output_revs * 360.0f;

	// 4. Process HALL data (rear wheel)
	// value1 = hallSteps
	// value2 = hallStepsPerSec
	// flags: bit0-2=hallState, bit3=dirFwd, bit4=dirRev

	int32_t hall_steps = hall_payload.value1;
	int32_t hall_steps_per_sec = hall_payload.value2;
	uint8_t hall_state = hall_payload.flags & 0x07;
	bool dir_fwd = (hall_payload.flags & 0x08);
	bool dir_rev = (hall_payload.flags & 0x10);

	// Calculate odometry from hall sensor
	int32_t steps_per_wheel_rev = _param_hall_spr.get();
	if (steps_per_wheel_rev <= 0) steps_per_wheel_rev = 260; // Safety default

	float wheel_revs = (float)hall_steps / (float)steps_per_wheel_rev;
	float wheel_circumference = 2.0f * M_PI_F * _param_rear_radius.get();
	float distance_m = wheel_revs * wheel_circumference;

	// Apply direction sign
	if (dir_rev) distance_m = -distance_m;

	// Calculate speed
	float wheel_revs_per_sec = (float)hall_steps_per_sec / (float)steps_per_wheel_rev;
	float speed_m_s = wheel_revs_per_sec * wheel_circumference;
	if (dir_rev) speed_m_s = -speed_m_s;

	// Clamp speed to max
	float max_speed = _param_max_speed.get();
	speed_m_s = math::constrain(speed_m_s, -max_speed, max_speed);

	// 5. Publish wheel_encoders
	wheel_encoders_s encoders{};
	encoders.timestamp = hrt_absolute_time();

	// Front wheel (steering) - index 1 (as per your GPIO system)
	encoders.wheel_angle[1] = math::radians(steering_angle_deg);
	encoders.wheel_speed_m_s[1] = 0.0f;  // Steering has no linear speed
	encoders.distance_m[1] = 0.0f;

	// Rear wheel (drive) - index 0
	encoders.wheel_speed_m_s[0] = speed_m_s;
	encoders.distance_m[0] = distance_m;
	encoders.wheel_angle[0] = 0.0f;  // Not relevant

	_wheel_encoders_pub.publish(encoders);

	_last_valid_time = hrt_absolute_time();

	// Debug output
	if (_param_debug.get()) {
		PX4_INFO("FRONT: %.2f° (idx:%d) | REAR: %.3f m/s, %.2f m (hall:%ld, dir:%s)",
			 (double)steering_angle_deg, index_seen ? 1 : 0,
			 (double)speed_m_s, (double)distance_m,
			 (long)hall_steps, dir_fwd ? "FWD" : (dir_rev ? "REV" : "UNK"));
	}

	return true;
}

void ArduinoEncI2C::Run()
{
	perf_begin(_loop_perf);

	// Check for parameter updates
	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		updateParams();
	}

	// Read both ENC and HALL data from Arduino
	if (read_encoder_and_hall_data()) {
		// Data successfully read and published
		_last_valid_time = hrt_absolute_time();
	} else {
		// I2C read failed - check timeout
		if (_last_valid_time > 0 && hrt_elapsed_time(&_last_valid_time) > (hrt_abstime)(_param_timeout_ms.get() * 1000)) {
			perf_count(_timeout_perf);
			if (_param_debug.get()) {
				PX4_WARN("Arduino I2C timeout");
			}
		}
	}

	perf_end(_loop_perf);
}

int ArduinoEncI2C::print_status()
{
	PX4_INFO("Running");
	PX4_INFO("I2C bus: %d, address: 0x%02X (42 decimal = 0x2A)", _param_i2c_bus.get(), _i2c_addr);
	PX4_INFO("Front encoder: PPR=%d, Gear ratio=%d", _param_enc_ppr.get(), _param_gear_ratio.get());
	PX4_INFO("Rear hall: Steps/rev=%d, Wheel radius=%.3f m", _param_hall_spr.get(), (double)_param_rear_radius.get());

	if (_last_valid_time > 0) {
		hrt_abstime elapsed = hrt_elapsed_time(&_last_valid_time);
		PX4_INFO("Last valid data: %llu ms ago", elapsed / 1000);
	} else {
		PX4_INFO("No valid data received yet");
	}

	perf_print_counter(_loop_perf);
	perf_print_counter(_i2c_perf);
	perf_print_counter(_timeout_perf);

	return 0;
}

int ArduinoEncI2C::task_spawn(int argc, char *argv[])
{
	ArduinoEncI2C *instance = new ArduinoEncI2C();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}
	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int ArduinoEncI2C::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int ArduinoEncI2C::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Arduino Encoder I2C Reader

Reads encoder data from Arduino slave device via I2C and publishes to wheel_encoders topic.

The Arduino provides:
- Front encoder: Steering angle (relative to home position, ±45°)
- Rear encoder: Drive speed and distance

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("arduino_enc_i2c", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int arduino_enc_i2c_main(int argc, char *argv[])
{
	return ArduinoEncI2C::main(argc, argv);
}
