/****************************************************************************
 *
 *   Copyright (c) 2026 Oliver Clarke - olivercclarke1714@gmail.com . All rights reserved.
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

#include <lib/mathlib/mathlib.h>
#include <matrix/math.hpp>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <px4_platform_common/log.h>
#include <drivers/drv_hrt.h>
#include <uORB/Subscription.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/rc_channels.h>
#include <uORB/topics/manual_control_setpoint.h> //for testing, can be removed later
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/flip_status.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/estimator_status_flags.h>
// Note: Depending on your exact PX4 branch version, the path may alternatively be:


class FlipManager : public ModuleBase,
		    public ModuleParams,
		    public px4::WorkItem
{
public:
	static Descriptor desc;

	FlipManager();
	~FlipManager() override = default;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

private:
	void Run() override;

	void check_trigger(const vehicle_status_s &vehicle_status);
	void trigger_flip(const vehicle_status_s &vehicle_status);
	void send_mode_command(uint8_t mode);
	void flip_state_machine(bool in_acro);
	uint8_t nav_state_to_custom_mode(uint8_t nav_state);
	void start_flip(uint8_t direction = 3) { _flip_requested = true; _flip_direction = static_cast<FlipDirection>(direction); }
	bool init();
	void abort_flip();

	struct FlipAxis {
		float roll;
		float pitch;
	};

	FlipAxis get_flip_axis();

	enum class ManagerState : uint8_t {
		IDLE,
		SWITCHING_TO_ACRO,      // commanded acro, waiting for confirmation
		FLIP_INITIAL,
		FLIP_TRANSITION,
		FLIP_RECOVERY,
		RESTORE_FLIGHT
	};

	enum class FlipDirection : uint8_t {
		FORWARD	= 1,
		FORWARD_RIGHT,
		RIGHT,
		BACK_RIGHT,
		BACK,
		BACK_LEFT,
		LEFT,
		FORWARD_LEFT
	};

	ManagerState _manager_state{ManagerState::IDLE};
	FlipDirection _flip_direction{FlipDirection::RIGHT};

	bool _flip_requested{false};
	bool _button_was_pressed{false};
   	hrt_abstime _mode_switch_start_time{0};

	float	_initial_altitude{0.0f};
	float	_final_altitude{0.0f};
	float	_last_channel_value{0.0f};
	float	_total_rotation_rad{0.0f};
	hrt_abstime _restore_start_time{0};
	uint8_t	_pre_flip_mode{UINT8_MAX};
	FlipAxis _flip_axis;
	hrt_abstime _last_run_timestamp{0};
	hrt_abstime _last_flip_end_time{0};
	hrt_abstime _flip_start_time{0};

	uORB::Subscription _rc_channels_sub{ORB_ID(rc_channels)};
	uORB::Subscription _estimator_status_flags_sub{ORB_ID(estimator_status_flags)};
	uORB::Subscription _manual_control_sp_sub{ORB_ID(manual_control_setpoint)}; //for testing, can be removed later
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _control_mode_sub{ORB_ID(vehicle_control_mode)};
	//uORB::Subscription _vehicle_thrust_setpoint_sub{ORB_ID(vehicle_thrust_setpoint)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};

	uORB::SubscriptionCallbackWorkItem _angular_velocity_sub{this, ORB_ID(vehicle_angular_velocity)};

	uORB::Publication<flip_status_s> _flip_status_pub{ORB_ID(flip_status)};
	uORB::Publication<vehicle_rates_setpoint_s> _rates_setpoint_pub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Publication<vehicle_command_s> _vehicle_command_pub{ORB_ID(vehicle_command)};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::FLIP_EN>)		_param_flip_en,
		(ParamInt<px4::params::FLIP_RC_CHAN>)		_param_flip_rc_chan,
		(ParamInt<px4::params::FLIP_DIR_DEFAULT>)	_param_flip_direction_default,
		(ParamFloat<px4::params::FLIP_THR_INIT>)	_param_flip_throttle_initial, // Note: Throttle values are typically negative in the body frame convention used by PX4, so we negate the parameter here for easier tuning (positive values in the param will correspond to positive throttle during the flip)
		(ParamFloat<px4::params::FLIP_THR_TRANS>)	_param_flip_throttle_transition,
		(ParamFloat<px4::params::FLIP_THR_REC>)		_param_flip_throttle_recovery,
		(ParamFloat<px4::params::FLIP_RATE>)		_param_flip_rate,
		(ParamFloat<px4::params::FLIP_ANG_INIT>)	_param_flip_angle_initial_deg, // Need be converted to radians
		(ParamFloat<px4::params::FLIP_ANG_TRANS>)	_param_flip_angle_transition_deg,
		(ParamFloat<px4::params::FLIP_ANG_REC>)		_param_flip_angle_recovery_deg,
		(ParamInt<px4::params::FLIP_RESTORE_MS>)		_restore_duration_us,
		(ParamFloat<px4::params::FLIP_ANG_STOP>) _param_flip_angle_stop_deg
	)
};
