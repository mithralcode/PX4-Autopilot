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

#include "flip_manager.hpp"

ModuleBase::Descriptor FlipManager::desc{task_spawn, custom_command, print_usage};

static constexpr uint8_t PX4_CUSTOM_MAIN_MODE_ACRO{5};
static constexpr uint8_t PX4_CUSTOM_MAIN_MODE_POSITION{3};
static constexpr uint8_t PX4_CUSTOM_MAIN_MODE_ALTCTL{2};
static constexpr uint8_t PX4_CUSTOM_MAIN_MODE_STABILIZED{7};
static constexpr uint8_t PX4_CUSTOM_MAIN_MODE_OFFBOARD{6}; // MAYBE - DEPENDS ON STABILITY
static constexpr hrt_abstime FLIP_TIMEOUT_US = 2'000'000; // 2 seconds

FlipManager::FlipManager() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl)
{
	updateParams();
	_flip_status_pub.advertise();  //UPDATE THESE
	_rates_setpoint_pub.advertise();
	_vehicle_command_pub.advertise();

	// start_flip(_param_flip_direction_default.get());
	_flip_axis = get_flip_axis();
}

bool FlipManager::init()
{
	if (!_angular_velocity_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void FlipManager::abort_flip()
{
	uint8_t return_mode = _pre_flip_mode;

	PX4_ERR("[FlipManager] Aborting flip");

	if (return_mode == UINT8_MAX) {
		PX4_ERR("[FlipManager] Invalid pre-flip mode, defaulting to POSITION");
		return_mode = PX4_CUSTOM_MAIN_MODE_POSITION;
	}


	if (_manager_state != ManagerState::IDLE) {
		send_mode_command(return_mode);
	}
	_manager_state = ManagerState::IDLE;
	_flip_requested = false;
	_total_rotation_rad = 0.0f;
	_flip_start_time = 0;
	_flip_direction = static_cast<FlipDirection>(_param_flip_direction_default.get());
	_flip_axis = get_flip_axis();

}

void FlipManager::check_trigger(const vehicle_status_s &vehicle_status)
{
	if (hrt_elapsed_time(&_last_flip_end_time) < 500000) {  // .5 second cooldown
        	PX4_WARN("[FlipManager] Flip cooldown active, ignoring trigger");
        	return;
	}

	estimator_status_flags_s estimator_status{};
	_estimator_status_flags_sub.copy(&estimator_status);

	if (!estimator_status.cs_tilt_align) {
		PX4_WARN("[FlipManager] Refusing flip: attitude estimate unhealthy");
		return;
	}

	vehicle_angular_velocity_s angular_velocity{};

	if (!_angular_velocity_sub.copy(&angular_velocity)) {
		PX4_WARN("[FlipManager] Refusing flip: angular estimate unhealthy");
		return;
	}

        // flip console trigger
        if (_flip_requested) {
                _flip_requested = false;
                trigger_flip(vehicle_status);
                return;
        }

        // temp joystick trigger
        // if (_manual_control_sp_sub.updated()) {
        //         manual_control_setpoint_s manual_sp{};
        //         _manual_control_sp_sub.copy(&manual_sp);

        //         bool pressed = (manual_sp.buttons & (1 << 0));
        //         bool rising_edge = pressed && !_button_was_pressed;
        //         _button_was_pressed = pressed;

        //         if (rising_edge) {
	// 		_flip_direction = static_cast<FlipDirection>(_param_flip_direction_default.get());
        //                 trigger_flip(vehicle_status);
        //         }
        // }

	// RC trigger
	if (_rc_channels_sub.updated()) {
		rc_channels_s rc{};
		_rc_channels_sub.copy(&rc);

		int ch = _param_flip_rc_chan.get();

		if (ch > 0) {
			float val = rc.channels[ch - 1];
			bool rising_edge = (_last_channel_value < 0.5f) && (val > 0.5f);

			// STRICT SAFETY ENFORCEMENT: Ignore rising edge button inputs if drone is disarmed
			if (rising_edge && _manager_state == ManagerState::IDLE) {
				_flip_direction = static_cast<FlipDirection>(_param_flip_direction_default.get());
                        	trigger_flip(vehicle_status);
			}

			_last_channel_value = val;
		}
	}
}

void FlipManager::trigger_flip(const vehicle_status_s &vehicle_status)
{
        // save current mode before doing anything
        _pre_flip_mode = nav_state_to_custom_mode(vehicle_status.nav_state);

        if (_pre_flip_mode == UINT8_MAX) {
                PX4_ERR("[FlipManager] Unsupported mode for flip, aborting");
                return;
        }
	else if (_pre_flip_mode == PX4_CUSTOM_MAIN_MODE_ACRO) {
                PX4_INFO("[FlipManager] Already in ACRO mode, skipping mode switch...");
		_manager_state = ManagerState::SWITCHING_TO_ACRO;
        }
	else {
		PX4_INFO("[FlipManager] Flip triggered, switching to ACRO");
        	_manager_state = ManagerState::SWITCHING_TO_ACRO;
       		send_mode_command(PX4_CUSTOM_MAIN_MODE_ACRO);
	}
}



FlipManager::FlipAxis FlipManager::get_flip_axis()
{
    	constexpr float DIAG = 0.70710678f; // 1 / sqrt(2)

	FlipAxis axis{0.0f, 0.0f};

	switch (_flip_direction) {
	case FlipDirection::FORWARD:
		axis.pitch = 1.0f;
		break;

	case FlipDirection::FORWARD_RIGHT:
		axis.roll  =  DIAG;
		axis.pitch =  DIAG;
		break;

	case FlipDirection::RIGHT:
		axis.roll = 1.0f;
		break;

	case FlipDirection::BACK_RIGHT:
		axis.roll  =  DIAG;
		axis.pitch = -DIAG;
		break;

	case FlipDirection::BACK:
		axis.pitch = -1.0f;
		break;

	case FlipDirection::BACK_LEFT:
		axis.roll  = -DIAG;
		axis.pitch = -DIAG;
		break;

	case FlipDirection::LEFT:
		axis.roll = -1.0f;
		break;

	case FlipDirection::FORWARD_LEFT:
		axis.roll  = -DIAG;
		axis.pitch =  DIAG;
		break;
	}

	return axis;
}

uint8_t FlipManager::nav_state_to_custom_mode(uint8_t nav_state) {

	switch (nav_state) {
	case vehicle_status_s::NAVIGATION_STATE_ACRO:
		return PX4_CUSTOM_MAIN_MODE_ACRO;

	case vehicle_status_s::NAVIGATION_STATE_POSCTL:
		return PX4_CUSTOM_MAIN_MODE_POSITION;

	case vehicle_status_s::NAVIGATION_STATE_ALTCTL:
	 	return PX4_CUSTOM_MAIN_MODE_ALTCTL;

	case vehicle_status_s::NAVIGATION_STATE_STAB:
		return PX4_CUSTOM_MAIN_MODE_STABILIZED;

	case vehicle_status_s::NAVIGATION_STATE_OFFBOARD:
		return PX4_CUSTOM_MAIN_MODE_OFFBOARD;

	default:
		return UINT8_MAX; // Unsupported navigation state
	}
}

void FlipManager::send_mode_command(uint8_t mode)
{
	const char* mode_name = "UNKNOWN";
        switch (mode) {
            case PX4_CUSTOM_MAIN_MODE_ACRO:  mode_name = "ACRO";		break;
            case PX4_CUSTOM_MAIN_MODE_POSITION:  mode_name = "POSITION";  	break;
            case PX4_CUSTOM_MAIN_MODE_ALTCTL:  mode_name = "ALTITUDE";		break;
            case PX4_CUSTOM_MAIN_MODE_STABILIZED:  mode_name = "STABILIZED";	break;
            case PX4_CUSTOM_MAIN_MODE_OFFBOARD:  mode_name = "OFFBOARD";	break;
        }

        vehicle_command_s cmd{};
        cmd.timestamp        = hrt_absolute_time();
        cmd.command          = vehicle_command_s::VEHICLE_CMD_DO_SET_MODE;
        cmd.target_system    = 1;
        cmd.target_component = 1;
        cmd.param1           = 1.0f;
        cmd.param2           = static_cast<float>(mode);

	if (mode == PX4_CUSTOM_MAIN_MODE_ACRO) {
        	_mode_switch_start_time = hrt_absolute_time();  // start timer
	}

	_vehicle_command_pub.publish(cmd);
        PX4_INFO("[FlipManager] Mode command sent: %s", mode_name);
}

void FlipManager::Run()
{
        if (should_exit()) {
                _angular_velocity_sub.unregisterCallback();
                exit_and_cleanup(desc);
                return;
        }

	if (!_param_flip_en.get() && _manager_state == ManagerState::IDLE) {
		return;
	}

        //  Check if parameters have changed
        if (_parameter_update_sub.updated()) {
		// clear update
                parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

                updateParams();
        }

	vehicle_status_s vehicle_status{};
        _vehicle_status_sub.copy(&vehicle_status);

	manual_control_setpoint_s manual{};
	_manual_control_sp_sub.copy(&manual);

	const bool armed =
  	  vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED;

	//const bool kill_switch = manual.killswitch;

	const bool flipping = (_manager_state == ManagerState::FLIP_INITIAL
                               || _manager_state == ManagerState::FLIP_TRANSITION
                               || _manager_state == ManagerState::FLIP_RECOVERY
				|| _manager_state == ManagerState::RESTORE_FLIGHT);


	if (!armed && flipping) {
		// Immediately abort any flip

		PX4_ERR("[FlipManager] Flip timed out, aborting");
		abort_flip();
		return;
	}

	if (flipping && _flip_start_time != 0 && hrt_elapsed_time(&_flip_start_time) > FLIP_TIMEOUT_US)  {

		PX4_ERR("[FlipManager] Flip timed out, aborting");

		abort_flip();
		return;
	}

	// if (vehicle_status.rc_signal_lost) {
	// 	PX4_WARN("[FlipManager] RC signal lost");
	// 	abort_flip();
    	// 	return;
	// }

	const uint8_t current_mode =
  	  nav_state_to_custom_mode(vehicle_status.nav_state);

	if (flipping && current_mode != PX4_CUSTOM_MAIN_MODE_ACRO) {
		PX4_ERR("[FlipManager] Flight mode changed during flip, aborting");

		abort_flip();
		return;
	}

        vehicle_angular_velocity_s angular_velocity{};
        if (!_angular_velocity_sub.copy(&angular_velocity)) {
                return;
        }

	uint64_t now = hrt_absolute_time();
	float dt = (now - _last_run_timestamp) / 1e6f; // Convert microseconds to seconds
	_last_run_timestamp = now;

	// Prevent division by zero or massive spikes on the first run
	if (dt < 0.0001f || dt > 1.0f) {
	dt = 0.01f; // fallback to a default 100Hz interval
	}

	float p = angular_velocity.xyz[0]; // roll rate
	float q = angular_velocity.xyz[1]; // pitch rate

	float projected_rate =
		p * _flip_axis.roll +
		q * _flip_axis.pitch;


        if (flipping) {
                _total_rotation_rad += fabsf(projected_rate) * dt;
        }

        // read control mode once per tick
        vehicle_control_mode_s control_mode{};
        _control_mode_sub.copy(&control_mode);
        const bool in_acro = control_mode.flag_control_rates_enabled
                	   && !control_mode.flag_control_attitude_enabled;

        // check trigger inputs only when idle
        if (_manager_state == ManagerState::IDLE && armed) {
                check_trigger(vehicle_status);
        }

        flip_state_machine(in_acro);

        // publish flip status every tick
        flip_status_s flip_status{};
        flip_status.active    = (_manager_state != ManagerState::IDLE);
        flip_status.timestamp = hrt_absolute_time();
        _flip_status_pub.publish(flip_status);
}

void FlipManager::flip_state_machine(bool in_acro)
{
        // read dynamic parameters safely
        const float flip_rate  = math::radians(_param_flip_rate.get());
	const float ang_init   = math::radians(_param_flip_angle_initial_deg.get());
        const float ang_trans  = math::radians(_param_flip_angle_transition_deg.get());
        const float ang_rec    = math::radians(_param_flip_angle_recovery_deg.get());
        const float thr_init   = -_param_flip_throttle_initial.get();
        const float thr_trans  = -_param_flip_throttle_transition.get();
        const float thr_rec    = -_param_flip_throttle_recovery.get();

	// early stop check — if FLIP_ANG_STOP > 0 and we hit the angle, abort
	const float ang_stop = math::radians(_param_flip_angle_stop_deg.get());
	const bool hover_test = (math::radians(_param_flip_angle_stop_deg.get()) <= 0.0f);


	vehicle_rates_setpoint_s 	rates_setpoint{};
	rates_setpoint.timestamp	= hrt_absolute_time();
	// rates_setpoint.roll  = flip_rate * _flip_axis.roll;
	// rates_setpoint.pitch = flip_rate * _flip_axis.pitch;

        switch (_manager_state) {
        case ManagerState::IDLE:
                return;

        case ManagerState::SWITCHING_TO_ACRO: {
		vehicle_local_position_s local_pos{};
		_vehicle_local_position_sub.copy(&local_pos);
		_initial_altitude = -local_pos.z;  // negate because NED
		_flip_axis = get_flip_axis();
		_total_rotation_rad = 0.0f;
                if (in_acro) {
			if (_mode_switch_start_time != 0) {
				uint64_t duration_us = hrt_elapsed_time(&_mode_switch_start_time);
				double duration_ms = (double)duration_us / 1000.0;
				PX4_INFO("[FlipManager] ACRO confirmed in %.3f ms", duration_ms);
			}

			_mode_switch_start_time = 0;

			PX4_INFO("[FlipManager] Initiating aerobatic flip sequence...");

			_manager_state      = ManagerState::FLIP_INITIAL;

			_flip_start_time = hrt_absolute_time();  // set once on entry

			return;

                }
                // timeout check
                else if (hrt_elapsed_time(&_mode_switch_start_time) > 500000) {
                        PX4_ERR("[FlipManager] ACRO switch timeout, aborting");
			abort_flip();
                }
                return;
	}
        case ManagerState::FLIP_INITIAL:
		if (ang_stop > 0.0f && _total_rotation_rad >= ang_stop) {
				PX4_INFO("[FlipManager] Stop angle %.1f deg reached, ending flip",
					(double)math::degrees(ang_stop));
				abort_flip();
				return;
			}
		// _flip_start_time = hrt_absolute_time();  // set once on entry
                rates_setpoint.roll  = hover_test ? 0.0f : flip_rate * _flip_axis.roll;
		rates_setpoint.pitch = hover_test ? 0.0f : flip_rate * _flip_axis.pitch;
                rates_setpoint.thrust_body[2]    = thr_init;
                _rates_setpoint_pub.publish(rates_setpoint);
                if (_total_rotation_rad >= ang_init) {
                        PX4_INFO("[FlipManager] INITIAL -> TRANSITION");
                        _manager_state = ManagerState::FLIP_TRANSITION;
			//_flip_start_time = hrt_absolute_time();
                }
                break;

        case ManagerState::FLIP_TRANSITION:
		if (ang_stop > 0.0f && _total_rotation_rad >= ang_stop) {
				PX4_INFO("[FlipManager] Stop angle %.1f deg reached, ending flip",
					(double)math::degrees(ang_stop));
				abort_flip();
				return;
			}
                rates_setpoint.roll  = hover_test ? 0.0f : flip_rate * _flip_axis.roll;
                rates_setpoint.pitch = hover_test ? 0.0f : flip_rate * _flip_axis.pitch;
                rates_setpoint.thrust_body[2]    = thr_trans;
                _rates_setpoint_pub.publish(rates_setpoint);
                if (_total_rotation_rad >= ang_trans) {
                        PX4_INFO("[FlipManager] TRANSITION -> RECOVERY");
                        _manager_state = ManagerState::FLIP_RECOVERY;
                }
                break;

        case ManagerState::FLIP_RECOVERY:
		if (ang_stop > 0.0f && _total_rotation_rad >= ang_stop) {
				PX4_INFO("[FlipManager] Stop angle %.1f deg reached, ending flip",
					(double)math::degrees(ang_stop));
				abort_flip();
				return;
			}
                rates_setpoint.roll  = hover_test ? 0.0f : flip_rate * _flip_axis.roll;
		rates_setpoint.pitch = hover_test ? 0.0f : flip_rate * _flip_axis.pitch;
                rates_setpoint.thrust_body[2]    = thr_rec;
                _rates_setpoint_pub.publish(rates_setpoint);
                if (_total_rotation_rad >= ang_rec) {
                        PX4_INFO("[FlipManager] RECOVERY -> RESTORE");
                        _manager_state = ManagerState::RESTORE_FLIGHT;
			// else {
			// 	return_mode = PX4_CUSTOM_MAIN_MODE_POSITION;
			// }
                        // uint8_t return_mode = _param_flip_keep_last.get() == 1
                        //        			? _pre_flip_mode
                        //                       : PX4_CUSTOM_MAIN_MODE_POSITION;
			_restore_start_time = hrt_absolute_time();
			PX4_INFO("[FlipManager] Starting brake timer...");
			PX4_INFO("[FlipManager] BRAKING!");

                }
                break;

        case ManagerState::RESTORE_FLIGHT: {
		vehicle_rates_setpoint_s brake{};
		brake.timestamp = hrt_absolute_time();
		brake.roll = 0.f;
		brake.pitch = 0.f;
		brake.yaw = 0.f;
		brake.thrust_body[2] = -0.3f; // maintain some hover thrust
		_rates_setpoint_pub.publish(brake);
		if (hrt_elapsed_time(&_restore_start_time) >  (static_cast<uint64_t>(_restore_duration_us.get()) * 1000)) { //make param
			PX4_INFO("[FlipManager] BRAKING COMPLETE!");
			vehicle_local_position_s local_pos{};
			_vehicle_local_position_sub.copy(&local_pos);
			_final_altitude = -local_pos.z;  // negate because NED
			float altitude_change = _initial_altitude - _final_altitude;
			PX4_INFO("[FlipManager] flip complete!");
			PX4_INFO("[FlipManager] initial_altitude=%.2f final_initial_altitude=%.2f altitude_change=%.2f", (double)_initial_altitude, (double)_final_altitude, (double)altitude_change);
			_initial_altitude = 0.0f;
			_final_altitude = 0.0f;
			_flip_direction = static_cast<FlipDirection>(_param_flip_direction_default.get());
			_flip_axis = get_flip_axis();
			_total_rotation_rad = 0.0f;
			_manager_state = ManagerState::IDLE;
			_last_flip_end_time = hrt_absolute_time();
			_flip_start_time = 0;

			uint8_t return_mode = _pre_flip_mode;
			if (return_mode == UINT8_MAX) {
				PX4_ERR("[FlipManager] Invalid pre-flip mode, defaulting to POSITION");
				return_mode = PX4_CUSTOM_MAIN_MODE_POSITION;
			}
			send_mode_command(return_mode);
			return;
		}
		break;

	}
        }
}

int FlipManager::task_spawn(int argc, char *argv[])
{
	if (get_instance<FlipManager>(desc) != nullptr) {
		PX4_WARN("[FlipManager] Already running");
		return PX4_OK;
	}

        FlipManager *instance = new FlipManager();

        if (instance) {
                desc.object.store(instance);
                desc.task_id = task_id_is_work_queue;

                if (instance->init()) {
			PX4_INFO("[FlipManager] Task successfully spawned.");
                        return PX4_OK;
                }

        } else {
                PX4_ERR("alloc failed");
                // only reaches here if new returned nullptr
        }

        delete instance;
        desc.object.store(nullptr);
        desc.task_id = -1;

	PX4_INFO("[FlipControl] Failed to spawn task.");
        return PX4_ERROR;
}

int FlipManager::custom_command(int argc, char *argv[])
{
        if (argc > 0 && strcmp(argv[0], "start_flip") == 0) {

		FlipManager *instance = get_instance<FlipManager>(desc);

		if (instance->_parameter_update_sub.updated()) {
			parameter_update_s param_update;
			instance->_parameter_update_sub.copy(&param_update);

			instance->updateParams();
		}


                uint8_t flip_direction = instance->_param_flip_direction_default.get();  // default to flip 1 if no arg given

                if (argc > 1) {
                        int dir = atoi(argv[1]);

                        if (dir < 1 || dir > 8) {
                                PX4_ERR("[FlipManager] Invalid flip direction %d. Must be 1-8.", dir);
                                return 1;
                        }

                        flip_direction = static_cast<uint8_t>(dir);
                }

		if (!instance->_param_flip_en.get()) {
			PX4_WARN("[FlipManager] Flip disabled via FLIP_EN, ignoring trigger");
			return 0;
		}

                if (instance) {
                        PX4_WARN("[FlipManager] Flip trigger received! Direction: %u", flip_direction);
                        instance->start_flip(flip_direction);
                        return 0;
                } else {
                        PX4_ERR("[FlipManager] Cannot trigger flip: module is not running!");
                        return 1;
                }
        }

        return print_usage("unknown command");
}

int FlipManager::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR(
### Description
Automated Flip Manager module.
Executes an automated aerobatic flip in one of eight directions
when commanded from the PX4 shell or other trigger source.
)DESCR");

	PRINT_MODULE_USAGE_NAME("flip_manager", "command");

	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND("stop");
	PRINT_MODULE_USAGE_COMMAND("status");

	PRINT_MODULE_USAGE_COMMAND_DESCR(
		"start_flip [direction]",
		"Execute a flip. Direction: "
		"1=FORWARD, "
		"2=FORWARD_RIGHT, "
		"3=RIGHT, "
		"4=BACK_RIGHT, "
		"5=BACK, "
		"6=BACK_LEFT, "
		"7=LEFT, "
		"8=FORWARD_LEFT. "
		"Default: FLIP_DIR_DEFAULT.");

	return 0;
}

extern "C" __EXPORT int flip_manager_main(int argc, char *argv[])
{
	return FlipManager::main(FlipManager::desc, argc, argv);
}
