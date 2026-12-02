/*
 * Copyright (c) 2021-2025 LAAS-CNRS, 2025 CentraleSupélec
 *
 *   This program is free software: you can redistribute it and/or modify
 *   it under the terms of the GNU Lesser General Public License as published by
 *   the Free Software Foundation, either version 2.1 of the License, or
 *   (at your option) any later version.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU Lesser General Public License for more details.
 *
 *   You should have received a copy of the GNU Lesser General Public License
 *   along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @brief  OwnVerter in Grid Following current control, derived from FOC Control example + Single-phase inverter from Toulouse Hackathon
 * https://github.com/owntech-foundation/examples/blob/v1.0.0-rc/OWNVERTER/FOC_hall_sensor/main.cpp
 * https://github.com/luizvilla/Core/tree/Hackathon_1_Toulouse/src
 *
 * @author Pierre Haessig
 * @author Régis Ruelland <regis.ruelland@laas.fr>
 * @author Jean Alinei <jean.alinei@laas.fr>
 */
//--------------OWNTECH APIs----------------------------------
// #include "DataAPI.h"
#include "ScopeMimicry.h"
#include "TaskAPI.h"
#include "ShieldAPI.h"
#include "SpinAPI.h"
#include "TaskAPI.h"
#include "ShieldAPI.h"

#include "control_factory.h"
#include "transform.h"

#include "zephyr/console/console.h"

//--------------SETUP FUNCTIONS DECLARATION-------------------
void setup_routine(); // Setups the hardware and software of the system

//--------------LOOP FUNCTIONS DECLARATION--------------------
void user_interface_task(); // Code to be executed in the background task
void control_task();   // Code to be executed in real time in the critical
void application_task();
//--------------USER VARIABLES DECLARATIONS-------------------

static const float32_t AC_CURRENT_LIMIT = 3.0;
static const float32_t DC_CURRENT_LIMIT = 3.0;
static const float32_t V_HIGH_MIN = 5.0;       // to start the POWER
static const float32_t V_DC = 30; // DC voltage supplied, assumed, V

/* Control task period */
static const float32_t Ts = 100.e-6F;
static const uint32_t control_task_period = (uint32_t)(Ts * 1.e6F);
static bool inside_control_task = false;

/* PLL variables */
static bool pll_on; // ENABLE/DISABLE grid frequency tracking. If false, w=w0
static bool pll_synced; // PLL sync state
static bool phase_ok; // phase error low enough
static bool freq_ok; // frequency deviation around nominal low enough
const float32_t grid_w0 = 50.0F * 2.0F*PI;
// PLL state
static float32_t grid_w, grid_deltaw, grid_angle;
static uint32_t pll_sync_counter; // PLL sync and unsync counter
// PLL state
const uint32_t  PLL_SYNC_COUNTER_TARGET = 100; // count 10 ms at Ts=0.1ms
const uint32_t  PLL_UNSYNC_COUNTER_TARGET = 10; // count 1 ms
const float32_t PLL_VQ_SYNC_TOLERANCE = 10;// V, large VQ tolerance due to clipped voltages
const float32_t PLL_DELTAW_SYNC_TOLERANCE = 30;// deviation tolerance from w0, rad/s
// PLL PI filter and parameters
const float32_t grid_Vpk = 21.5F; // V (15.2 Vrms)
const float32_t rise_time = 3.0F * 2.0F * PI / grid_w0; // slower PLL: rise time 1->3 periods
const float32_t wn = 3.0F / rise_time;
const float32_t xsi = 0.7F;
const float32_t Kp_pll = 2 * wn * xsi / grid_Vpk;
const float32_t Ki_pll = (wn * wn) / grid_Vpk;
static Pid pi_pll;
static PidParams pi_pll_params;

/* LEG meas */
static float32_t meas_data;
static float32_t I1_low_value;
static float32_t I2_low_value;
static float32_t I3_low_value;
static float32_t V1_low_value;
static float32_t V2_low_value;
static float32_t V3_low_value;

/* DC meas */
static float32_t I_high;
static float32_t V_high;

/* Three phase system and dqo */
static three_phase_t Vg_abc;
static clarke_t Vg_clarke;
static three_phase_t Iabc;
static dqo_t Idq;
static dqo_t Vg_dq;
/* Inverter voltages and duty cycle */
static three_phase_t Vi_abc;
static dqo_t Vi_dq;
static three_phase_t duty_abc;
/* Harmonic voltage injection */
static three_phase_t Vi5_abc, Vi7_abc;
static dqo_t Vi5_dq, Vi7_dq;


/* Inverter current measurement and set point*/
static dqo_t Idq_ref;
static float32_t Id_ref_request; // requested Id_ref
const float32_t Id_step1 = 0.1; // Current step (A), fine
const float32_t Id_step2 = 1.0; // Current step (V), coarse
const float32_t Id_MAX = 2.0; // Max Id current, to saturate Id_ref  (A)

/**************** Current control *******************
 * PI controled tuned with Skogestad-IMC tuning rules,
 * assuming that the inverter voltage -> grid current transfer H(s) is
 * H(s) ~ 1/(Lfilter*s + Rgrid), with L/R "small"
 */
const float32_t Tc_current = 10e-3; // closed loop time constant, s
const float32_t Lfilter = 630e-6; // H
// const float32_t Rload = 10; // Ohms, for RL load current control
const float32_t Rgrid = 1; // Ohms, grid series resistance
const float32_t kp_current = Lfilter/Tc_current;
// const float32_t Ti_current = 4*Tc_current; // for L filter connected to grid, neglecting grid resistance
const float32_t Ti_current = Lfilter/Rgrid; // for L filter connected to resistive grid, assuming  L/R < 4*Tc_current
// const float32_t Ti_current = Lfilter/Rload; // for RL load, assuming  L/R < 4*Tc_current
static Pid pi_current_d, pi_current_q;
/* Feedforward inverter voltage (d channel): */
const float32_t Vg_ff = grid_Vpk; // Feedforward grid voltage amplitude (V).
// const float32_t Vg_ff = 0.0; // Feedforward grid voltage amplitude: none when islanded R load


/* V_high filter (5ms lowpass)*/
static LowPassFirstOrderFilter vHigh_filter = controlLibFactory.lowpassfilter(Ts, 5.0e-3F);
static float32_t V_high_filtered;
static float32_t inverse_Vhigh;

/* Lowpass filters to estimate DC offset */
const float32_t tau_dc = 0.102F; // tau=1/(2.pi.f0) with cutoff frequency f0=fgrid/32 so as to get -30 dB attenuation per filter
static LowPassFirstOrderFilter v1_dcfilter1 = controlLibFactory.lowpassfilter(Ts, tau_dc);
static LowPassFirstOrderFilter v1_dcfilter2 = controlLibFactory.lowpassfilter(Ts, tau_dc);
static float32_t V1_low_dc1, V1_low_dc;
static LowPassFirstOrderFilter v2_dcfilter1 = controlLibFactory.lowpassfilter(Ts, tau_dc);
static LowPassFirstOrderFilter v2_dcfilter2 = controlLibFactory.lowpassfilter(Ts, tau_dc);
static float32_t V2_low_dc1, V2_low_dc;
static LowPassFirstOrderFilter v3_dcfilter1 = controlLibFactory.lowpassfilter(Ts, tau_dc);
static LowPassFirstOrderFilter v3_dcfilter2 = controlLibFactory.lowpassfilter(Ts, tau_dc);
static float32_t V3_low_dc1, V3_low_dc;


/* Time counters */
static uint32_t counter_time;
float32_t counter_time_f;

uint8_t received_serial_char;

/* Operation modes (for state machine logic) */

enum Request_mode { // LIST OF POSSIBLE MODE REQUESTS FOR THE CONVERTER
	IDLE_REQ,
	POWER_REQ
};
Request_mode request_mode = IDLE_REQ;

enum Control_state { // LIST OF POSSIBLE OPERATION MODES FOR THE CONVERTER
	IDLE_ST,
	POWER_ST,
	ERROR_ST
};
enum Control_state control_state;

// Helper mode control variables
static uint16_t over_current_counter; // over current error counter
const uint16_t OVER_CURRENT_COUNTER_LIM = 3 ; // Number of successive over current instants before error
static bool over_current; // over_current at an instant
static bool over_current_event; // memory flag for over_current
static bool V_dc_low_event; // memory flag for low V_high event
static bool pll_unsync_event;
static bool power_ok; // true if POWER mode is fine to run
static bool pwm_enable; // power legs status

/**************************** SCOPE *******************************/
/*Scope declaration*/
const uint16_t SCOPE_SIZE = 256;
ScopeMimicry scope(SCOPE_SIZE, 21);
static bool dump_scope_req;
/*Scope decimation (sampling rate reduction from the base 10 kHz control loop frequency)
- decimation = 2 -> 0.2 ms sampling -> 51 ms capture (2.5 periods)
- decimation = 4 -> 0.4 ms sampling -> 102 ms capture (5 periods)
*/
const static uint32_t scope_decimation = 1;
const float32_t SCOPE_PRETRIG = 0.8; // record 80% data before trigger
static uint16_t scope_acquire_status; // return status of scope.acquire(): 0 before trig, 1 after trig, 2 when acq is finished

/* extra static variables needed for scopemimicry. TODO: is it needed?! */
static float32_t Vg_alpha, Vg_beta;
static float32_t Id_meas, Iq_meas;
static float32_t Id_ref_actual;
static float32_t Vg_d, Vg_q;
static float32_t Vi_a, Vi_b, Vi_c;
static float32_t Vi_d, Vi_q;
static float32_t duty_a, duty_b, duty_c;
static float32_t pll_unsync_event_f;
static float32_t over_current_event_f;

bool mytrigger();
/* Scope channels and trigger configuration, with 5+6 + 6+0+4 = 21 ch */
void setup_scope() {
	// Grid voltages, with dq transforms (5 ch) -> 5
	scope.connectChannel(V1_low_value, "V1_low");
	scope.connectChannel(V2_low_value, "V2_low");
	scope.connectChannel(V3_low_value, "V3_low");
	// scope.connectChannel(Vg_alpha, "TVg_alpha");
	// scope.connectChannel(Vg_beta, "TVg_beta");
	scope.connectChannel(Vg_d, "TVg_d");
	scope.connectChannel(Vg_q, "TVg_q");

	// Currents, with dq transforms, with Id_ref (6 ch)
	scope.connectChannel(I1_low_value, "I1_low_value");
	scope.connectChannel(I2_low_value, "I2_low_value");
	scope.connectChannel(I3_low_value, "I3_low_value");
	scope.connectChannel(Id_meas, "TId");
	scope.connectChannel(Iq_meas, "TIq");
	scope.connectChannel(Id_ref_actual, "TId_ref");

	// Inverter (expected) voltage and duty cycles (6 ch + 2 dq) -> 6
	scope.connectChannel(Vi_a, "Vi_a");
	scope.connectChannel(Vi_b, "Vi_b");
	//scope.connectChannel(Vi_c, "Vi_c");
	scope.connectChannel(duty_a, "duty_a");
	scope.connectChannel(duty_b, "duty_b");
	//scope.connectChannel(duty_c, "duty_c");
	scope.connectChannel(Vi_d, "TVi_d");
	scope.connectChannel(Vi_q, "TVi_q");

	// DC V and I (2 ch) -> 0
	//scope.connectChannel(V_high_filtered, "V_high_f");
    //scope.connectChannel(I_high, "I_high_value");

	// Frequency, status and angle of PLL + OC event (4 ch)
	scope.connectChannel(grid_w, "w");
	scope.connectChannel(pll_unsync_event_f, "PLL unsync event");
	scope.connectChannel(over_current_event_f, "Overcurrent event");
	scope.connectChannel(grid_angle, "angle");

	scope.set_trigger(&mytrigger);
	scope.set_pretrig_ratio(SCOPE_PRETRIG);
	scope.start();
}

/* Acquire one instant of scope measurements, using static variables */
u_int16_t scope_acquire() {
	Vg_alpha = Vg_clarke.alpha;
	Vg_beta = Vg_clarke.beta;
	Id_meas = Idq.d;
	Iq_meas = Idq.q;
	Id_ref_actual = Idq_ref.d;
	Vg_d = Vg_dq.d;
	Vg_q = Vg_dq.q;
	Vi_a = Vi_abc.a;
	Vi_b = Vi_abc.b;
	Vi_c = Vi_abc.c;
	Vi_d = Vi_dq.d;
	Vi_q = Vi_dq.q;
	duty_a = duty_abc.a;
	duty_b = duty_abc.b;
	duty_c = duty_abc.c;
	pll_unsync_event_f = pll_unsync_event ? 5.0 : 0.0;
	over_current_event_f = over_current_event ? 5.0 : 0.0;
	return scope.acquire();
}

/* Scope trigger: at pwm_enable=true */
bool mytrigger()
{
	//return inside_control_task;
	//return pll_unsync_event;
	return over_current_event;
	// return (control_state == POWER_ST);
	// return true;
	//return Id_ref_request >= 1.0;
	//return (counter_time_f > 0.5F); // wait 0.5 s for the DC offset to dissipate
}

void dump_scope_datas(ScopeMimicry &scope) {
	printk("begin record\n");
	scope.reset_dump();
	while (scope.get_dump_state() != finished) {
		printk("%s", scope.dump_datas());
		task.suspendBackgroundUs(200);
	}
	printk("end record\n");
}

/***************************** PLL ********************************/

/*Init (reset) PLL state variables and PI controller */
void setup_PLL() {
	/*State variables*/
	grid_w = grid_w0; // rad/s
	grid_angle = 0.0F; // rad
	pll_on = true;
	pll_synced = false;
	phase_ok = false;
	pll_sync_counter = 0;

    /*PI Controller*/
    pi_pll_params.Ts = Ts;
    pi_pll_params.Td = 0.0;
    pi_pll_params.N = 1;
    pi_pll_params.Ti = Kp_pll / Ki_pll;
    pi_pll_params.Kp = Kp_pll;
    pi_pll_params.lower_bound = -0.2F * grid_w0;
    pi_pll_params.upper_bound = 0.2F * grid_w0;
    pi_pll.init(pi_pll_params);

	pi_pll.reset(0.0);
}

/* Update PLL state and frequency */
inline void run_grid_PLL() {
	if (pll_on) {
		// PLL frequency update
		grid_deltaw = pi_pll.calculateWithReturn(0, -Vg_dq.q); // -Vq as measurement so that process error = +Vq
		grid_w = grid_w0 + grid_deltaw;
		// PLL status monitor
		phase_ok = Vg_dq.q < PLL_VQ_SYNC_TOLERANCE && Vg_dq.q > -PLL_VQ_SYNC_TOLERANCE; // instantaneous PLL phase error below tolerance
		freq_ok = grid_deltaw < PLL_DELTAW_SYNC_TOLERANCE && grid_deltaw > -PLL_DELTAW_SYNC_TOLERANCE;

		if (!pll_synced) { // UNSYNCED PLL state
			if (phase_ok && freq_ok) {
				pll_sync_counter += 1; // accumulate successive phase_ok
			}
			else { // phase || freq not ok
				pll_sync_counter = 0; // reset counter
			}
			// PLL sync state update
			if (pll_sync_counter >= PLL_SYNC_COUNTER_TARGET) {
				pll_synced = true;
				pll_sync_counter = 0; // reset counter for SYNCED state
			}
		} else { // SYNCED PLL state
			if (!phase_ok || !freq_ok) {
				pll_sync_counter += 1; // accumulate successive !phase_ok
			}
			else { // phase && freq ok
				pll_sync_counter = 0; // reset counter
			}
			// PLL sync state update
			if (pll_sync_counter >= PLL_UNSYNC_COUNTER_TARGET) {
				pll_synced = false;
				pll_unsync_event = true; // raise PLL unsync event flag
				pll_sync_counter = 0; // reset counter
			}
		}
	} // PLL OFF: grid_w stays constant at w0
	else {
		grid_w = grid_w0;
		pll_sync_counter = 0;
		pll_synced = false;
	}
	// update angle (always, no matter PLL ON/OFF status)
	grid_angle = ot_modulo_2pi(grid_angle + grid_w*Ts);
}

/* Read measurements, apply basic filters and fill three-phase structures */
inline void retrieve_analog_measurements()
{
	meas_data = shield.sensors.getLatestValue(I1_LOW);
	if (meas_data != NO_VALUE) {
		I1_low_value = meas_data /* + I1_offset */;
	}

	meas_data = shield.sensors.getLatestValue(I2_LOW);
	if (meas_data != NO_VALUE) {
		I2_low_value = meas_data /* + I2_offset */;
	}

	meas_data = shield.sensors.getLatestValue(I3_LOW);
	if (meas_data != NO_VALUE) {
		I3_low_value = meas_data;
	}

	meas_data = shield.sensors.getLatestValue(V_HIGH);
	if (meas_data != NO_VALUE) {
		V_high = meas_data;
	}

	meas_data = shield.sensors.getLatestValue(I_HIGH);
	if (meas_data != NO_VALUE) {
		I_high = -meas_data; // normal when we see the kicad
	}

	meas_data = shield.sensors.getLatestValue(V1_LOW);
	if (meas_data != NO_VALUE) {
		V1_low_value = meas_data;
		// if (V1_low_value > 1000.){
		// 	V1_low_value = 0.; //broken measurement
		// }
	}

	meas_data = shield.sensors.getLatestValue(V2_LOW);
	if (meas_data != NO_VALUE) {
		V2_low_value = meas_data;
	}

	meas_data = shield.sensors.getLatestValue(V3_LOW);
	if (meas_data != NO_VALUE) {
		V3_low_value = meas_data;
	}

	// Emulation of V1_low (broken measurement) assuming V1+V2+V3=0 (which is wrong: there is an offset + 3rd harmonics)
	//V1_low_value = -V2_low_value -V3_low_value;

	// Smooth Vhigh
	V_high_filtered = vHigh_filter.calculateWithReturn(V_high);
	/* Apply DC offset estimation filters */
	V1_low_dc1 = v1_dcfilter1.calculateWithReturn(V1_low_value);
	V1_low_dc  = v1_dcfilter2.calculateWithReturn(V1_low_dc1);
	V2_low_dc1 = v2_dcfilter1.calculateWithReturn(V2_low_value);
	V2_low_dc  = v2_dcfilter2.calculateWithReturn(V2_low_dc1);
	V3_low_dc1 = v3_dcfilter1.calculateWithReturn(V3_low_value);
	V3_low_dc  = v3_dcfilter2.calculateWithReturn(V3_low_dc1);
	/* Subtract offset */
	V1_low_value -= V1_low_dc;
	V2_low_value -= V2_low_dc;
	V3_low_value -= V3_low_dc;
}

/* Fill three-phase measurement structures, including dq transform with grid_angle */
inline void process_3ph_measurements() {
	Iabc.a = I1_low_value;
	Iabc.b = I2_low_value;
	Iabc.c = I3_low_value;
	Idq = Transform::to_dqo(Iabc, grid_angle);

	Vg_abc.a = V1_low_value;
	Vg_abc.b = V2_low_value;
	Vg_abc.c = V3_low_value;
	Vg_clarke = Transform::clarke(Vg_abc);
	Vg_dq = Transform::rotation_to_dqo(Vg_clarke, grid_angle);
}

/* Monitor currents and return true if too high during successive instants */
inline bool overcurrent_monitor() {
	if (I1_low_value > AC_CURRENT_LIMIT || I1_low_value < -AC_CURRENT_LIMIT ||
	    I2_low_value > AC_CURRENT_LIMIT || I2_low_value < -AC_CURRENT_LIMIT ||
		// TODO: add I3_low_value
	    I_high > DC_CURRENT_LIMIT) {
		over_current_counter++;
	} else {
		over_current_counter = 0;
	}
	if (over_current_counter >= OVER_CURRENT_COUNTER_LIM) {
		return true;
	} else {
		return false;
	}
}


/* Setup current control */
void setup_control() {
	pi_current_d = controlLibFactory.pid(Ts, kp_current, Ti_current, 0.0, 0.0, -V_DC-Vg_ff, V_DC-Vg_ff);
	pi_current_q = controlLibFactory.pid(Ts, kp_current, Ti_current, 0.0, 0.0, -V_DC, V_DC);

	Idq_ref.d = 0.0F;
	Idq_ref.q = 0.0F;
	Id_ref_request = 0.0F;
}

/*Inverter current control: computes Vi_dq and Vi_abc*/
inline void control_current() {
	// Set point saturation
	if (Id_ref_request > Id_MAX) {
		Id_ref_request = Id_MAX;
	}
	if (Id_ref_request < -Id_MAX) {
		Id_ref_request = -Id_MAX;
	}
	Idq_ref.d = Id_ref_request;
	Idq_ref.q = 0.0F;

	// DQ PI control, with grid voltage feed forward:
	// Replaced with open loop formula: Vi_d = 10*Iref !!!!!
	// Vi_dq.d = Idq_ref.d * 10;//pi_current_d.calculateWithReturn(Idq_ref.d, Idq.d) + Vg_ff;
	Vi_dq.d = pi_current_d.calculateWithReturn(Idq_ref.d, Idq.d) + Vg_ff;
	Vi_dq.q = pi_current_q.calculateWithReturn(Idq_ref.q, Idq.q);
	Vi_dq.o = 0.0F;
	// back to three-phase:
	Vi_abc = Transform::to_threephase(Vi_dq, grid_angle);

	// Harmonics feed foward injection
	// Vi5_dq.d = -0.337*Id_ref_request;
	// Vi5_dq.q = -0.241*Id_ref_request;
	// Vi5_dq.d = -0.288*Id_ref_request;
	// Vi5_dq.q =  0.053*Id_ref_request;

	// Vi5_abc = Transform::to_threephase(Vi5_dq, -5*grid_angle);
	// Vi_abc.a += Vi5_abc.a;
	// Vi_abc.b += Vi5_abc.b;
	// Vi_abc.c += Vi5_abc.c;

	// Vi7_dq.d = -0.117*Id_ref_request;
	// Vi7_dq.q =  0.001*Id_ref_request;
	// Vi7_abc = Transform::to_threephase(Vi7_dq, 7*grid_angle);
	// Vi_abc.a += Vi7_abc.a;
	// Vi_abc.b += Vi7_abc.b;
	// Vi_abc.c += Vi7_abc.c;
}

/* Convert Vi_abc voltages (assumed in [-Vdc/2,+Vdc/2]) to duty cycles, including saturations*/
inline float32_t voltage_to_duty(float32_t Vleg, float32_t inverse_Vhigh)
{
	static float32_t duty_raw;
	duty_raw = Vleg * inverse_Vhigh + 0.5F;
	if (duty_raw > 1.0F) {
		return 1.0F;
	}
	else if (duty_raw < 0.0F) {
		return 0.0F;
	}
	else {
		return duty_raw;
	}
}

/* Compute duty_abc from Vi_abc and V_high_filtered */
inline void compute_duties()
{
	if (V_high_filtered > V_HIGH_MIN ) {
		inverse_Vhigh = 1.0F / V_high_filtered;
	}
	else {
		inverse_Vhigh = 1.0F / V_HIGH_MIN;
	}

	duty_abc.a = voltage_to_duty(Vi_abc.a, inverse_Vhigh);
	duty_abc.b = voltage_to_duty(Vi_abc.b, inverse_Vhigh);
	duty_abc.c = voltage_to_duty(Vi_abc.c, inverse_Vhigh);
}

inline void apply_duties()
{
	shield.power.setDutyCycle(LEG1, duty_abc.a);
	shield.power.setDutyCycle(LEG2, duty_abc.b);
	shield.power.setDutyCycle(LEG3, duty_abc.c);
}

/* Power-on Legs' PWM if not already powered */
inline void start_pwms_ifnot()
{
	if (!pwm_enable) {
		pwm_enable = true;
		shield.power.start(ALL);
	}
}

inline void stop_pwm_and_reset_states_ifnot()
{
	if (pwm_enable == true) {
		shield.power.stop(ALL);
		// TODO: reset filters and pid ?
		pwm_enable = false;
	}
}


void init_variables()
{
	/*Note: many variables missing from this initialization!*/
	/* to count the time */
	counter_time = 0;
	/* variable for measurements */
	I1_low_value = 0.0F;
	I2_low_value = 0.0F;
	I_high = 0.0F;
	V_high = 0.0F;
	/* state view of the pwm */
	pwm_enable = false;
	over_current = false;
	over_current_event = false;
	V_dc_low_event = false;
	pll_unsync_event = false;
	over_current_counter = 0;
	/* idle or power mode*/
	request_mode = IDLE_REQ;
}
//--------------SETUP FUNCTIONS-------------------------------
/**
 * This is the setup routine.
 * It is used to call functions that will initialize your spin, twist, data
 * and/or tasks. In this example, we setup the version of the spin board and a
 * background task. The critical task is defined but not started.
 */


void setup_routine()
{
	// Setup the hardware first
	shield.power.initBuck(ALL);
	shield.sensors.enableDefaultOwnverterSensors();

	setup_scope();

	/* Initialize values */
	init_variables();
	spin.led.turnOn();

	/*PLL setup*/
	setup_PLL();
	setup_control();

	// Declare tasks
	uint32_t user_interface_task_number = task.createBackground(user_interface_task);
	uint32_t app_task_number = task.createBackground(application_task);
	task.createCritical(control_task, control_task_period);
	// Finally, start tasks
	task.startBackground(user_interface_task_number);
	task.startBackground(app_task_number);
	task.startCritical();
}

//--------------LOOP FUNCTIONS--------------------------------

/* User interface input task (read characters on serial link) */
void user_interface_task()
{
	// Task content
	received_serial_char = console_getchar();
	switch (received_serial_char) {
	case 'h':
		printk("Command help\n");
		printk("- p/i: Request Power/Idle mode change\n");
		printk("- a:   Clear (acknowledge) power error flags\n");
		printk("- l:   Toggle PLL ON/OFF\n");
		printk("- u/j: Increase/Decrease current reference by fine step (%.1f)\n", (double)Id_step1);
		printk("- d/c: Increase/Decrease current reference by large step (%.1f)\n", (double)Id_step2);
		printk("- r:   Retreive latest scope data\n");
		printk("- q:   Relaunch scope acquisition\n");
		break;
	// Operation mode
	case 'p':
		printk("power asked\n");
		request_mode = POWER_REQ;
		//scope.start();
		break;
	case 'i':
		printk("idle asked\n");
		request_mode = IDLE_REQ;
		break;
	// Clear (acknowledge) power error flags
	case 'a':
		printk("Clearing power error flags\n");
		// TODO: put these 4 lines in a "clear_error_flag" function
		over_current_counter = 0;
		over_current_event = false;
		V_dc_low_event = false;
		pll_unsync_event = false;
		break;
	// PLL toggle
	case 'l':
		if (pll_on) {pll_on = false;}
		else {pll_on = true;}
		printk("PLL toggled %s\n", pll_on ? "ON" : "OFF");
		break;
	// Setpoint changes
	case 'u':
		printk("Current setpoint UP\n");
        Id_ref_request += Id_step1; // fine step
        break;
    case 'j':
		printk("Current setpoint DOWN\n");
        Id_ref_request -= Id_step1; // fine step
        break;
    case 'd':
		printk("Current setpoint UP++\n");
        Id_ref_request += Id_step2; // large step
        break;
    case 'c':
		printk("Current setpoint DOWN--\n");
        Id_ref_request -= Id_step2; // large step
        break;
	// Scope
	case 'r':
		dump_scope_req = true;
		break; // WAS MISSING: BUG!!!!
	case 'q':
		printk("Relaunch scope acquisition\n");
		scope.start();
		break;
	}
}

/* Applicatino utputs: status logs, scope dump and LED*/
void application_task() {
	printk("Req%d St%d POK%d OC%d Sco%d|", request_mode, control_state, power_ok, over_current, scope_acquire_status);
	// error cause events:
	if (over_current_event || V_dc_low_event || pll_unsync_event) {
		printk("Err:");
		if (over_current_event) {
			printk("OC ");
		}
		if (V_dc_low_event) {
			printk("VDC ");
		}
		if (pll_unsync_event) {
			printk("PLL");
		}
		printk("|");
	}
	printk("PLL%d S%d %3.0f, Vgd %4.1fV|", pll_on, pll_synced, (double) grid_w, (double) Vg_dq.d);
	printk("Id* %.2f|", (double)Id_ref_request);
	printk("Idq %7.2f,%7.2f|", (double)Idq.d, (double)Idq.d);
	printk("V,Idc %4.1fV, %4.1fA", (double)V_high, (double)I_high);
	printk("\n");

	if (dump_scope_req) {
		dump_scope_datas(scope);
		dump_scope_req = false;
	}

	/*LED state logic*/
	if (control_state == IDLE_ST)
    {
        spin.led.turnOff();
    }
	else if (control_state == POWER_ST)
    {
        spin.led.turnOn();
	}
	else if (control_state == ERROR_ST)
    {
        spin.led.toggle();
	}

	task.suspendBackgroundMs(250);
}

/* Inverter control task (run at every Ts second) */
void control_task() {
	inside_control_task = true;
	counter_time++;
	counter_time_f = counter_time*Ts;

	// Signal processing operations: measurements, monitoring and PLL
	run_grid_PLL(); // Note: chicken and egg problem about which angle to use to Park-transform Vgrid and which Vg.q to use for PLL
	retrieve_analog_measurements();
	process_3ph_measurements();
	over_current = overcurrent_monitor();
	// Raise memorized flags on error generating events:
	if (over_current) {over_current_event = true;}
	if (V_high_filtered < V_HIGH_MIN) {V_dc_low_event = true;}

	// State change logic
	power_ok =  (V_high_filtered >= V_HIGH_MIN) && pll_synced && !over_current;
	switch (control_state) {
		case IDLE_ST:
			if ((request_mode == POWER_REQ) && power_ok) {
				control_state = POWER_ST;
			}
			break;
		case POWER_ST:
			if (!power_ok) {
				control_state = ERROR_ST;
			} else if (request_mode == IDLE_REQ) {
				control_state = IDLE_ST;
			}
			break;
		case ERROR_ST:
			if (request_mode == IDLE_REQ) {
				// reset error flags and counters when going to IDLE
				over_current_counter = 0;
				over_current_event = false;
				V_dc_low_event = false;
				pll_unsync_event = false;
				control_state = IDLE_ST;
			}
			break;
	}

	// State action logic
	switch (control_state) {
		case IDLE_ST:
			stop_pwm_and_reset_states_ifnot();
			break;
		case ERROR_ST:
			stop_pwm_and_reset_states_ifnot();
			break;
		case POWER_ST:
			control_current();
			compute_duties();
			apply_duties();
			start_pwms_ifnot();
			break;
	}

	/*Scope variables capture*/
	if (counter_time % scope_decimation == 0) {
		scope_acquire_status = scope_acquire();
	}
	inside_control_task = false;
}

int main(void)
{
	setup_routine();
	return 0;
}