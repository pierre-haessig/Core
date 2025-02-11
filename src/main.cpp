/*
 * Copyright (c) 2021-2024 LAAS-CNRS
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
 * @brief  OwnVerter Test, derived from FOC Control example
 * https://github.com/owntech-foundation/examples/blob/v1.0.0-rc/OWNVERTER/FOC_hall_sensor/main.cpp
 * 
 * @author Pierre Haessig  Jan 2025
 * @author Régis Ruelland <regis.ruelland@laas.fr>
 * @author Jean Alinei <jean.alinei@laas.fr>
 */
//--------------OWNTECH APIs----------------------------------
// #include "DataAPI.h"
#include "ScopeMimicry.h"
#include "SpinAPI.h"
#include "TaskAPI.h"
#include "ShieldAPI.h"
//#include "arm_math_types.h"
#include "control_factory.h"
#include "transform.h"
//#include "trigo.h"
#include "zephyr/console/console.h"

//--------------SETUP FUNCTIONS DECLARATION-------------------
void setup_routine(); // Setups the hardware and software of the system

//--------------LOOP FUNCTIONS DECLARATION--------------------
void loop_background_task(); // Code to be executed in the background task
void loop_critical_task();   // Code to be executed in real time in the critical
void application_task();
//--------------USER VARIABLES DECLARATIONS-------------------

static const float32_t AC_CURRENT_LIMIT = 3.0;
static const float32_t DC_CURRENT_LIMIT = 3.0;
static const float32_t V_HIGH_MIN = 5.0;       // to start the POWER

/* Control task period */
static const float32_t Ts = 100.e-6F;
static const uint32_t control_task_period = (uint32_t)(Ts * 1.e6F);

/* PLL variables */
const float32_t grid_w0 = 50.0F * 2.0F*PI;
static float32_t grid_w = grid_w0; // rad/s
static float32_t grid_angle = 0.0F; // rad/s

// parameters of the PLL PI filter
static bool pll_on=true; // ENABLE/DISABLE grid frequency tracking. If false, w=w0
const float32_t grid_Vpk = 20.0F; // V
const float32_t rise_time = 1.0F * 2.0F * PI / grid_w0;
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
/* static float32_t I1_offset;
static float32_t I2_offset;
static float32_t tmpI1_offset;
static float32_t tmpI2_offset;
static const float32_t NB_OFFSET = 2000.0;*/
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
static dqo_t Vg_dq;
/* Inverter voltages and duty cycle */
static three_phase_t Vi_abc;
static dqo_t Vi_dq;
static three_phase_t duty_abc;
/*Inverter voltage set point */
static float32_t Vi_d_setpoint = 0.0; // d channel setpoint, that is amplitude setpoint
const float32_t V_step1 = 0.1; // Voltage step (V), fine
const float32_t V_step2 = 0.5; // Voltage step (V), coarse

// static dqo_t Idq;
// static dqo_t Idq_ref;

/* variables used to get static value for scopemimicry */
// static three_phase_t Iabc_ref;
/*static float32_t duty_a, duty_b;
static float32_t Ia_ref;
static float32_t Ib_ref;*/
static float32_t Vg_alpha, Vg_beta;
// static float32_t Iq_meas;
// static float32_t Iq_ref;
// static float32_t Iq_max;
static float32_t Vg_d, Vg_q;
static float32_t Vi_a, Vi_b, Vi_c;
static float32_t duty_a, duty_b, duty_c;


/*V_high filter (5ms lowpass)*/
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
static uint16_t error_counter;
static bool pwm_enable;


/*Scope declaration*/
const uint16_t SCOPE_SIZE = 256;
ScopeMimicry scope(SCOPE_SIZE, 20);
static bool dump_scope_req;
/*Scope decimation (sampling rate reduction from the base 10 kHz control loop frequency)
- decimation = 2 -> 0.2 ms sampling -> 102 ms capture (5 periods)
- decimation = 10 -> 1ms sampling -> 512 ms capture (25 periods)
*/
const static uint32_t scope_decimation = 2; 

bool mytrigger()
{
	return (pwm_enable);
	//return true;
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

/* void init_filt_and_reg(void)
{
	pllangle.reset(0.F);
	vHigh_filter.reset(V_HIGH_MIN);
	pi_d.reset();
	pi_q.reset();
	error_counter = 0;
} */

inline void run_grid_PLL()
{	
	if (pll_on) {
		grid_w = grid_w0 + pi_pll.calculateWithReturn(0, -Vg_dq.q); // -Vq as measurement so that process error = +Vq
	} // else grid_w stays constant at w0
	else {
		grid_w = grid_w0;
	}
	grid_angle = ot_modulo_2pi(grid_angle + grid_w*Ts);
}
/*Read measurements and apply basic filters*/
inline void retrieve_analog_datas()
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
		if (V1_low_value > 1000.){
			V1_low_value = 0.; //broken measurement
		}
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
	V1_low_value = -V2_low_value -V3_low_value;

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

/*Monitor currents and go to ERROR_ST if needed. Timed out by error_counter > 2*/
inline void overcurrent_mngt()
{
	if (I1_low_value > AC_CURRENT_LIMIT || I1_low_value < -AC_CURRENT_LIMIT ||
	    I2_low_value > AC_CURRENT_LIMIT || I2_low_value < -AC_CURRENT_LIMIT ||
	    I_high > DC_CURRENT_LIMIT) {
		error_counter++;
	}
	if (error_counter > 2) {
		control_state = ERROR_ST;
	}
}

inline void stop_pwm_and_reset_states_ifnot()
{
	if (pwm_enable == true) {
		shield.power.stop(ALL);
		// reset filters and pid
		//init_filt_and_reg();
		pwm_enable = false;
	}
}

/* inline void control_torque()
{
	angle_4_control = angle_filtered;
	Idq_ref.q = manual_Iq_ref;
	if (Idq_ref.q > Iq_max) {
		Idq_ref.q = Iq_max;
	}
	if (Idq_ref.q < -Iq_max) {
		Idq_ref.q = -Iq_max;
	}
	Idq_ref.d = 0.0F;
	Iabc.a = I1_low_value;
	Iabc.b = I2_low_value;
	Iabc.c = -(Iabc.a + Iabc.b);
	Idq = Transform::to_dqo(Iabc, angle_4_control);
	Vdq.d = pi_d.calculateWithReturn(Idq_ref.d, Idq.d);
	Vdq.q = pi_q.calculateWithReturn(Idq_ref.q, Idq.q);
	Vdq.o = 0.0F;
	Vabc = Transform::to_threephase(Vdq, angle_4_control);
} */

/* Convert Vi_abc voltages to duty cycle using Vdc inverse, including saturations*/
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

void start_pwms_ifnot()
{
	if (!pwm_enable) {
		pwm_enable = true;
		shield.power.start(ALL);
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

	// scope configuration
	scope.connectChannel(V1_low_value, "V1_low");
	scope.connectChannel(V2_low_value, "V2_low");
	scope.connectChannel(V3_low_value, "V3_low");
	// Clarke and Park transformed voltages
	scope.connectChannel(Vg_alpha, "TVg_alpha");
	scope.connectChannel(Vg_beta, "TVg_beta");
	scope.connectChannel(Vg_d, "TVg_d");
	scope.connectChannel(Vg_q, "TVg_q");
	// scope.connectChannel(V2_low_dc, "TV2_low_dc");
	// scope.connectChannel(V3_low_dc, "TV3_low_dc");
	scope.connectChannel(I1_low_value, "I1_low_value");
	scope.connectChannel(I2_low_value, "I2_low_value");
	scope.connectChannel(I3_low_value, "I3_low_value");

	scope.connectChannel(Vi_a, "Vi_a");
	scope.connectChannel(Vi_b, "Vi_b");
	scope.connectChannel(Vi_c, "Vi_c");
	scope.connectChannel(duty_a, "duty_a");
	scope.connectChannel(duty_b, "duty_b");
	scope.connectChannel(duty_c, "duty_c");

	scope.connectChannel(V_high_filtered, "V_high_f");
    scope.connectChannel(I_high, "I_high_value");
	// Frequency and angle of PLL
	scope.connectChannel(grid_w, "w");
	scope.connectChannel(grid_angle, "angle");


	/*PLL setup*/
	// parameters of the pll pi controller
    pi_pll_params.Ts = Ts;
    pi_pll_params.Td = 0.0;
    pi_pll_params.N = 1;
    pi_pll_params.Ti = Kp_pll / Ki_pll;
    pi_pll_params.Kp = Kp_pll;
    pi_pll_params.lower_bound = -1.0F * grid_w0;
    pi_pll_params.upper_bound = 1.0F * grid_w0;

    pi_pll.init(pi_pll_params);
    pi_pll.reset(0.0);
	
	scope.set_trigger(&mytrigger);
	scope.set_delay(0.0);
	scope.start();

	/* Initialize values */
	//init_filt_and_reg();
	init_variables();
	spin.led.turnOn();

	// Declare tasks
	uint32_t background_task_number = task.createBackground(loop_background_task);
	uint32_t app_task_number = task.createBackground(application_task);
	task.createCritical(loop_critical_task, control_task_period);
	// Finally, start tasks
	task.startBackground(background_task_number);
	task.startBackground(app_task_number);
	task.startCritical();
}

//--------------LOOP FUNCTIONS--------------------------------

/* User interface input task (read characters on serial link) */
void loop_background_task()
{
	// Task content
	received_serial_char = console_getchar();
	switch (received_serial_char) {
	case 'h':
		printk("help\n");
		break;
	// Operation mode
	case 'p':
		printk("power asked\n");
		request_mode = POWER_REQ;
		scope.start();
		break;
	case 'i':
		printk("idle asked\n");
		request_mode = IDLE_REQ;
		break;
	// PLL
	case 'l':
		if (pll_on) pll_on = false;
		else (pll_on) = true;
		printk("PLL toggled %s\n", pll_on ? "ON" : "OFF");
		break;
	// Setpoint changes
	case 'u':
		printk("Voltage setpoint UP\n");
        Vi_d_setpoint += V_step1; // fine step
        break;
    case 'j':
		printk("Voltage setpoint DOWN\n");
        Vi_d_setpoint -= V_step1; // fine step
        break;
    case 'd':
		printk("Voltage setpoint UP++\n");
        Vi_d_setpoint += V_step2; // coarse step
        break;
    case 'c':
		printk("Voltage setpoint DOWN--\n");
        Vi_d_setpoint -= V_step2; // coarse step
        break;
	// Scope
	case 'r':
		dump_scope_req = true;
	case 'q':
		/* relaunch scope acquisition */
		scope.start();
		break;
	}
}

void application_task()
{
	printk("R%d S%d|", request_mode, control_state);
	printk("PLL%d %5.1f|", pll_on, (double)grid_w);
	printk("Vi* %.2f|", (double)Vi_d_setpoint);
	printk("%7.2f:", (double)I1_low_value);
	printk("%7.2f (%4.2f)|", (double)V1_low_value, (double)V1_low_dc);
	printk("%7.2f:", (double)I2_low_value);
	printk("%7.2f (%4.2f)|", (double)V2_low_value, (double)V2_low_dc);
	printk("%7.2f:", (double)I3_low_value);
	printk("%7.2f (%4.2f)|", (double)V3_low_value, (double)V3_low_dc);
	printk("%7.2f:", (double)I_high);
	printk("%7.2f\n", (double)V_high);

	if (dump_scope_req) {
		dump_scope_datas(scope);
		dump_scope_req = false;
	}
	
	/* Control state change logic, based on mode request. Notice that critical loop can make other changes!*/
	switch (control_state) {
	case IDLE_ST:
		if ((request_mode == POWER_REQ) && (V_high_filtered > V_HIGH_MIN)) {
			control_state = POWER_ST;
		}
		break;

	case POWER_ST:
		if (request_mode == IDLE_REQ) {
			control_state = IDLE_ST;
		}
		break;

	case ERROR_ST:
		if (request_mode == IDLE_REQ) {
			error_counter = 0;
			control_state = IDLE_ST;
		}
		break;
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

void loop_critical_task()
{
	counter_time++;
	counter_time_f = counter_time*Ts;

	retrieve_analog_datas();
	run_grid_PLL();
	Vg_abc.a = V1_low_value;
	Vg_abc.b = V2_low_value;
	Vg_abc.c = V3_low_value;
	// Transform voltage
	Vg_clarke = Transform::clarke(Vg_abc);
	Vg_dq = Transform::rotation_to_dqo(Vg_clarke, grid_angle);

	overcurrent_mngt();

	switch (control_state) {
	case IDLE_ST:
		stop_pwm_and_reset_states_ifnot();
		break;
	case ERROR_ST:
		stop_pwm_and_reset_states_ifnot();
		break;
	case POWER_ST:
		//control_torque();
		apply_duties();
		start_pwms_ifnot();
		break;
	}

	Vi_dq.d = Vi_d_setpoint;
	Vi_dq.q = 0.0F;
	Vi_abc = Transform::to_threephase(Vi_dq, grid_angle);
	compute_duties();

	if (counter_time % scope_decimation == 0) {
		Vg_alpha = Vg_clarke.alpha;
		Vg_beta = Vg_clarke.beta;
		Vg_d = Vg_dq.d;
		Vg_q = Vg_dq.q;
		Vi_a = Vi_abc.a;
		Vi_b = Vi_abc.b;
		Vi_c = Vi_abc.c;
		duty_a = duty_abc.a;
		duty_b = duty_abc.b;
		duty_c = duty_abc.c;
		scope.acquire();
	}
}

int main(void)
{
	setup_routine();

	return 0;
}