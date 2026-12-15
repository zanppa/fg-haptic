#include "../fg-haptic-controller.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK(condition) \
	do { \
		if (!(condition)) { \
			fprintf(stderr, "Test failed at %s:%d: %s\n", __FILE__, __LINE__, #condition); \
			return -1; \
		} \
	} while (0)

static bool near(float actual, float expected)
{
	return fabsf(actual - expected) < 0.01f;
}

static int test_mapped_force_filter_and_state(void)
{
	FgHapticDevice device;
	FgHapticEffectParams previous = {0};
	FgHapticEffectActions actions;
	FgInputFrame input = {0};

	fg_haptic_device_init_defaults(&device, 1, 2);
	device.supported = SDL_HAPTIC_CONSTANT;
	device.lowpass = 50.0f;
	device.pilot_gain = 0.5f;
	device.stick_gain = 0.25f;
	device.stick_mode = FG_HAPTIC_MODE_ALTERNATE;
	device.pilot_axes[0] = 0;
	device.pilot_axes[1] = 1;
	device.pilot_axes[2] = 2;
	device.pilot_invert[0] = 1;
	device.pilot_invert[1] = -1;
	device.pilot_invert[2] = 1;
	device.stick_axes[0] = 1;
	device.stick_axes[1] = 0;
	device.stick_axes[2] = 2;
	device.stick_invert[0] = 1;
	device.stick_invert[1] = -1;
	device.stick_invert[2] = 1;
	device.effectId[FG_HAPTIC_EFFECT_CONST_X] = 0;
	device.effectId[FG_HAPTIC_EFFECT_CONST_Y] = 1;
	previous.force.f[0] = 100.0f;
	previous.force.f[1] = -200.0f;
	previous.force.f[2] = 300.0f;
	input.pilot[0] = 0.5f;
	input.pilot[1] = 0.5f;
	input.pilot[2] = 1.0f;
	input.stick_alt[0] = 0.4f;
	input.stick_alt[1] = 0.2f;
	input.stick_alt[2] = 0.9f;
	input.rumble_period = 0.0f;

	fg_haptic_controller_calculate_device(&device, &input, &previous, 50, 1000, false, &actions);

	CHECK(near(device.params.force.f[0], 3326.0f));
	CHECK(near(device.params.force.f[1], -2557.0f));
	CHECK(near(device.params.force.f[2], 150.0f));
	CHECK(device.effect[FG_HAPTIC_EFFECT_CONST_X].constant.level == 3326);
	CHECK(device.effect[FG_HAPTIC_EFFECT_CONST_Y].constant.level ==
	      (signed short)device.params.force.f[1]);
	CHECK(actions.effect[FG_HAPTIC_EFFECT_CONST_X] == FG_HAPTIC_ACTION_UPDATE);
	CHECK(actions.effect[FG_HAPTIC_EFFECT_CONST_Y] == FG_HAPTIC_ACTION_UPDATE);
	CHECK(actions.effect[FG_HAPTIC_EFFECT_CONST_Z] == FG_HAPTIC_ACTION_NONE);
	CHECK(device.params.rumble_period == 0.0f);
	return 0;
}

static int test_spring_mapping_and_zero_time_constant(void)
{
	FgHapticDevice device;
	FgHapticEffectParams previous = {0};
	FgHapticEffectActions actions;
	FgInputFrame input = {0};

	fg_haptic_device_init_defaults(&device, 1, 1);
	device.lowpass = 0.0f;
	device.stick_gain = 0.5f;
	device.effectId[FG_HAPTIC_EFFECT_SPRING] = 4;
	device.stick_axes[1] = 1;
	device.effect[FG_HAPTIC_EFFECT_SPRING].condition.center[1] = 123;
	input.stick[0] = 0.2f;
	input.trim[0] = 0.25f;
	previous.coeff[0] = 0.75f;

	fg_haptic_controller_calculate_device(&device, &input, &previous, 0, 0, true, &actions);

	CHECK(near(device.params.coeff[0], 0.1f));
	CHECK(device.effect[FG_HAPTIC_EFFECT_SPRING].condition.left_coeff[0] == 3276);
	CHECK(device.effect[FG_HAPTIC_EFFECT_SPRING].condition.center[0] == 8191);
	CHECK(device.effect[FG_HAPTIC_EFFECT_SPRING].condition.center[1] == 123);
	CHECK(actions.effect[FG_HAPTIC_EFFECT_SPRING] == FG_HAPTIC_ACTION_RUN);
	CHECK(isfinite(device.params.coeff[0]));
	return 0;
}

static int test_rumble_and_shaker_edges(void)
{
	FgHapticDevice device;
	FgHapticEffectParams previous = {0};
	FgHapticEffectActions actions;
	FgInputFrame input = {0};

	fg_haptic_device_init_defaults(&device, 1, 3);
	device.rumble_mode = FG_HAPTIC_MODE_ALTERNATE;
	device.effectId[FG_HAPTIC_EFFECT_GROUND_NOTCH] = 5;
	device.effectId[FG_HAPTIC_EFFECT_STICK_SHAKER] = 6;
	input.rumble_period = 100.0f;
	input.shaker_trigger = 1;

	fg_haptic_controller_calculate_device(&device, &input, &previous, 10, 1000, false, &actions);
	CHECK(device.effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.period == 100);
	CHECK(actions.effect[FG_HAPTIC_EFFECT_GROUND_NOTCH] == FG_HAPTIC_ACTION_RUN);
	CHECK(actions.effect[FG_HAPTIC_EFFECT_STICK_SHAKER] == FG_HAPTIC_ACTION_RUN);
	CHECK(device.params.shaker_trigger == 1);

	previous = device.params;
	input.rumble_period = 0.0f;
	input.shaker_trigger = 0;
	fg_haptic_controller_calculate_device(&device, &input, &previous, 10, 1010, false, &actions);
	CHECK(actions.effect[FG_HAPTIC_EFFECT_GROUND_NOTCH] == FG_HAPTIC_ACTION_STOP);
	CHECK(actions.effect[FG_HAPTIC_EFFECT_STICK_SHAKER] == FG_HAPTIC_ACTION_STOP);
	CHECK(device.params.shaker_trigger == 0);
	return 0;
}

static int test_normal_rumble_pulse(void)
{
	FgHapticDevice device;
	FgHapticEffectParams previous = {0};
	FgHapticEffectActions actions;
	FgInputFrame input = {0};

	fg_haptic_device_init_defaults(&device, 1, 2);
	device.supported = SDL_HAPTIC_CONSTANT;
	device.effectId[FG_HAPTIC_EFFECT_CONST_Y] = 3;
	input.rumble_period = 100.0f;

	fg_haptic_controller_calculate_device(&device, &input, &previous, 10, 101, false, &actions);
	CHECK(device.last_rumble == 101);
	CHECK(device.effect[FG_HAPTIC_EFFECT_CONST_Y].constant.level == 8190);
	CHECK(actions.effect[FG_HAPTIC_EFFECT_CONST_Y] == FG_HAPTIC_ACTION_UPDATE);

	previous = device.params;
	fg_haptic_controller_calculate_device(&device, &input, &previous, 10, 150, false, &actions);
	CHECK(device.last_rumble == 101);
	CHECK(device.effect[FG_HAPTIC_EFFECT_CONST_Y].constant.level == 0);
	return 0;
}

static int test_closed_device_state_reset(void)
{
	FgHapticController controller = {0};
	FgHapticDevice device;
	FgHapticDevices devices = {0};
	FgInputFrame input = {0};

	fg_haptic_device_init_defaults(&device, 1, 2);
	device.params.force.f[0] = 100.0f;
	devices.items = &device;
	devices.count = 1;
	CHECK(fg_haptic_controller_init(&controller, 1));
	CHECK(fg_haptic_controller_step(&controller, &devices, &input, 0, 0, false));
	CHECK(device.params.force.f[0] == 0.0f);
	fg_haptic_controller_close(&controller);
	return 0;
}

int main(void)
{
	CHECK(test_mapped_force_filter_and_state() == 0);
	CHECK(test_spring_mapping_and_zero_time_constant() == 0);
	CHECK(test_rumble_and_shaker_edges() == 0);
	CHECK(test_normal_rumble_pulse() == 0);
	CHECK(test_closed_device_state_reset() == 0);
	printf("Haptic controller tests passed\n");
	return 0;
}
