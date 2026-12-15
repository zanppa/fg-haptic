#include "../fg-haptic-devices.h"

#include <stdio.h>
#include <string.h>

#define CHECK(condition) \
	do { \
		if (!(condition)) { \
			fprintf(stderr, "Test failed at %s:%d: %s\n", __FILE__, __LINE__, #condition); \
			return -1; \
		} \
	} while (0)

static int test_default_configuration(void)
{
	FgHapticDevice device;

	memset(&device, 0xA5, sizeof(device));
	fg_haptic_device_init_defaults(&device, 3, 2);

	CHECK(device.num == 3);
	CHECK(device.axes == 2);
	CHECK(device.effectId[FG_HAPTIC_EFFECT_CONST_X] == -1);
	CHECK(device.effectId[FG_HAPTIC_EFFECT_DAMPING] == -1);
	CHECK(device.stick_axes[0] == 0 && device.stick_axes[1] == 1);
	CHECK(device.stick_axes[2] == -1);
	CHECK(device.pilot_axes[0] == -1 && device.pilot_axes[1] == -1);
	CHECK(device.pilot_axes[2] == 1);
	CHECK(device.stick_invert[0] == 1 && device.stick_invert[2] == 1);
	CHECK(device.pilot_invert[0] == 1 && device.pilot_invert[2] == 1);
	CHECK(device.gain == 1.0f && device.autocenter == 0.0f);
	CHECK(device.pilot_gain == 0.3f && device.stick_gain == 1.0f);
	CHECK(device.shaker_gain == 0.4f && device.shaker_period == 100);
	CHECK(device.rumble_gain == 0.25f && device.lowpass == 50.0f);
	CHECK(device.stick_mode == FG_HAPTIC_MODE_NORMAL);
	CHECK(device.rumble_mode == FG_HAPTIC_MODE_NORMAL);
	CHECK(device.effect[FG_HAPTIC_EFFECT_SPRING].type == 0);

	fg_haptic_device_init_defaults(&device, 1, FG_HAPTIC_AXES + 4);
	CHECK(device.axes == FG_HAPTIC_AXES);
	CHECK(device.stick_axes[2] == 2);

	fg_haptic_device_init_defaults(NULL, 1, 0);
	return 0;
}

int main(void)
{
	if (test_default_configuration() != 0)
		return 1;
	printf("Haptic device setup tests passed\n");
	return 0;
}
