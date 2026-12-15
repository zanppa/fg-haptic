#include "fg-haptic-devices.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <SDL2/SDL.h>

void fg_haptic_device_init_defaults(FgHapticDevice *device, unsigned int number, unsigned int axes)
{
	if (!device)
		return;

	memset(device, 0, sizeof(*device));
	device->num = number;
	device->axes = axes > FG_HAPTIC_AXES ? FG_HAPTIC_AXES : axes;
	for (int effect = 0; effect < FG_HAPTIC_EFFECT_COUNT; effect++)
		device->effectId[effect] = -1;

	for (int axis = 0; axis < FG_HAPTIC_AXES; axis++) {
		device->stick_axes[axis] = axis < (int)device->axes ? (signed char)axis : -1;
		device->stick_invert[axis] = 1;
		device->pilot_axes[axis] = -1;
		device->pilot_invert[axis] = 1;
	}
	device->pilot_axes[2] = 1;

	device->autocenter = 0.0f;
	device->gain = 1.0f;
	device->pilot_gain = 0.3f;
	device->stick_gain = 1.0f;
	device->stick_mode = FG_HAPTIC_MODE_NORMAL;
	device->shaker_gain = 0.4f;
	device->shaker_period = 100;
	device->shaker_dir = 0;
	device->rumble_gain = 0.25f;
	device->rumble_mode = FG_HAPTIC_MODE_NORMAL;
	device->lowpass = 50.0f;
}

static void print_supported(SDL_Haptic *haptic)
{
	unsigned int supported = SDL_HapticQuery(haptic);
	printf("\tDevice has %d haptic axis\n", SDL_HapticNumAxes(haptic));
	printf("\tSupported effects [%d effects, %d playing]:\n", SDL_HapticNumEffects(haptic), SDL_HapticNumEffectsPlaying(haptic));
	if (supported & SDL_HAPTIC_CONSTANT) printf("\t\tconstant\n");
	if (supported & SDL_HAPTIC_SINE) printf("\t\tsine\n");
	if (supported & SDL_HAPTIC_TRIANGLE) printf("\t\ttriangle\n");
	if (supported & SDL_HAPTIC_SAWTOOTHUP) printf("\t\tsawtoothup\n");
	if (supported & SDL_HAPTIC_SAWTOOTHDOWN) printf("\t\tsawtoothdown\n");
	if (supported & SDL_HAPTIC_RAMP) printf("\t\tramp\n");
	if (supported & SDL_HAPTIC_FRICTION) printf("\t\tfriction\n");
	if (supported & SDL_HAPTIC_SPRING) printf("\t\tspring\n");
	if (supported & SDL_HAPTIC_DAMPER) printf("\t\tdamper\n");
	if (supported & SDL_HAPTIC_INERTIA) printf("\t\tinertia\n");
	if (supported & SDL_HAPTIC_CUSTOM) printf("\t\tcustom\n");
	printf("\tSupported capabilities:\n");
	if (supported & SDL_HAPTIC_GAIN) printf("\t\tgain\n");
	if (supported & SDL_HAPTIC_AUTOCENTER) printf("\t\tautocenter\n");
	if (supported & SDL_HAPTIC_STATUS) printf("\t\tstatus\n");
}

bool fg_haptic_devices_open(FgHapticDevices *devices)
{
	if (!devices || devices->items || devices->count != 0)
		return false;

	if (SDL_Init(SDL_INIT_TIMER | SDL_INIT_JOYSTICK | SDL_INIT_HAPTIC) < 0) {
		fprintf(stderr, "Could not initialize SDL: %s\n", SDL_GetError());
		return false;
	}

	int count = SDL_NumHaptics();
	if (count < 0) {
		fprintf(stderr, "Could not enumerate haptic devices: %s\n", SDL_GetError());
		return false;
	}
	printf("%d Haptic devices detected.\n", count);
	if (count == 0) {
		SDL_ClearError();
		return true;
	}

	devices->items = calloc((size_t)count, sizeof(*devices->items));
	if (!devices->items) {
		fprintf(stderr, "Fatal error: Could not allocate memory for devices!\n");
		return false;
	}
	devices->count = count;

	for (int i = 0; i < count; i++) {
		SDL_Haptic *haptic = SDL_HapticOpen(i);
		FgHapticDevice *device = &devices->items[i];
		if (!haptic) {
			device->num = (unsigned int)i + 1;
			for (int effect = 0; effect < FG_HAPTIC_EFFECT_COUNT; effect++)
				device->effectId[effect] = -1;
			fprintf(stderr, "Unable to open haptic device %d: %s\n", i, SDL_GetError());
			continue;
		}

		fg_haptic_device_init_defaults(device, (unsigned int)i + 1,
					       (unsigned int)SDL_HapticNumAxes(haptic));
		device->device = haptic;
		device->open = true;
		print_supported(haptic);
		const char *name = SDL_HapticName(i);
		if (name)
			snprintf(device->name, sizeof(device->name), "%s", name);
		else
			snprintf(device->name, sizeof(device->name), "Haptic device %d", i + 1);

		for (int previous = 0; previous < i; previous++) {
			if (strcmp(device->name, devices->items[previous].name) == 0) {
				size_t length = strlen(device->name);
				if (length < FG_HAPTIC_NAME_LENGTH - 2) {
					device->name[length] = ' ';
					device->name[length + 1] = '1' + i;
				} else {
					device->name[FG_HAPTIC_NAME_LENGTH - 2] = ' ';
					device->name[FG_HAPTIC_NAME_LENGTH - 1] = '1' + i;
				}
			}
		}

		printf("Device %d name is %s\n", device->num, device->name);
		device->supported = SDL_HapticQuery(haptic);
		device->numEffects = SDL_HapticNumEffects(haptic);
		device->numEffectsPlaying = SDL_HapticNumEffectsPlaying(haptic);
	}

	SDL_ClearError();
	return true;
}

void fg_haptic_devices_close(FgHapticDevices *devices)
{
	if (!devices)
		return;
	for (int i = 0; i < devices->count; i++) {
		if (devices->items[i].device)
			SDL_HapticClose(devices->items[i].device);
	}
	free(devices->items);
	devices->items = NULL;
	devices->count = 0;
}

void fg_haptic_devices_stop_all(FgHapticDevices *devices)
{
	if (!devices || devices->count < 0 || (devices->count > 0 && !devices->items))
		return;
	for (int i = 0; i < devices->count; i++) {
		if (devices->items[i].device && devices->items[i].open)
			SDL_HapticStopAll(devices->items[i].device);
	}
}

void fg_haptic_devices_create_effects(FgHapticDevices *devices)
{
	if (!devices || (devices->count > 0 && !devices->items))
		return;
	FgHapticDevice *items = devices->items;
	int device_count = devices->count;

	for (int i = 0; i < device_count; i++) {
		if (!items[i].device || !items[i].open)
			continue;

		// Delete existing effects
		for (int x = 0; x < SDL_HapticNumEffects(items[i].device); x++) {
			SDL_HapticDestroyEffect(items[i].device, x);
			if (x < sizeof(items[i].effectId) / sizeof(items[i].effectId[0])) {
				items[i].effectId[x] = -1;
			}
		}

		memset(&items[i].effect[0], 0, sizeof(SDL_HapticEffect) * FG_HAPTIC_EFFECT_COUNT);

		printf("Creating effects for device %d\n", i + 1);

		// Set autocenter and gain
		if (items[i].supported & SDL_HAPTIC_AUTOCENTER)
			SDL_HapticSetAutocenter(items[i].device, items[i].autocenter * 100);

		if (items[i].supported & SDL_HAPTIC_GAIN)
			SDL_HapticSetGain(items[i].device, items[i].gain * 100);

		// Spring effect for stick forces (normal mode)
		if (items[i].supported & SDL_HAPTIC_SPRING && items[i].stick_gain > 0.001 && items[i].stick_mode == FG_HAPTIC_MODE_NORMAL) {
			printf("\tSpring effect\n");
			items[i].effect[FG_HAPTIC_EFFECT_SPRING].type = SDL_HAPTIC_SPRING;
			items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.length = SDL_HAPTIC_INFINITY;

			for(int j = 0; j < FG_HAPTIC_AXES; j++) {
				items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.left_sat[j] = 0xFFFF;
				items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.right_sat[j] = 0xFFFF;
				items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.left_coeff[j] = 0;
				items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.right_coeff[j] = 0;
				items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.deadband[j] = 0;
				items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.center[j] = 0;
			}

			items[i].effectId[FG_HAPTIC_EFFECT_SPRING] = SDL_HapticNewEffect(items[i].device, &items[i].effect[FG_HAPTIC_EFFECT_SPRING]);
			if (items[i].effectId[FG_HAPTIC_EFFECT_SPRING] < 0) {
				printf("UPLOADING EFFECT ERROR: %s\n", SDL_GetError());
				items[i].effectId[FG_HAPTIC_EFFECT_SPRING] = -1;
				//items[i].supported &= ~SDL_HAPTIC_SPRING;
			}
		}

		// Stick shaker
		if (items[i].supported & SDL_HAPTIC_SINE && items[i].shaker_gain > 0.001) {
			printf("\tStick shaker\n");
			items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER].type = SDL_HAPTIC_SINE;
			items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER].periodic.direction.type = SDL_HAPTIC_POLAR;
			items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER].periodic.direction.dir[0] = items[i].shaker_dir;
			items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER].periodic.direction.dir[1] = 0;
			items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER].periodic.direction.dir[2] = 0;
			items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER].periodic.length = SDL_HAPTIC_INFINITY;
			items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER].periodic.period = items[i].shaker_period;
			items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER].periodic.magnitude = 32767 * items[i].shaker_gain;
			items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER].periodic.attack_length = 300;	// 0.3 sec fade in
			items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER].periodic.fade_length = 300;	// 0.3 sec fade out

			items[i].effectId[FG_HAPTIC_EFFECT_STICK_SHAKER] = SDL_HapticNewEffect(items[i].device, &items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER]);
			if (items[i].effectId[FG_HAPTIC_EFFECT_STICK_SHAKER] < 0) {
				printf("UPLOADING EFFECT ERROR: %s\n", SDL_GetError());
				items[i].effectId[FG_HAPTIC_EFFECT_STICK_SHAKER] = -1;
				//items[i].supported &= ~SDL_HAPTIC_SINE;
			}
		}

		// Ground (asphalt) rumble effect
		if (items[i].supported & SDL_HAPTIC_SAWTOOTHDOWN && items[i].rumble_gain > 0.001) {
			printf("\tGround rumble\n");
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].type = SDL_HAPTIC_SAWTOOTHDOWN;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.direction.type = SDL_HAPTIC_POLAR;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.direction.dir[0] = 0;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.direction.dir[1] = 0;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.direction.dir[2] = 0;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.length = SDL_HAPTIC_INFINITY;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.delay = 0;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.period = 1000;	// Temporary placeholder 1 s
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.magnitude = (int)(items[i].rumble_gain * 32767);
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.offset = items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.magnitude / 2;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.phase = 0;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.attack_length = 0;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.attack_level = 0;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.fade_length = 0;
			items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.fade_level = 0;

			items[i].effectId[FG_HAPTIC_EFFECT_GROUND_NOTCH] = SDL_HapticNewEffect(items[i].device, &items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH]);
			if (items[i].effectId[FG_HAPTIC_EFFECT_GROUND_NOTCH] < 0) {
				printf("UPLOADING GROUND RUMBLE EFFECT ERROR: %s\n", SDL_GetError());
				items[i].effectId[FG_HAPTIC_EFFECT_GROUND_NOTCH] = -1;
				//items[i].supported &= ~SDL_HAPTIC_CONSTANT;
			}
		}

		// X axis
		if (items[i].supported & SDL_HAPTIC_CONSTANT && items[i].axes > 0) {
			items[i].effect[FG_HAPTIC_EFFECT_CONST_X].type = SDL_HAPTIC_CONSTANT;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_X].constant.direction.type = SDL_HAPTIC_CARTESIAN;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_X].constant.direction.dir[0] = 1;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_X].constant.direction.dir[1] = 0;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_X].constant.direction.dir[2] = 0;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_X].constant.length = SDL_HAPTIC_INFINITY;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_X].constant.level = 0x7000;

			items[i].effectId[FG_HAPTIC_EFFECT_CONST_X] = SDL_HapticNewEffect(items[i].device, &items[i].effect[FG_HAPTIC_EFFECT_CONST_X]);
			if (items[i].effectId[FG_HAPTIC_EFFECT_CONST_X] < 0) {
				printf("UPLOADING CONST_X EFFECT ERROR: %s\n", SDL_GetError());
				items[i].effectId[FG_HAPTIC_EFFECT_CONST_X] = -1;
				// items[i].supported &= ~SDL_HAPTIC_CONSTANT;
			}
			printf("\tConstant force X\n");
		}
		// Y axis
		if (items[i].supported & SDL_HAPTIC_CONSTANT && items[i].axes > 1) {
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Y].type = SDL_HAPTIC_CONSTANT;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Y].constant.direction.type = SDL_HAPTIC_CARTESIAN;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Y].constant.direction.dir[0] = 0;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Y].constant.direction.dir[1] = -1;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Y].constant.direction.dir[2] = 0;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Y].constant.length = SDL_HAPTIC_INFINITY;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Y].constant.level = 0x7000;

			items[i].effectId[FG_HAPTIC_EFFECT_CONST_Y] = SDL_HapticNewEffect(items[i].device, &items[i].effect[FG_HAPTIC_EFFECT_CONST_Y]);
			if (items[i].effectId[FG_HAPTIC_EFFECT_CONST_Y] < 0) {
				printf("UPLOADING CONST_Y EFFECT ERROR: %s\n", SDL_GetError());
				items[i].effectId[FG_HAPTIC_EFFECT_CONST_Y] = -1;
				// items[i].supported &= ~SDL_HAPTIC_CONSTANT;
			}
			printf("\tConstant force Y\n");
		}
		// Z axis
		if (items[i].supported & SDL_HAPTIC_CONSTANT && items[i].axes > 2) {
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Z].type = SDL_HAPTIC_CONSTANT;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Z].constant.direction.type = SDL_HAPTIC_CARTESIAN;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Z].constant.direction.dir[0] = 0;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Z].constant.direction.dir[1] = 0;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Z].constant.direction.dir[2] = 1;	// Up?
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Z].constant.length = SDL_HAPTIC_INFINITY;
			items[i].effect[FG_HAPTIC_EFFECT_CONST_Z].constant.level = 0x1000;

			items[i].effectId[FG_HAPTIC_EFFECT_CONST_Z] = SDL_HapticNewEffect(items[i].device, &items[i].effect[FG_HAPTIC_EFFECT_CONST_Z]);
			if (items[i].effectId[FG_HAPTIC_EFFECT_CONST_Z] < 0) {
				printf("UPLOADING CONST_Z EFFECT ERROR: %s\n", SDL_GetError());
				items[i].effectId[FG_HAPTIC_EFFECT_CONST_Z] = -1;
				// items[i].supported &= ~SDL_HAPTIC_CONSTANT;
			}
			printf("\tConstant force Z\n");
		}

		// Friction effect, force opposing stick movement (static friction), currently constant gain for all axis
		if (items[i].supported & SDL_HAPTIC_FRICTION && items[i].friction > 0.001) {
			printf("\tFriction effect\n");
			items[i].effect[FG_HAPTIC_EFFECT_FRICTION].type = SDL_HAPTIC_FRICTION;
			items[i].effect[FG_HAPTIC_EFFECT_FRICTION].condition.length = SDL_HAPTIC_INFINITY;

			for(int j = 0; j < FG_HAPTIC_AXES; j++) {
				items[i].effect[FG_HAPTIC_EFFECT_FRICTION].condition.left_sat[j] = 0xFFFF;
				items[i].effect[FG_HAPTIC_EFFECT_FRICTION].condition.right_sat[j] = 0xFFFF;
				items[i].effect[FG_HAPTIC_EFFECT_FRICTION].condition.left_coeff[j] = 32760 * items[i].friction;
				items[i].effect[FG_HAPTIC_EFFECT_FRICTION].condition.right_coeff[j] = 32760 * items[i].friction;
				items[i].effect[FG_HAPTIC_EFFECT_FRICTION].condition.deadband[j] = 0;
				items[i].effect[FG_HAPTIC_EFFECT_FRICTION].condition.center[j] = 0;
			}

			items[i].effectId[FG_HAPTIC_EFFECT_FRICTION] = SDL_HapticNewEffect(items[i].device, &items[i].effect[FG_HAPTIC_EFFECT_FRICTION]);
			if (items[i].effectId[FG_HAPTIC_EFFECT_FRICTION] < 0) {
				printf("UPLOADING EFFECT ERROR: %s\n", SDL_GetError());
				items[i].effectId[FG_HAPTIC_EFFECT_FRICTION] = -1;
			}
		}

		// Damping effect, force opposing stick velocity (higher velocity -> more force needed), constant gain in all axis
		if (items[i].supported & SDL_HAPTIC_DAMPER && items[i].damping > 0.001) {
			printf("\tDamping effect\n");
			items[i].effect[FG_HAPTIC_EFFECT_DAMPING].type = SDL_HAPTIC_DAMPER;
			items[i].effect[FG_HAPTIC_EFFECT_DAMPING].condition.length = SDL_HAPTIC_INFINITY;

			for(int j = 0; j < FG_HAPTIC_AXES; j++) {
				items[i].effect[FG_HAPTIC_EFFECT_DAMPING].condition.left_sat[j] = 0xFFFF;
				items[i].effect[FG_HAPTIC_EFFECT_DAMPING].condition.right_sat[j] = 0xFFFF;
				items[i].effect[FG_HAPTIC_EFFECT_DAMPING].condition.left_coeff[j] = 32760 * items[i].damping;
				items[i].effect[FG_HAPTIC_EFFECT_DAMPING].condition.right_coeff[j] = 32760 * items[i].damping;
				items[i].effect[FG_HAPTIC_EFFECT_DAMPING].condition.deadband[j] = 0;
				items[i].effect[FG_HAPTIC_EFFECT_DAMPING].condition.center[j] = 0;
			}

			items[i].effectId[FG_HAPTIC_EFFECT_DAMPING] = SDL_HapticNewEffect(items[i].device, &items[i].effect[FG_HAPTIC_EFFECT_DAMPING]);
			if (items[i].effectId[FG_HAPTIC_EFFECT_DAMPING] < 0) {
				printf("UPLOADING EFFECT ERROR: %s\n", SDL_GetError());
				items[i].effectId[FG_HAPTIC_EFFECT_DAMPING] = -1;
			}
		}

	}
}


