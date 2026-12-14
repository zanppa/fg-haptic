// Haptic
#include <stdlib.h>
#include <SDL2/SDL.h>
#include <SDL2/SDL_haptic.h>
#include "fg-network.h"
#include "fg-protocol.h"

#include <stdio.h>		/* printf */
#include <string.h>		/* strstr */
#include <ctype.h>		/* isdigit */

#include <stdbool.h>		/* bool */
#include <math.h>
#include <stdint.h>

#include <signal.h>

#include <time.h>

/* From fgfsclient */
#include <errno.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/time.h>
#include <stdarg.h>

/* #define DFLTHOST        "localhost" */
#define DFLTPORT        5401

#define NAMELEN		30

#define DISCONNECT_TIMEOUT	5	// After 5 seconds of no data (after valid data) consider fgfs closed (ms)
#define AXES		3	// Maximum axes supported

#define CONST_X		0
#define CONST_Y		1
#define CONST_Z		2
#define SPRING		3
#define STICK_SHAKER	4
#define GROUND_NOTCH	5
#define FRICTION	6
#define DAMPING		7

#define EFFECTS		9	// Maximum effects


#define MODE_OFF	-1
#define MODE_NORMAL	0
#define MODE_ALTERNATE	1
// Effect struct definitions, used to store parameters
typedef struct __effectParams {
	float pilot[AXES];
	float stick[AXES];
	float stick_alt[AXES];
	float trim[AXES];
	int shaker_trigger;

	float rumble_period;	// Ground rumble period, 0=disable

	union  {
		struct {
			float x;		// Forces (pilot)
			float y;
			float z;
		} d;
		float f[3];
	} force;

	float coeff[AXES];	// Spring effect coefficients
} effectParams;

int num_devices;

typedef struct __hapticdevice {
	SDL_Haptic *device;
	char name[NAMELEN + 1];	// Name
	unsigned int num;	// Num of this device
	unsigned int supported;	// Capabilities
	unsigned int axes;	// Count of axes
	unsigned int numEffects, numEffectsPlaying;
	bool open;

	SDL_HapticEffect effect[EFFECTS];
	int effectId[EFFECTS];

	effectParams params;

	// Configuration
	float autocenter;
	float gain;

	unsigned short shaker_dir;
	unsigned short shaker_period;

	float pilot_gain;
	float stick_gain;
	float shaker_gain;
	float rumble_gain;
	float friction;
	float damping;

	signed char rumble_mode;
	signed char stick_mode;

	signed char pilot_axes[AXES];	// Axes mapping, -1 = not used. Pilot axis to joystick axis
	signed char stick_axes[AXES];

	signed char pilot_invert[AXES];	// 1 = non-inverted, -1 = inverted
	signed char stick_invert[AXES];

	unsigned int last_rumble;

	float lowpass;		// Low pass filter tau, in ms

} hapticDevice;

static hapticDevice *devices = NULL;
static volatile sig_atomic_t quit = 0;

/*
 * prototypes
 */
void HapticPrintSupported(SDL_Haptic * haptic);

static void request_quit(int signal)
{
	(void)signal;
	quit = 1;
}

float clamp(float x, float l, float h)
{
	return ((x) > (h) ? (h) : ((x) < (l) ? (l) : (x)));
}

bool init_haptic(void)
{
	/* Initialize the force feedbackness */
	if (SDL_Init(SDL_INIT_TIMER | SDL_INIT_JOYSTICK | SDL_INIT_HAPTIC) < 0) {
		printf("Could not initialize SDL: %s\n", SDL_GetError());
		return false;
	}

	num_devices = SDL_NumHaptics();
	if (num_devices < 0) {
		printf("Could not enumerate haptic devices: %s\n", SDL_GetError());
		return false;
	}
	printf("%d Haptic devices detected.\n", num_devices);

	devices = num_devices > 0 ? (hapticDevice *) malloc(num_devices * sizeof(hapticDevice)) : NULL;
	if (num_devices > 0 && !devices) {
		printf("Fatal error: Could not allocate memory for devices!\n");
		return false;
	}

	// Zero the effect structures, and initialize effect ids to -1 (no effect)
	if (devices)
		memset(devices, 0, num_devices * sizeof(hapticDevice));
	for (int i = 0; i < num_devices; i++) {
		for (int x = 0; x < EFFECTS; x++)
			devices[i].effectId[x] = -1;
	}

	// Parse device data
	for (int i = 0; i < num_devices; i++) {
		devices[i].num = i + 1;	// Add one, so we get around flightgear reading empty properties as 0
		devices[i].device = SDL_HapticOpen(i);

		if (devices[i].device) {
			devices[i].open = true;

			HapticPrintSupported(devices[i].device);
			// Copy devices name with ascii
			const char *p = SDL_HapticName(i);
			if (p)
				snprintf(devices[i].name, sizeof(devices[i].name), "%s", p);
			else
				snprintf(devices[i].name, sizeof(devices[i].name), "Haptic device %d", i + 1);

			// Add device number after name, if there is multiples with same name
			for (int a = 0; a < i; a++) {
				if (strcmp(devices[i].name, devices[a].name) == 0) {
					size_t len = strlen(devices[i].name);
					if (len < NAMELEN - 2) {	// Enough space to add number after name
						devices[i].name[len] = ' ';
						devices[i].name[len + 1] = '1' + i;
					} else {
						devices[i].name[NAMELEN - 2] = ' ';
						devices[i].name[NAMELEN - 1] = '1' + i;
					}
				}
			}

			printf("Device %d name is %s\n", devices[i].num, devices[i].name);

			// Capabilities
			devices[i].supported = SDL_HapticQuery(devices[i].device);
			devices[i].axes = SDL_HapticNumAxes(devices[i].device);
			if (devices[i].axes > AXES)
				devices[i].axes = AXES;
			devices[i].numEffects = SDL_HapticNumEffects(devices[i].device);
			devices[i].numEffectsPlaying = SDL_HapticNumEffectsPlaying(devices[i].device);

			// Default effect parameters
			// By default map aileron to X, elevator to Y and rudder to Z
			for (int a = 0; a < devices[i].axes; a++) {
				devices[i].stick_axes[a] = a < AXES ? a : -1;	// Only map axis that exist in the joystick
				devices[i].stick_invert[a] = 1;
				devices[i].pilot_invert[a] = 1;
			}

			// By default only Z axis is mapped to joystick Y in pilot forces
			devices[i].pilot_axes[0] = -1;	// Pilot X (sideways) to nowhere
			devices[i].pilot_axes[1] = -1;	// Pilot Y (front to back) to nowhere
			devices[i].pilot_axes[2] = 1;	// Pilot Z (up and down) to joystick Y

			devices[i].autocenter = 0.0;
			devices[i].gain = 1.0;
			devices[i].pilot_gain = 0.3;
			devices[i].stick_gain = 1.0;
			devices[i].stick_mode = MODE_NORMAL;
			devices[i].shaker_gain = 0.4;
			devices[i].shaker_period = 100.0;
			devices[i].shaker_dir = 0;
			devices[i].rumble_gain = 0.25;
			devices[i].rumble_mode = MODE_NORMAL;
			devices[i].lowpass = 50.0;

		} else {
			printf("Unable to open haptic devices %d: %s\n", i, SDL_GetError());
			devices[i].open = false;
		}
	}

	/* We only want force feedback errors. */
	SDL_ClearError();
	return true;
}

static void copy_device_to_protocol(const hapticDevice *device, FgProtocolDevice *protocol_device)
{
	memset(protocol_device, 0, sizeof(*protocol_device));
	snprintf(protocol_device->name, sizeof(protocol_device->name), "%s", device->name);
	protocol_device->number = device->num;
	protocol_device->supported = device->supported;
	protocol_device->axes = device->axes;
	protocol_device->num_effects = device->numEffects;
	protocol_device->num_effects_playing = device->numEffectsPlaying;
	protocol_device->lowpass = device->lowpass;
	protocol_device->gain = device->gain;
	protocol_device->autocenter = device->autocenter;
	protocol_device->pilot_gain = device->pilot_gain;
	protocol_device->stick_gain = device->stick_gain;
	protocol_device->shaker_gain = device->shaker_gain;
	protocol_device->rumble_gain = device->rumble_gain;
	protocol_device->friction = device->friction;
	protocol_device->damping = device->damping;
	protocol_device->shaker_direction = device->shaker_dir;
	protocol_device->shaker_period = device->shaker_period;
	protocol_device->rumble_mode = device->rumble_mode;
	protocol_device->stick_mode = device->stick_mode;
	memcpy(protocol_device->pilot_axes, device->pilot_axes, sizeof(device->pilot_axes));
	memcpy(protocol_device->stick_axes, device->stick_axes, sizeof(device->stick_axes));
	memcpy(protocol_device->pilot_invert, device->pilot_invert, sizeof(device->pilot_invert));
	memcpy(protocol_device->stick_invert, device->stick_invert, sizeof(device->stick_invert));
}

static void copy_protocol_config_to_device(const FgProtocolDevice *protocol_device, hapticDevice *device)
{
	device->lowpass = protocol_device->lowpass;
	device->gain = protocol_device->gain;
	device->autocenter = protocol_device->autocenter;
	device->pilot_gain = protocol_device->pilot_gain;
	device->stick_gain = protocol_device->stick_gain;
	device->shaker_gain = protocol_device->shaker_gain;
	device->rumble_gain = protocol_device->rumble_gain;
	device->friction = protocol_device->friction;
	device->damping = protocol_device->damping;
	device->shaker_dir = protocol_device->shaker_direction;
	device->shaker_period = protocol_device->shaker_period;
	device->rumble_mode = protocol_device->rumble_mode;
	device->stick_mode = protocol_device->stick_mode;
	memcpy(device->pilot_axes, protocol_device->pilot_axes, sizeof(device->pilot_axes));
	memcpy(device->stick_axes, protocol_device->stick_axes, sizeof(device->stick_axes));
	memcpy(device->pilot_invert, protocol_device->pilot_invert, sizeof(device->pilot_invert));
	memcpy(device->stick_invert, protocol_device->stick_invert, sizeof(device->stick_invert));
}

static FgProtocolDevice *protocol_device_snapshot(void)
{
	FgProtocolDevice *protocol_devices;

	if (num_devices == 0)
		return NULL;
	protocol_devices = calloc((size_t)num_devices, sizeof(*protocol_devices));
	if (!protocol_devices)
		return NULL;
	for (int i = 0; i < num_devices; i++)
		copy_device_to_protocol(&devices[i], &protocol_devices[i]);
	return protocol_devices;
}

static int send_devices(FgNetwork *network)
{
	FgProtocolDevice *protocol_devices = protocol_device_snapshot();
	if (num_devices > 0 && !protocol_devices) {
		fprintf(stderr, "Could not allocate FlightGear device data\n");
		return -1;
	}
	int result = fg_protocol_send_devices(network, protocol_devices, (size_t)num_devices);
	free(protocol_devices);
	return result;
}

static int read_devices(FgNetwork *network)
{
	FgProtocolDevice *protocol_devices = protocol_device_snapshot();
	if (num_devices > 0 && !protocol_devices) {
		fprintf(stderr, "Could not allocate FlightGear device data\n");
		return -1;
	}
	int result = fg_protocol_read_devices(network, protocol_devices, (size_t)num_devices);
	for (int i = 0; i < num_devices; i++)
		copy_protocol_config_to_device(&protocol_devices[i], &devices[i]);
	free(protocol_devices);
	return result;
}

void create_effects(void)
{
	for (int i = 0; i < num_devices; i++) {
		if (!devices[i].device || !devices[i].open)
			continue;

		// Delete existing effects
		for (int x = 0; x < SDL_HapticNumEffects(devices[i].device); x++) {
			SDL_HapticDestroyEffect(devices[i].device, x);
			if (x < sizeof(devices[i].effectId) / sizeof(devices[i].effectId[0])) {
				devices[i].effectId[x] = -1;
			}
		}

		memset(&devices[i].effect[0], 0, sizeof(SDL_HapticEffect) * EFFECTS);

		printf("Creating effects for device %d\n", i + 1);

		// Set autocenter and gain
		if (devices[i].supported & SDL_HAPTIC_AUTOCENTER)
			SDL_HapticSetAutocenter(devices[i].device, devices[i].autocenter * 100);

		if (devices[i].supported & SDL_HAPTIC_GAIN)
			SDL_HapticSetGain(devices[i].device, devices[i].gain * 100);

		// Spring effect for stick forces (normal mode)
		if (devices[i].supported & SDL_HAPTIC_SPRING && devices[i].stick_gain > 0.001 && devices[i].stick_mode == MODE_NORMAL) {
			printf("\tSpring effect\n");
			devices[i].effect[SPRING].type = SDL_HAPTIC_SPRING;
			devices[i].effect[SPRING].condition.length = SDL_HAPTIC_INFINITY;

			for(int j = 0; j < AXES; j++) {
				devices[i].effect[SPRING].condition.left_sat[j] = 0xFFFF;
				devices[i].effect[SPRING].condition.right_sat[j] = 0xFFFF;
				devices[i].effect[SPRING].condition.left_coeff[j] = 0;
				devices[i].effect[SPRING].condition.right_coeff[j] = 0;
				devices[i].effect[SPRING].condition.deadband[j] = 0;
				devices[i].effect[SPRING].condition.center[j] = 0;
			}

			devices[i].effectId[SPRING] = SDL_HapticNewEffect(devices[i].device, &devices[i].effect[SPRING]);
			if (devices[i].effectId[SPRING] < 0) {
				printf("UPLOADING EFFECT ERROR: %s\n", SDL_GetError());
				devices[i].effectId[SPRING] = -1;
				//devices[i].supported &= ~SDL_HAPTIC_SPRING;
			}
		}

		// Stick shaker
		if (devices[i].supported & SDL_HAPTIC_SINE && devices[i].shaker_gain > 0.001) {
			printf("\tStick shaker\n");
			devices[i].effect[STICK_SHAKER].type = SDL_HAPTIC_SINE;
			devices[i].effect[STICK_SHAKER].periodic.direction.type = SDL_HAPTIC_POLAR;
			devices[i].effect[STICK_SHAKER].periodic.direction.dir[0] = devices[i].shaker_dir;
			devices[i].effect[STICK_SHAKER].periodic.direction.dir[1] = 0;
			devices[i].effect[STICK_SHAKER].periodic.direction.dir[2] = 0;
			devices[i].effect[STICK_SHAKER].periodic.length = SDL_HAPTIC_INFINITY;
			devices[i].effect[STICK_SHAKER].periodic.period = devices[i].shaker_period;
			devices[i].effect[STICK_SHAKER].periodic.magnitude = 32767 * devices[i].shaker_gain;
			devices[i].effect[STICK_SHAKER].periodic.attack_length = 300;	// 0.3 sec fade in
			devices[i].effect[STICK_SHAKER].periodic.fade_length = 300;	// 0.3 sec fade out

			devices[i].effectId[STICK_SHAKER] = SDL_HapticNewEffect(devices[i].device, &devices[i].effect[STICK_SHAKER]);
			if (devices[i].effectId[STICK_SHAKER] < 0) {
				printf("UPLOADING EFFECT ERROR: %s\n", SDL_GetError());
				devices[i].effectId[STICK_SHAKER] = -1;
				//devices[i].supported &= ~SDL_HAPTIC_SINE;
			}
		}

		// Ground (asphalt) rumble effect
		if (devices[i].supported & SDL_HAPTIC_SAWTOOTHDOWN && devices[i].rumble_gain > 0.001) {
			printf("\tGround rumble\n");
			devices[i].effect[GROUND_NOTCH].type = SDL_HAPTIC_SAWTOOTHDOWN;
			devices[i].effect[GROUND_NOTCH].periodic.direction.type = SDL_HAPTIC_POLAR;
			devices[i].effect[GROUND_NOTCH].periodic.direction.dir[0] = 0;
			devices[i].effect[GROUND_NOTCH].periodic.direction.dir[1] = 0;
			devices[i].effect[GROUND_NOTCH].periodic.direction.dir[2] = 0;
			devices[i].effect[GROUND_NOTCH].periodic.length = SDL_HAPTIC_INFINITY;
			devices[i].effect[GROUND_NOTCH].periodic.delay = 0;
			devices[i].effect[GROUND_NOTCH].periodic.period = 1000;	// Temporary placeholder 1 s
			devices[i].effect[GROUND_NOTCH].periodic.magnitude = (int)(devices[i].rumble_gain * 32767);
			devices[i].effect[GROUND_NOTCH].periodic.offset = devices[i].effect[GROUND_NOTCH].periodic.magnitude / 2;
			devices[i].effect[GROUND_NOTCH].periodic.phase = 0;
			devices[i].effect[GROUND_NOTCH].periodic.attack_length = 0;
			devices[i].effect[GROUND_NOTCH].periodic.attack_level = 0;
			devices[i].effect[GROUND_NOTCH].periodic.fade_length = 0;
			devices[i].effect[GROUND_NOTCH].periodic.fade_level = 0;

			devices[i].effectId[GROUND_NOTCH] = SDL_HapticNewEffect(devices[i].device, &devices[i].effect[GROUND_NOTCH]);
			if (devices[i].effectId[GROUND_NOTCH] < 0) {
				printf("UPLOADING GROUND RUMBLE EFFECT ERROR: %s\n", SDL_GetError());
				devices[i].effectId[GROUND_NOTCH] = -1;
				//devices[i].supported &= ~SDL_HAPTIC_CONSTANT;
			}
		}

		// X axis
		if (devices[i].supported & SDL_HAPTIC_CONSTANT && devices[i].axes > 0) {
			devices[i].effect[CONST_X].type = SDL_HAPTIC_CONSTANT;
			devices[i].effect[CONST_X].constant.direction.type = SDL_HAPTIC_CARTESIAN;
			devices[i].effect[CONST_X].constant.direction.dir[0] = 1;
			devices[i].effect[CONST_X].constant.direction.dir[1] = 0;
			devices[i].effect[CONST_X].constant.direction.dir[2] = 0;
			devices[i].effect[CONST_X].constant.length = SDL_HAPTIC_INFINITY;
			devices[i].effect[CONST_X].constant.level = 0x7000;

			devices[i].effectId[CONST_X] = SDL_HapticNewEffect(devices[i].device, &devices[i].effect[CONST_X]);
			if (devices[i].effectId[CONST_X] < 0) {
				printf("UPLOADING CONST_X EFFECT ERROR: %s\n", SDL_GetError());
				devices[i].effectId[CONST_X] = -1;
				// devices[i].supported &= ~SDL_HAPTIC_CONSTANT;
			}
			printf("\tConstant force X\n");
		}
		// Y axis
		if (devices[i].supported & SDL_HAPTIC_CONSTANT && devices[i].axes > 1) {
			devices[i].effect[CONST_Y].type = SDL_HAPTIC_CONSTANT;
			devices[i].effect[CONST_Y].constant.direction.type = SDL_HAPTIC_CARTESIAN;
			devices[i].effect[CONST_Y].constant.direction.dir[0] = 0;
			devices[i].effect[CONST_Y].constant.direction.dir[1] = -1;
			devices[i].effect[CONST_Y].constant.direction.dir[2] = 0;
			devices[i].effect[CONST_Y].constant.length = SDL_HAPTIC_INFINITY;
			devices[i].effect[CONST_Y].constant.level = 0x7000;

			devices[i].effectId[CONST_Y] = SDL_HapticNewEffect(devices[i].device, &devices[i].effect[CONST_Y]);
			if (devices[i].effectId[CONST_Y] < 0) {
				printf("UPLOADING CONST_Y EFFECT ERROR: %s\n", SDL_GetError());
				devices[i].effectId[CONST_Y] = -1;
				// devices[i].supported &= ~SDL_HAPTIC_CONSTANT;
			}
			printf("\tConstant force Y\n");
		}
		// Z axis
		if (devices[i].supported & SDL_HAPTIC_CONSTANT && devices[i].axes > 2) {
			devices[i].effect[CONST_Z].type = SDL_HAPTIC_CONSTANT;
			devices[i].effect[CONST_Z].constant.direction.type = SDL_HAPTIC_CARTESIAN;
			devices[i].effect[CONST_Z].constant.direction.dir[0] = 0;
			devices[i].effect[CONST_Z].constant.direction.dir[1] = 0;
			devices[i].effect[CONST_Z].constant.direction.dir[2] = 1;	// Up?
			devices[i].effect[CONST_Z].constant.length = SDL_HAPTIC_INFINITY;
			devices[i].effect[CONST_Z].constant.level = 0x1000;

			devices[i].effectId[CONST_Z] = SDL_HapticNewEffect(devices[i].device, &devices[i].effect[CONST_Z]);
			if (devices[i].effectId[CONST_Z] < 0) {
				printf("UPLOADING CONST_Z EFFECT ERROR: %s\n", SDL_GetError());
				devices[i].effectId[CONST_Z] = -1;
				// devices[i].supported &= ~SDL_HAPTIC_CONSTANT;
			}
			printf("\tConstant force Z\n");
		}

		// Friction effect, force opposing stick movement (static friction), currently constant gain for all axis
		if (devices[i].supported & SDL_HAPTIC_FRICTION && devices[i].friction > 0.001) {
			printf("\tFriction effect\n");
			devices[i].effect[FRICTION].type = SDL_HAPTIC_FRICTION;
			devices[i].effect[FRICTION].condition.length = SDL_HAPTIC_INFINITY;

			for(int j = 0; j < AXES; j++) {
				devices[i].effect[FRICTION].condition.left_sat[j] = 0xFFFF;
				devices[i].effect[FRICTION].condition.right_sat[j] = 0xFFFF;
				devices[i].effect[FRICTION].condition.left_coeff[j] = 32760 * devices[i].friction;
				devices[i].effect[FRICTION].condition.right_coeff[j] = 32760 * devices[i].friction;
				devices[i].effect[FRICTION].condition.deadband[j] = 0;
				devices[i].effect[FRICTION].condition.center[j] = 0;
			}

			devices[i].effectId[FRICTION] = SDL_HapticNewEffect(devices[i].device, &devices[i].effect[FRICTION]);
			if (devices[i].effectId[FRICTION] < 0) {
				printf("UPLOADING EFFECT ERROR: %s\n", SDL_GetError());
				devices[i].effectId[FRICTION] = -1;
			}
		}

		// Damping effect, force opposing stick velocity (higher velocity -> more force needed), constant gain in all axis
		if (devices[i].supported & SDL_HAPTIC_DAMPER && devices[i].damping > 0.001) {
			printf("\tDamping effect\n");
			devices[i].effect[DAMPING].type = SDL_HAPTIC_DAMPER;
			devices[i].effect[DAMPING].condition.length = SDL_HAPTIC_INFINITY;

			for(int j = 0; j < AXES; j++) {
				devices[i].effect[DAMPING].condition.left_sat[j] = 0xFFFF;
				devices[i].effect[DAMPING].condition.right_sat[j] = 0xFFFF;
				devices[i].effect[DAMPING].condition.left_coeff[j] = 32760 * devices[i].damping;
				devices[i].effect[DAMPING].condition.right_coeff[j] = 32760 * devices[i].damping;
				devices[i].effect[DAMPING].condition.deadband[j] = 0;
				devices[i].effect[DAMPING].condition.center[j] = 0;
			}

			devices[i].effectId[DAMPING] = SDL_HapticNewEffect(devices[i].device, &devices[i].effect[DAMPING]);
			if (devices[i].effectId[DAMPING] < 0) {
				printf("UPLOADING EFFECT ERROR: %s\n", SDL_GetError());
				devices[i].effectId[DAMPING] = -1;
			}
		}

	}
}

void reload_effect(hapticDevice * device, SDL_HapticEffect * effect, int *effectId, bool run)
{
	if (!device->device || !device->open) {
		printf("Error: device not open!\n");
		return;
	}

	if (SDL_HapticUpdateEffect(device->device, *effectId, effect) < 0)
		printf("Update error: %s\n", SDL_GetError());
	if (run) {
		//printf("Running effect %d\n", *effectId);
		if (SDL_HapticRunEffect(device->device, *effectId, 1) < 0)
			printf("Run error: %s\n", SDL_GetError());
	}
}


void test_effects(void)
{
	unsigned int start;
	unsigned int runtime = 0.0;
	unsigned int dt;
	bool first_start = true;

	for (int i = 0; i < num_devices && !quit; i++) {
		printf("\nTesting device number %d, %s.\n", i + 1, devices[i].name);
		printf("HOLD FIRMLY TO YOUR JOYSTICK DURING THE TEST!\n\n");

		if (devices[i].effectId[SPRING] != -1) {
			signed short strength = 0;

			printf("Press [enter] to start spring test (10000 seconds).\n");
			getchar();
			if (quit) break;

			first_start = true;
			start = SDL_GetTicks();
			do {
				runtime = SDL_GetTicks();
				dt = runtime - start;

				if(dt < 3000) strength = 0;
				else if(dt < 6000) strength = 32760;
				else if(dt < 9000) strength = 16000;
				else strength = 32760;

				printf("Coeff: %d\n", strength);

				devices[i].effect[SPRING].condition.left_coeff[0] = strength;
				devices[i].effect[SPRING].condition.right_coeff[0] = strength;
				devices[i].effect[SPRING].condition.left_coeff[1] = strength;
				devices[i].effect[SPRING].condition.right_coeff[1] = strength;
				devices[i].effect[SPRING].condition.left_coeff[2] = strength;
				devices[i].effect[SPRING].condition.right_coeff[2] = strength;

				reload_effect(&devices[i], &devices[i].effect[SPRING], &devices[i].effectId[SPRING], first_start);

				SDL_Delay(200);
				first_start = false;
			} while (runtime < start + 10000 && !quit);

			if (devices[i].effectId[SPRING] != -1) SDL_HapticStopEffect(devices[i].device, devices[i].effectId[SPRING]);
			if (quit) break;

		} else
			printf("Skipping spring test: Not supported or effect creation was failed\n");


		if (devices[i].supported & SDL_HAPTIC_CONSTANT) {
			printf("Press [enter] to start constant force test (6 seconds).\n");
			getchar();
			if (quit) break;

			first_start = true;
			start = SDL_GetTicks();
			do {
				runtime = SDL_GetTicks();
				dt = runtime - start;

				float x = cos(3.14159 * dt / 3000.0) * 32760.0;
				float y = sin(3.14159 * dt / 3000.0) * 32760.0;
				float z = sin(3.14159 * dt / 3000.0) * 32760.0;

				if (runtime > start + 6000) {
					x = y = z = 0.0;
				}

				if (devices[i].axes > 0 && devices[i].effectId[CONST_X] != -1) {
					devices[i].effect[CONST_X].constant.level = (signed short)clamp(x, -32760.0, 32760.0);
					reload_effect(&devices[i], &devices[i].effect[CONST_X], &devices[i].effectId[CONST_X], first_start);
				}
				if (devices[i].axes > 1 && devices[i].effectId[CONST_Y] != -1) {
					devices[i].effect[CONST_Y].constant.level = (signed short)clamp(y, -32760.0, 32760.0);
					reload_effect(&devices[i], &devices[i].effect[CONST_Y], &devices[i].effectId[CONST_Y], first_start);
				}
				if (devices[i].axes > 2 && devices[i].effectId[CONST_Z] != -1) {
					devices[i].effect[CONST_Z].constant.level = (signed short)clamp(z, -32760.0, 32760.0);
					reload_effect(&devices[i], &devices[i].effect[CONST_Z], &devices[i].effectId[CONST_Z], first_start);
				}
				first_start = false;
				SDL_Delay(100);
			} while (runtime < start + 6500 && !quit);

			if (devices[i].effectId[CONST_X] != -1) SDL_HapticStopEffect(devices[i].device, devices[i].effectId[CONST_X]);
			if (devices[i].effectId[CONST_Y] != -1) SDL_HapticStopEffect(devices[i].device, devices[i].effectId[CONST_Y]);
			if (devices[i].effectId[CONST_Z] != -1) SDL_HapticStopEffect(devices[i].device, devices[i].effectId[CONST_Z]);
			if (quit) break;

		} else
			printf("Skipping constant force test: Not supported or effect creation was failed\n");

		if ((devices[i].supported & SDL_HAPTIC_SINE) && devices[i].effectId[STICK_SHAKER] != -1) {
			printf("Press [enter] to start rumble test (2 seconds).\n");
			getchar();
			if (quit) break;

			reload_effect(&devices[i], &devices[i].effect[STICK_SHAKER], &devices[i].effectId[STICK_SHAKER], true);

			start = SDL_GetTicks();
			do {
				runtime = SDL_GetTicks();
				SDL_Delay(100);
			} while (runtime < start + 2000 && !quit);

			if (devices[i].effectId[STICK_SHAKER] != -1) SDL_HapticStopEffect(devices[i].device, devices[i].effectId[STICK_SHAKER]);
			if (quit) break;

		} else
			printf("Skipping rumble test: Not supported or effect creation was failed\n");

		if (devices[i].effectId[GROUND_NOTCH] != -1) {
			printf("Press [enter] to start ground notch test (6 seconds).\n");
			getchar();
			if (quit) break;

			first_start = true;
			start = SDL_GetTicks();
			do {
				runtime = SDL_GetTicks();
				dt = runtime - start;

				devices[i].effect[GROUND_NOTCH].periodic.period = 100 + (6000 - dt) / 15;

				reload_effect(&devices[i], &devices[i].effect[GROUND_NOTCH], &devices[i].effectId[GROUND_NOTCH], first_start);

				SDL_Delay(100);
				first_start = false;
			} while (runtime < start + 6000 && !quit);

			if (devices[i].effectId[GROUND_NOTCH] != -1) SDL_HapticStopEffect(devices[i].device, devices[i].effectId[GROUND_NOTCH]);
			if (quit) break;

		} else
			printf("Skipping rumble test: Not supported or effect creation was failed\n");

	}

	printf("\nTest done!\n");
}

/**
 * @brief The entry point of this force feedback demo.
 * @param[in] argc Number of arguments.
 * @param[in] argv Array of argc arguments.
 */
int main(int argc, char **argv)
{
	char *name = NULL;
	effectParams *oldParams = NULL;
	FgNetwork network_state = {0};
	FgNetwork *network = &network_state;
	FgInputFrame new_params = {0};
	unsigned int runtime = 0;
	unsigned int dt = 0;
	bool test_mode = false;
	Uint32 fgfs_address;
	bool start_effects = true;
	bool old_reconf = false;
	int reconf_request = false;
	time_t disco_timeout = 0;	// Timeout counter for disconnection
	int exit_code = EXIT_FAILURE;


#ifdef _WIN32
	signal(SIGINT, request_quit);
	signal(SIGTERM, request_quit);
#else
	struct sigaction signal_handler;

	signal_handler.sa_handler = request_quit;
	sigemptyset(&signal_handler.sa_mask);
	signal_handler.sa_flags = 0;
	sigaction(SIGINT, &signal_handler, NULL);
	sigaction(SIGQUIT, &signal_handler, NULL);
#endif

	printf("fg-haptic version 0.6\n");
	printf("Force feedback support for Flight Gear\n");
	printf("Copyright 2011, 2014, 2020 Lauri Peltonen, released under GPLv2 or later\n\n");

	if (argc > 1) {
		name = argv[1];
		if ((strcmp(name, "--help") == 0) || (strcmp(name, "-h") == 0)) {
			printf("USAGE: %s [optional parameters]\n"
			       "    -h or --help : Show this help\n"
			       "    -t or --test : Test force feedback effects\n\n"
			       "Telnet port for FlightGear is %d and generic\n"
			       "port is %d. See Readme for details.\n", argv[0], DFLTPORT, DFLTPORT + 1);
			return 0;
		}
		if ((strcmp(name, "--test") == 0) || (strcmp(name, "-t") == 0)) {
			printf("Test mode enabled.\n");
			test_mode = true;
		}
	}

	// Initialize SDL haptics
	if (!init_haptic())
		goto cleanup;

	// Create & upload force feedback effects
	create_effects();

	if (test_mode) {
		test_effects();
		exit_code = EXIT_SUCCESS;
		goto cleanup;
	}

	// Initialize network
	if (fg_network_init(network) < 0) {
		printf("Could not initialize network: %s\n", SDLNet_GetError());
		goto cleanup;
	}

	// Wait for a connection from flightgear generic io
	printf("\n\nWaiting for flightgear generic IO at port %d, please run Flight Gear now!\n", DFLTPORT + 1);
	if (fg_network_open_udp(network, DFLTPORT + 1) < 0) {
		printf("Failed to create UDP server!\n");
		goto cleanup;
	}

	fgfs_address = fg_network_wait_for_peer(network, FG_NETWORK_CONNECT_TIMEOUT_SECONDS, &quit);
	if(!fgfs_address) {
		if (!quit)
			printf("Could not determine fgfs address!\n");
		else
			exit_code = EXIT_SUCCESS;
		goto cleanup;
	}
	printf("Got connection, sending haptic details through telnet\n");
	printf("Host: %d.%d.%d.%d Port: %d\n", fgfs_address & 0xFF, (fgfs_address >> 8) & 0xFF,
		(fgfs_address >> 16) & 0xFF, (fgfs_address >> 24) & 0xFF, DFLTPORT);

	// Connect to flightgear using telnet
	if (fg_network_connect_tcp(network, fgfs_address, DFLTPORT) < 0) {
		printf("Could not connect to flightgear with telnet!\n");
		goto cleanup;
	}

	// Switch to data mode
	fg_network_sendf(network, "data");

	// send the devices to flightgear
	if (send_devices(network) < 0)
		goto cleanup;

	// allocate memory for old param values
	oldParams = num_devices > 0 ? (effectParams *) malloc(num_devices * sizeof(effectParams)) : NULL;
	if (num_devices > 0 && !oldParams) {
		printf("Fatal error: Could not allocate memory!\n");
		goto cleanup;
	}

	for (int i = 0; i < num_devices; i++)
		memset((void *)&devices[i].params, 0, sizeof(effectParams));

	printf("Running...\n");
	exit_code = EXIT_SUCCESS;

	// Main loop

	disco_timeout = time(NULL);
	while (!quit && !network->tcp_disconnected)
	{
		dt = runtime;
		runtime = SDL_GetTicks();	// Run time in ms
		dt = runtime - dt;

		// Back up old parameters
		for (int i = 0; i < num_devices; i++) {
			memcpy((void *)&oldParams[i], (void *)&devices[i].params, sizeof(effectParams));
			memset((void *)&devices[i].params, 0, sizeof(effectParams));
		}

		// Read new parameters
		old_reconf = reconf_request;
		FgProtocolResult input_result = fg_protocol_receive_input(network, &new_params);
		if (input_result == FG_PROTOCOL_FRAME) {
			if (new_params.reconfigure)
				reconf_request = new_params.reconfigure;
			// Valid data received, reset timeout
			disco_timeout = time(NULL);
		}

		// If parameters have changed, apply them
		for (int i = 0; i < num_devices; i++) {
			if (!devices[i].device || !devices[i].open)
				continue;	// Break if device is not opened correctly

			// Ground rumble in normal mode
			devices[i].params.rumble_period = new_params.rumble_period;
			if(devices[i].effectId[GROUND_NOTCH] != -1 && devices[i].rumble_mode == MODE_ALTERNATE) {
				if (new_params.rumble_period > 0.00001) {
					devices[i].effect[GROUND_NOTCH].periodic.period = new_params.rumble_period;
					if(oldParams[i].rumble_period < 0.001) {
						// Start the rumble effect (previously was OFF, now ON
						reload_effect(&devices[i], &devices[i].effect[GROUND_NOTCH], &devices[i].effectId[GROUND_NOTCH], true);
					} else {
						// Update period on running effect
						reload_effect(&devices[i], &devices[i].effect[GROUND_NOTCH], &devices[i].effectId[GROUND_NOTCH], false);
					}
				} else if(oldParams[i].rumble_period > 0.001) {
					// Stop rumble effect on liftoff (previously effect was ON, now OFF)
					SDL_HapticStopEffect(devices[i].device, devices[i].effectId[GROUND_NOTCH]);
				}
			}

			// Constant forces (stick forces, pilot G forces
			if ((devices[i].supported & SDL_HAPTIC_CONSTANT)) {
				// Pilot forces
				for(int ax = 0; ax < AXES; ax++) {
					if (devices[i].pilot_axes[ax] >= 0 && devices[i].pilot_axes[ax] < devices[i].axes)
						devices[i].params.force.f[devices[i].pilot_axes[ax]] += new_params.pilot[ax] * devices[i].pilot_gain * devices[i].pilot_invert[ax];
				}

				if (devices[i].stick_mode == MODE_ALTERNATE) {
					// Stick forces with axis mapping
					for(int ax = 0; ax < AXES; ax++) {
						if (devices[i].stick_axes[ax] >= 0 && devices[i].stick_axes[ax] < devices[i].axes)
							devices[i].params.force.f[devices[i].stick_axes[ax]] += new_params.stick_alt[ax] * devices[i].stick_gain * devices[i].stick_invert[ax];
					}
				}

				for(int ax = 0; ax < AXES; ax++)
					devices[i].params.force.f[ax] *= 32760.0;

				// Low pass filter
				float g1 = ((float)dt / (devices[i].lowpass + dt));
				float g2 = (devices[i].lowpass / (devices[i].lowpass + dt));
				for(int ax = 0; ax < AXES; ax++)
					devices[i].params.force.f[ax] = devices[i].params.force.f[ax] * g1 + oldParams[i].force.f[ax] * g2;


				// Add ground rumble in alternate mode
				float rumble = 0.0;
				if (new_params.rumble_period > 0.001 && devices[i].rumble_mode == MODE_NORMAL) {
					// Add the rumble to constant force every now and then
					if ((runtime - devices[i].last_rumble) > new_params.rumble_period) {
						rumble = devices[i].rumble_gain * 32760.0;
						devices[i].last_rumble = runtime;
					}
				}

				// Apply the force
				if (devices[i].effectId[CONST_X] != -1) {
					devices[i].effect[CONST_X].constant.level =
					    (signed short)clamp(devices[i].params.force.d.x, -32760.0, 32760.0);
					reload_effect(&devices[i], &devices[i].effect[CONST_X], &devices[i].effectId[CONST_X], start_effects);
				}
				if (devices[i].effectId[CONST_Y] != -1) {
					devices[i].effect[CONST_Y].constant.level =
					    (signed short)clamp(devices[i].params.force.d.y + rumble, -32760.0, 32760.0);
					reload_effect(&devices[i], &devices[i].effect[CONST_Y], &devices[i].effectId[CONST_Y], start_effects);
				}
				if (devices[i].effectId[CONST_Z] != -1) {
					devices[i].effect[CONST_Z].constant.level =
					    (signed short)clamp(devices[i].params.force.d.z, -32760.0, 32760.0);
					reload_effect(&devices[i], &devices[i].effect[CONST_Z], &devices[i].effectId[CONST_Z], start_effects);
				}
				//printf("dt: %d  X: %.6f  Y: %.6f\n", (unsigned int)dt, devices[i].params.x, devices[i].params.y);
				//printf("dt: %d  X: %d  Y: %d\n", (unsigned int)dt,  devices[i].effect[CONST_X].constant.level, devices[i].effect[CONST_Y].constant.level);
			}

			// Spring effect if stick forces in normal mode
			if (devices[i].effectId[SPRING] != -1 && devices[i].stick_mode == MODE_NORMAL) {
				// Low pass filter coefficients
				float g1 = ((float)dt / (devices[i].lowpass + dt));
				float g2 = (devices[i].lowpass / (devices[i].lowpass + dt));

				// Set center point according to trim
				for(int j=0; j<AXES; j++) {
					int ax = devices[i].stick_axes[j];

					if (ax < 0 || ax >= AXES)
						continue;

					devices[i].effect[SPRING].condition.center[ax] = (signed short)clamp(new_params.trim[j]*32767, -32760, 32760);

					// Calculate the new coefficient
					devices[i].params.coeff[ax] = new_params.stick[j] * devices[i].stick_gain * devices[i].stick_invert[j];

					// Apply low pass filter
					devices[i].params.coeff[ax] = devices[i].params.coeff[ax] * g1 + oldParams[i].coeff[ax] * g2;

					// Note! the axis are inverted when they come from flightgear, so invert here again (???)
					devices[i].effect[SPRING].condition.left_coeff[ax] =
						(signed short)clamp(devices[i].params.coeff[ax] * 32767, -32760, 32760);
					devices[i].effect[SPRING].condition.right_coeff[ax] =
						(signed short)clamp(devices[i].params.coeff[ax] * 32767, -32760, 32760);
				}

				reload_effect(&devices[i], &devices[i].effect[SPRING], &devices[i].effectId[SPRING], start_effects);
				//printf("dt: %d  X: %d  Y: %d\n", (unsigned int)dt,  devices[i].effect[SPRING].condition.left_coeff[0], devices[i].effect[SPRING].condition.left_coeff[1]);
			}


			// Stick shaker trigger
			if (devices[i].effectId[STICK_SHAKER] != -1) {
				if (new_params.shaker_trigger && !oldParams[i].shaker_trigger) {
					reload_effect(&devices[i], &devices[i].effect[STICK_SHAKER], &devices[i].effectId[STICK_SHAKER], true);
				} else if (!new_params.shaker_trigger && oldParams[i].shaker_trigger) {
					SDL_HapticStopEffect(devices[i].device, devices[i].effectId[STICK_SHAKER]);
				}
				devices[i].params.shaker_trigger = new_params.shaker_trigger;
			}

			// Launch friction
			if (devices[i].effectId[FRICTION] != -1 && start_effects) {
				reload_effect(&devices[i], &devices[i].effect[FRICTION], &devices[i].effectId[FRICTION], true);
			}

			// Launch damping
			if (devices[i].effectId[DAMPING] != -1 && start_effects) {
				reload_effect(&devices[i], &devices[i].effect[DAMPING], &devices[i].effectId[DAMPING], true);
			}
		}
		// Infinite-length effects are started once after startup or reconfiguration,
		// after every haptic device has been processed.
		start_effects = false;

		// Reconfigure the system if reconfiguration was requested
		//printf("%d %d\n", reconf_request, old_reconf);
		if (reconf_request && !old_reconf) {
			// Stop all effects from playing when reconfiguring
			for(int i = 0; i < num_devices; i++)
				if (devices[i].device && devices[i].open)
					SDL_HapticStopAll(devices[i].device);

			if (reconf_request > 1 && send_devices(network) < 0) {
				exit_code = EXIT_FAILURE;
				break;
			}

			reconf_request = 0;
			if (read_devices(network) < 0) {
				exit_code = EXIT_FAILURE;
				break;
			}
			create_effects();
			start_effects = true;

			disco_timeout = time(NULL);	// Reset disconnection timeout
		}
		if (network->tcp_disconnected)
			break;

		if((time(NULL) - disco_timeout) > DISCONNECT_TIMEOUT) {
			// No data for a while, assume fgfs is closed and wait for new connection
			printf("FlightGear disconnected! Waiting for reconnection...\n");
			fg_network_disconnect_tcp(network);

			// Stop all effects from playing
			for(int i = 0; i < num_devices; i++)
				if (devices[i].device && devices[i].open)
					SDL_HapticStopAll(devices[i].device);

			while (!quit) {
				fgfs_address = fg_network_wait_for_peer(network, FG_NETWORK_CONNECT_TIMEOUT_SECONDS, &quit);
				if (fgfs_address || quit) break;
			}
			if (quit)
				break;

			printf("Got connection, sending haptic details through telnet\n");
			printf("Host: %d.%d.%d.%d Port: %d\n", fgfs_address & 0xFF, (fgfs_address >> 8) & 0xFF,
					(fgfs_address >> 16) & 0xFF, (fgfs_address >> 24) & 0xFF, DFLTPORT);

			// Connect to flightgear using telnet
			if (fg_network_connect_tcp(network, fgfs_address, DFLTPORT) < 0) {
				printf("Could not connect to flightgear with telnet!\n");
				exit_code = EXIT_FAILURE;
				break;
			}
			// Switch to data mode
			fg_network_sendf(network, "data");

			// send the devices to flightgear
			if (send_devices(network) < 0) {
				exit_code = EXIT_FAILURE;
				break;
			}
			start_effects = true;
			if (network->tcp_disconnected) {
				exit_code = EXIT_FAILURE;
				break;
			}

			printf("Reconnected!\n");
			disco_timeout = time(NULL);
		}

		SDL_Delay(10);
	}

cleanup:
	if (network->telnet && !network->tcp_disconnected)
		fg_network_sendf(network, "quit");
	fg_network_close(network);

	if (oldParams)
		free(oldParams);

	// Close haptic devices
	for (int i = 0; i < num_devices && devices; i++)
		if (devices[i].device)
			SDL_HapticClose(devices[i].device);

	if (devices)
		free(devices);
	devices = NULL;

	SDL_Quit();

	return exit_code;
}

/*
 * Displays information about the haptic device.
 */
void HapticPrintSupported(SDL_Haptic * haptic)
{
	unsigned int supported;

	supported = SDL_HapticQuery(haptic);
	printf("   Device has %d axis\n", SDL_HapticNumAxes(haptic));
	printf("   Supported effects [%d effects, %d playing]:\n", SDL_HapticNumEffects(haptic), SDL_HapticNumEffectsPlaying(haptic));
	if (supported & SDL_HAPTIC_CONSTANT)
		printf("      constant\n");
	if (supported & SDL_HAPTIC_SINE)
		printf("      sine\n");
/*    if (supported & SDL_HAPTIC_SQUARE)
        printf("      square\n");*/
	if (supported & SDL_HAPTIC_TRIANGLE)
		printf("      triangle\n");
	if (supported & SDL_HAPTIC_SAWTOOTHUP)
		printf("      sawtoothup\n");
	if (supported & SDL_HAPTIC_SAWTOOTHDOWN)
		printf("      sawtoothdown\n");
	if (supported & SDL_HAPTIC_RAMP)
		printf("      ramp\n");
	if (supported & SDL_HAPTIC_FRICTION)
		printf("      friction\n");
	if (supported & SDL_HAPTIC_SPRING)
		printf("      spring\n");
	if (supported & SDL_HAPTIC_DAMPER)
		printf("      damper\n");
	if (supported & SDL_HAPTIC_INERTIA)
		printf("      intertia\n");
	if (supported & SDL_HAPTIC_CUSTOM)
		printf("      custom\n");
	printf("   Supported capabilities:\n");
	if (supported & SDL_HAPTIC_GAIN)
		printf("      gain\n");
	if (supported & SDL_HAPTIC_AUTOCENTER)
		printf("      autocenter\n");
	if (supported & SDL_HAPTIC_STATUS)
		printf("      status\n");
}
