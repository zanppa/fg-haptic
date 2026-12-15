#ifndef FG_HAPTIC_DEVICES_H
#define FG_HAPTIC_DEVICES_H

#include <stdbool.h>

#include <SDL2/SDL_haptic.h>

#define FG_HAPTIC_AXES 3
#define FG_HAPTIC_NAME_LENGTH 30

typedef enum FgHapticEffectSlot {
	FG_HAPTIC_EFFECT_CONST_X = 0,
	FG_HAPTIC_EFFECT_CONST_Y,
	FG_HAPTIC_EFFECT_CONST_Z,
	FG_HAPTIC_EFFECT_SPRING,
	FG_HAPTIC_EFFECT_STICK_SHAKER,
	FG_HAPTIC_EFFECT_GROUND_NOTCH,
	FG_HAPTIC_EFFECT_FRICTION,
	FG_HAPTIC_EFFECT_DAMPING,
	FG_HAPTIC_EFFECT_COUNT = 9
} FgHapticEffectSlot;

typedef enum FgHapticMode {
	FG_HAPTIC_MODE_OFF = -1,
	FG_HAPTIC_MODE_NORMAL = 0,
	FG_HAPTIC_MODE_ALTERNATE = 1
} FgHapticMode;

typedef struct FgHapticEffectParams {
	float pilot[FG_HAPTIC_AXES];
	float stick[FG_HAPTIC_AXES];
	float stick_alt[FG_HAPTIC_AXES];
	float trim[FG_HAPTIC_AXES];
	int shaker_trigger;
	float rumble_period;

	union {
		struct {
			float x;
			float y;
			float z;
		} d;
		float f[FG_HAPTIC_AXES];
	} force;

	float coeff[FG_HAPTIC_AXES];
} FgHapticEffectParams;

typedef struct FgHapticDevice {
	SDL_Haptic *device;
	char name[FG_HAPTIC_NAME_LENGTH + 1];
	unsigned int num;
	unsigned int supported;
	unsigned int axes;
	unsigned int numEffects;
	unsigned int numEffectsPlaying;
	bool open;

	SDL_HapticEffect effect[FG_HAPTIC_EFFECT_COUNT];
	int effectId[FG_HAPTIC_EFFECT_COUNT];
	FgHapticEffectParams params;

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
	signed char pilot_axes[FG_HAPTIC_AXES];
	signed char stick_axes[FG_HAPTIC_AXES];
	signed char pilot_invert[FG_HAPTIC_AXES];
	signed char stick_invert[FG_HAPTIC_AXES];
	unsigned int last_rumble;
	float lowpass;
} FgHapticDevice;

typedef struct FgHapticDevices {
	FgHapticDevice *items;
	int count;
} FgHapticDevices;

void fg_haptic_device_init_defaults(FgHapticDevice *device, unsigned int number, unsigned int axes);
bool fg_haptic_devices_open(FgHapticDevices *devices);
void fg_haptic_devices_close(FgHapticDevices *devices);
void fg_haptic_devices_stop_all(FgHapticDevices *devices);
void fg_haptic_devices_create_effects(FgHapticDevices *devices);

#endif
