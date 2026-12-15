#ifndef FG_HAPTIC_CONTROLLER_H
#define FG_HAPTIC_CONTROLLER_H

#include <stdbool.h>
#include <stddef.h>
#include <signal.h>

#include "fg-haptic-devices.h"
#include "fg-protocol.h"

typedef enum FgHapticEffectAction {
	FG_HAPTIC_ACTION_NONE = 0,
	FG_HAPTIC_ACTION_UPDATE,
	FG_HAPTIC_ACTION_RUN,
	FG_HAPTIC_ACTION_STOP
} FgHapticEffectAction;

typedef struct FgHapticEffectActions {
	FgHapticEffectAction effect[FG_HAPTIC_EFFECT_COUNT];
} FgHapticEffectActions;

typedef struct FgHapticController {
	FgHapticEffectParams *previous_params;
	size_t device_count;
} FgHapticController;

bool fg_haptic_controller_init(FgHapticController *controller, size_t device_count);
void fg_haptic_controller_close(FgHapticController *controller);
void fg_haptic_controller_reload_effect(FgHapticDevice *device,
					SDL_HapticEffect *effect,
					int *effect_id,
					bool run);

void fg_haptic_controller_calculate_device(FgHapticDevice *device,
					   const FgInputFrame *input,
					   const FgHapticEffectParams *previous,
					   unsigned int dt,
					   unsigned int runtime,
					   bool start_effects,
					   FgHapticEffectActions *actions);
bool fg_haptic_controller_step(FgHapticController *controller,
			       FgHapticDevices *devices,
			       const FgInputFrame *input,
			       unsigned int dt,
			       unsigned int runtime,
			       bool start_effects);
void fg_haptic_controller_test_effects(FgHapticDevices *devices,
				       const volatile sig_atomic_t *stop_requested);

float fg_haptic_controller_clamp(float value, float low, float high);

#endif
