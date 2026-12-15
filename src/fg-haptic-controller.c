#include "fg-haptic-controller.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <SDL2/SDL.h>

static void lowpass_weights(float lowpass, unsigned int dt, float *current, float *previous)
{
	float elapsed = (float)dt;
	float denominator = lowpass + elapsed;

	if (denominator <= 0.0f) {
		*current = 1.0f;
		*previous = 0.0f;
		return;
	}

	*current = elapsed / denominator;
	*previous = lowpass / denominator;
}

static bool axis_is_available(const FgHapticDevice *device, int axis)
{
	return axis >= 0 && axis < FG_HAPTIC_AXES && (unsigned int)axis < device->axes;
}

float fg_haptic_controller_clamp(float value, float low, float high)
{
	return value > high ? high : (value < low ? low : value);
}

void fg_haptic_controller_reload_effect(FgHapticDevice *device,
					SDL_HapticEffect *effect,
					int *effect_id,
					bool run)
{
	if (!device || !effect || !effect_id)
		return;
	if (!device->device || !device->open) {
		printf("Error: device not open!\n");
		return;
	}

	if (SDL_HapticUpdateEffect(device->device, *effect_id, effect) < 0)
		printf("Update error: %s\n", SDL_GetError());
	if (run && SDL_HapticRunEffect(device->device, *effect_id, 1) < 0)
		printf("Run error: %s\n", SDL_GetError());
}

void fg_haptic_controller_calculate_device(FgHapticDevice *device,
					   const FgInputFrame *input,
					   const FgHapticEffectParams *previous,
					   unsigned int dt,
					   unsigned int runtime,
					   bool start_effects,
					   FgHapticEffectActions *actions)
{
	FgHapticEffectParams previous_state;
	float current_weight;
	float previous_weight;

	if (!device || !input || !previous || !actions)
		return;

	previous_state = *previous;
	memset(&device->params, 0, sizeof(device->params));
	memset(actions, 0, sizeof(*actions));
	device->params.rumble_period = input->rumble_period;

	if (device->effectId[FG_HAPTIC_EFFECT_GROUND_NOTCH] != -1 &&
	    device->rumble_mode == FG_HAPTIC_MODE_ALTERNATE) {
		if (input->rumble_period > 0.00001f) {
			device->effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.period =
				(Uint16)input->rumble_period;
			actions->effect[FG_HAPTIC_EFFECT_GROUND_NOTCH] =
				previous_state.rumble_period < 0.001f ?
					FG_HAPTIC_ACTION_RUN : FG_HAPTIC_ACTION_UPDATE;
		} else if (previous_state.rumble_period > 0.001f) {
			actions->effect[FG_HAPTIC_EFFECT_GROUND_NOTCH] = FG_HAPTIC_ACTION_STOP;
		}
	}

	if (device->supported & SDL_HAPTIC_CONSTANT) {
		for (int axis = 0; axis < FG_HAPTIC_AXES; axis++) {
			int mapped_axis = device->pilot_axes[axis];
			if (axis_is_available(device, mapped_axis)) {
				device->params.force.f[mapped_axis] += input->pilot[axis] *
					device->pilot_gain * device->pilot_invert[axis];
			}
		}

		if (device->stick_mode == FG_HAPTIC_MODE_ALTERNATE) {
			for (int axis = 0; axis < FG_HAPTIC_AXES; axis++) {
				int mapped_axis = device->stick_axes[axis];
				if (axis_is_available(device, mapped_axis)) {
					device->params.force.f[mapped_axis] += input->stick_alt[axis] *
						device->stick_gain * device->stick_invert[axis];
				}
			}
		}

		lowpass_weights(device->lowpass, dt, &current_weight, &previous_weight);
		for (int axis = 0; axis < FG_HAPTIC_AXES; axis++) {
			float force = device->params.force.f[axis] * 32760.0f;
			device->params.force.f[axis] =
				force * current_weight + previous_state.force.f[axis] * previous_weight;
		}

		float rumble = 0.0f;
		if (input->rumble_period > 0.001f &&
		    device->rumble_mode == FG_HAPTIC_MODE_NORMAL &&
		    (runtime - device->last_rumble) > input->rumble_period) {
			rumble = device->rumble_gain * 32760.0f;
			device->last_rumble = runtime;
		}

		const FgHapticEffectSlot constant_effects[3] = {
			FG_HAPTIC_EFFECT_CONST_X,
			FG_HAPTIC_EFFECT_CONST_Y,
			FG_HAPTIC_EFFECT_CONST_Z
		};
		const float force_components[3] = {
			device->params.force.d.x,
			device->params.force.d.y + rumble,
			device->params.force.d.z
		};
		for (int axis = 0; axis < 3; axis++) {
			FgHapticEffectSlot slot = constant_effects[axis];
			if (device->effectId[slot] < 0)
				continue;
			device->effect[slot].constant.level =
				(signed short)fg_haptic_controller_clamp(force_components[axis],
									-32760.0f, 32760.0f);
			actions->effect[slot] = start_effects ?
				FG_HAPTIC_ACTION_RUN : FG_HAPTIC_ACTION_UPDATE;
		}
	}

	if (device->effectId[FG_HAPTIC_EFFECT_SPRING] != -1 &&
	    device->stick_mode == FG_HAPTIC_MODE_NORMAL) {
		lowpass_weights(device->lowpass, dt, &current_weight, &previous_weight);
		for (int axis = 0; axis < FG_HAPTIC_AXES; axis++) {
			int mapped_axis = device->stick_axes[axis];
			if (!axis_is_available(device, mapped_axis))
				continue;

			device->effect[FG_HAPTIC_EFFECT_SPRING].condition.center[mapped_axis] =
				(signed short)fg_haptic_controller_clamp(input->trim[axis] * 32767.0f,
									-32760.0f, 32760.0f);
			float coefficient = input->stick[axis] * device->stick_gain *
				device->stick_invert[axis];
			device->params.coeff[mapped_axis] =
				coefficient * current_weight +
				previous_state.coeff[mapped_axis] * previous_weight;
			signed short output = (signed short)fg_haptic_controller_clamp(
				device->params.coeff[mapped_axis] * 32767.0f, -32760.0f, 32760.0f);
			device->effect[FG_HAPTIC_EFFECT_SPRING].condition.left_coeff[mapped_axis] = output;
			device->effect[FG_HAPTIC_EFFECT_SPRING].condition.right_coeff[mapped_axis] = output;
		}
		actions->effect[FG_HAPTIC_EFFECT_SPRING] = start_effects ?
			FG_HAPTIC_ACTION_RUN : FG_HAPTIC_ACTION_UPDATE;
	}

	if (device->effectId[FG_HAPTIC_EFFECT_STICK_SHAKER] != -1) {
		if (input->shaker_trigger && !previous_state.shaker_trigger)
			actions->effect[FG_HAPTIC_EFFECT_STICK_SHAKER] = FG_HAPTIC_ACTION_RUN;
		else if (!input->shaker_trigger && previous_state.shaker_trigger)
			actions->effect[FG_HAPTIC_EFFECT_STICK_SHAKER] = FG_HAPTIC_ACTION_STOP;
		device->params.shaker_trigger = input->shaker_trigger;
	}

	if (device->effectId[FG_HAPTIC_EFFECT_FRICTION] != -1 && start_effects)
		actions->effect[FG_HAPTIC_EFFECT_FRICTION] = FG_HAPTIC_ACTION_RUN;
	if (device->effectId[FG_HAPTIC_EFFECT_DAMPING] != -1 && start_effects)
		actions->effect[FG_HAPTIC_EFFECT_DAMPING] = FG_HAPTIC_ACTION_RUN;
}

static void apply_effect_actions(FgHapticDevice *device, const FgHapticEffectActions *actions)
{
	if (!device->device || !device->open)
		return;

	for (int slot = 0; slot < FG_HAPTIC_EFFECT_COUNT; slot++) {
		int effect_id = device->effectId[slot];
		if (effect_id < 0)
			continue;
		switch (actions->effect[slot]) {
		case FG_HAPTIC_ACTION_UPDATE:
			fg_haptic_controller_reload_effect(device, &device->effect[slot],
							   &device->effectId[slot], false);
			break;
		case FG_HAPTIC_ACTION_RUN:
			fg_haptic_controller_reload_effect(device, &device->effect[slot],
							   &device->effectId[slot], true);
			break;
		case FG_HAPTIC_ACTION_STOP:
			if (SDL_HapticStopEffect(device->device, effect_id) < 0)
				fprintf(stderr, "Stop error: %s\n", SDL_GetError());
			break;
		case FG_HAPTIC_ACTION_NONE:
			break;
		}
	}
}

bool fg_haptic_controller_init(FgHapticController *controller, size_t device_count)
{
	if (!controller || controller->previous_params || controller->device_count != 0)
		return false;

	if (device_count > 0) {
		controller->previous_params = calloc(device_count, sizeof(*controller->previous_params));
		if (!controller->previous_params)
			return false;
	}
	controller->device_count = device_count;
	return true;
}

void fg_haptic_controller_close(FgHapticController *controller)
{
	if (!controller)
		return;
	free(controller->previous_params);
	controller->previous_params = NULL;
	controller->device_count = 0;
}

bool fg_haptic_controller_step(FgHapticController *controller,
			       FgHapticDevices *devices,
			       const FgInputFrame *input,
			       unsigned int dt,
			       unsigned int runtime,
			       bool start_effects)
{
	if (!controller || !devices || !input ||
	    devices->count < 0 ||
	    controller->device_count != (size_t)devices->count ||
	    (devices->count > 0 && (!devices->items || !controller->previous_params)))
		return false;

	for (int i = 0; i < devices->count; i++) {
		FgHapticDevice *device = &devices->items[i];
		if (!device->device || !device->open) {
			memset(&device->params, 0, sizeof(device->params));
			memset(&controller->previous_params[i], 0,
			       sizeof(controller->previous_params[i]));
			continue;
		}

		FgHapticEffectActions actions = {0};
		fg_haptic_controller_calculate_device(device, input,
						      &controller->previous_params[i],
						      dt, runtime, start_effects, &actions);
		apply_effect_actions(device, &actions);
		controller->previous_params[i] = device->params;
	}
	return true;
}
