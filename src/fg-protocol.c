#include "fg-protocol.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <SDL2/SDL_haptic.h>

#include "fg-haptic-devices.h"

#define READ_TIMEOUT_SECONDS 30
#define MODE_OFF (-1)
#define MODE_NORMAL 0
#define MODE_ALTERNATE 1

static const char protocol_axes[FG_PROTOCOL_AXES] = {'x', 'y', 'z'};

static bool finite_range(float value, float low, float high)
{
	return isfinite(value) && value >= low && value <= high;
}

int fg_protocol_parse_input(const char *payload, FgInputFrame *frame)
{
	FgInputFrame parsed = {0};
	int fields_read;

	if (!payload || !frame)
		return FG_PROTOCOL_ERROR;

	fields_read = sscanf(payload, "%d|%f|%f|%f|%f|%f|%f|%f|%f|%f|%f|%f|%f|%d|%f",
			     &parsed.reconfigure,
			     &parsed.pilot[0], &parsed.pilot[1], &parsed.pilot[2],
			     &parsed.stick[0], &parsed.stick[1], &parsed.stick[2],
			     &parsed.stick_alt[0], &parsed.stick_alt[1], &parsed.stick_alt[2],
			     &parsed.trim[0], &parsed.trim[1], &parsed.trim[2],
			     &parsed.shaker_trigger, &parsed.rumble_period);
	// DEBUG
	printf("> %s (%d)\n", payload, fields_read);
	if (fields_read != 15 || parsed.reconfigure < 0 || parsed.reconfigure > 2)
		return FG_PROTOCOL_ERROR;

	for (int axis = 0; axis < FG_PROTOCOL_AXES; axis++) {
		if (!finite_range(parsed.pilot[axis], -10.0f, 10.0f) ||
		    !finite_range(parsed.stick[axis], -10.0f, 10.0f) ||
		    !finite_range(parsed.stick_alt[axis], -10.0f, 10.0f) ||
		    !finite_range(parsed.trim[axis], -10.0f, 10.0f))
			return FG_PROTOCOL_ERROR;
	}
	if (parsed.shaker_trigger < 0 || parsed.shaker_trigger > 1 ||
	    !finite_range(parsed.rumble_period, 0.0f, (float)UINT16_MAX))
		return FG_PROTOCOL_ERROR;

	*frame = parsed;
	return FG_PROTOCOL_FRAME;
}

FgProtocolResult fg_protocol_receive_input(FgNetwork *network, FgInputFrame *frame)
{
	char payload[FG_NETWORK_DATAGRAM_BUFFER_SIZE];
	int result;

	if (!network || !frame)
		return FG_PROTOCOL_ERROR;

	result = fg_network_receive_datagram(network, payload, sizeof(payload), NULL);
	if (result == 0)
		return FG_PROTOCOL_NO_DATA;
	if (result < 0)
		return FG_PROTOCOL_ERROR;

	if (fg_protocol_parse_input(payload, frame) == FG_PROTOCOL_FRAME)
		return FG_PROTOCOL_FRAME;

	fprintf(stderr, "Error reading generic I/O: invalid frame\n");
	return FG_PROTOCOL_ERROR;
}

int fg_protocol_send_devices(FgNetwork *network, const FgProtocolDevice *devices, size_t count)
{
	if (!network || (count > 0 && !devices))
		return -1;

#define SEND(...) do { if (fg_network_sendf(network, __VA_ARGS__) < 0) return -1; } while (0)

	SEND("set /haptic/reconfigure 0");

	for (size_t i = 0; i < count; i++) {
		const FgProtocolDevice *device = &devices[i];

		SEND("set /haptic/device[%d]/number %u", (int)i, device->number);
		SEND("set /haptic/device[%d]/name %s", (int)i, device->name);
		SEND("set /haptic/device[%d]/supported %u", (int)i, device->supported);
		SEND("set /haptic/device[%d]/axes %u", (int)i, device->axes);
		SEND("set /haptic/device[%d]/num-effects %u", (int)i, device->num_effects);
		SEND("set /haptic/device[%d]/num-effects-playing %u", (int)i, device->num_effects_playing);
		SEND("set /haptic/device[%d]/low-pass-filter %.6f", (int)i, device->lowpass);

		if (device->supported & SDL_HAPTIC_CONSTANT) {
			for (int axis = 0; axis < FG_PROTOCOL_AXES; axis++) {
				SEND("set /haptic/device[%d]/pilot/%c %d", (int)i, protocol_axes[axis],
				     device->pilot_axes[axis] + (device->pilot_invert[axis] < 0 ? FG_PROTOCOL_AXES : 0));
				SEND("set /haptic/device[%d]/stick-force/%c %d", (int)i, protocol_axes[axis],
				     device->stick_axes[axis] + (device->stick_invert[axis] < 0 ? FG_PROTOCOL_AXES : 0));
			}
			SEND("set /haptic/device[%d]/pilot/gain %f", (int)i, device->pilot_gain);
			SEND("set /haptic/device[%d]/pilot/supported 1", (int)i);
			SEND("set /haptic/device[%d]/stick-force/supported 1", (int)i);
			SEND("set /haptic/device[%d]/stick-force/alternate 1", (int)i);
			SEND("set /haptic/device[%d]/stick-force/gain %f", (int)i, device->stick_gain);
			SEND("set /haptic/device[%d]/stick-force/mode 1", (int)i);
			SEND("set /haptic/device[%d]/ground-rumble/supported 1", (int)i);
			SEND("set /haptic/device[%d]/ground-rumble/alternate 1", (int)i);
			SEND("set /haptic/device[%d]/ground-rumble/period 0.0", (int)i);
			SEND("set /haptic/device[%d]/ground-rumble/gain %f", (int)i, device->rumble_gain);
			SEND("set /haptic/device[%d]/ground-rumble/mode 0", (int)i);
		}

		if (device->supported & SDL_HAPTIC_SPRING) {
			SEND("set /haptic/device[%d]/stick-force/supported 1", (int)i);
			SEND("set /haptic/device[%d]/stick-force/normal 1", (int)i);
			SEND("set /haptic/device[%d]/stick-force/gain %f", (int)i, device->stick_gain);
			SEND("set /haptic/device[%d]/stick-force/mode 0", (int)i);
		}
		if (device->supported & SDL_HAPTIC_SINE) {
			SEND("set /haptic/device[%d]/stick-shaker/supported 1", (int)i);
			SEND("set /haptic/device[%d]/stick-shaker/direction %f", (int)i, device->shaker_direction);
			SEND("set /haptic/device[%d]/stick-shaker/period %f", (int)i, device->shaker_period);
			SEND("set /haptic/device[%d]/stick-shaker/gain %f", (int)i, device->shaker_gain);
			SEND("set /haptic/device[%d]/stick-shaker/trigger 0", (int)i);
		}
		if (device->supported & SDL_HAPTIC_SAWTOOTHDOWN) {
			SEND("set /haptic/device[%d]/ground-rumble/supported 1", (int)i);
			SEND("set /haptic/device[%d]/ground-rumble/normal 1", (int)i);
			SEND("set /haptic/device[%d]/ground-rumble/period 0.0", (int)i);
			SEND("set /haptic/device[%d]/ground-rumble/gain %f", (int)i, device->rumble_gain);
		}
		if (device->supported & SDL_HAPTIC_GAIN) {
			SEND("set /haptic/device[%d]/gain %f", (int)i, device->gain);
			SEND("set /haptic/device[%d]/gain-supported 1", (int)i);
		}
		if (device->supported & SDL_HAPTIC_AUTOCENTER) {
			SEND("set /haptic/device[%d]/autocenter %f", (int)i, device->autocenter);
			SEND("set /haptic/device[%d]/autocenter-supported 1", (int)i);
		}
		if (device->supported & SDL_HAPTIC_FRICTION) {
			SEND("set /haptic/device[%d]/friction %f", (int)i, device->friction);
			SEND("set /haptic/device[%d]/friction-supported 1", (int)i);
		}
		if (device->supported & SDL_HAPTIC_DAMPER) {
			SEND("set /haptic/device[%d]/damping %f", (int)i, device->damping);
			SEND("set /haptic/device[%d]/damping-supported 1", (int)i);
		}
	}

	SEND("set /haptic/devices-reconfigured 1");

#undef SEND

	return 0;
}

int fg_protocol_read_devices(FgNetwork *network, FgProtocolDevice *devices, size_t count)
{
	const char *response;
	int integer;
	float value;
	int retries = 0;

	if (!network || (count > 0 && !devices))
		return -1;

	fg_network_flush_tcp(network);
	printf("Reading device setup from FG\n");

	for (size_t i = 0; i < count && !network->tcp_disconnected; i++) {
		FgProtocolDevice *device = &devices[i];
		int index = (int)i;
		printf("  Device %d\n", index);

#define GET_VALUE(...) do { \
		if (fg_network_sendf(network, __VA_ARGS__) < 0) return -1; \
		response = fg_network_read_line(network, READ_TIMEOUT_SECONDS); \
		if (network->tcp_disconnected) return -1; \
	} while (0)

		GET_VALUE("get /haptic/device[%d]/low-pass-filter", index);
		if (response && sscanf(response, "%f", &value) == 1 &&
		    finite_range(value, 0.0f, 1000.0f)) {
			device->lowpass = value;
			printf("    LP filter %f\n", value);
		}
		if (device->supported & SDL_HAPTIC_GAIN) {
			GET_VALUE("get /haptic/device[%d]/gain", index);
			if (response && sscanf(response, "%f", &value) == 1 &&
			    finite_range(value, 0.0f, 1.0f)) {
				device->gain = value;
				printf("    Gain %f\n", value);
			}
		}
		if (device->supported & SDL_HAPTIC_AUTOCENTER) {
			GET_VALUE("get /haptic/device[%d]/autocenter", index);
			if (response && sscanf(response, "%f", &value) == 1 &&
			    finite_range(value, 0.0f, 1.0f)) {
				device->autocenter = value;
				printf("    Autocenter %f\n", value);
			}
		}
		if (device->supported & SDL_HAPTIC_CONSTANT) {
			GET_VALUE("get /haptic/device[%d]/pilot/gain", index);
			if (response && sscanf(response, "%f", &value) == 1 &&
			    finite_range(value, 0.0f, 1.0f)) {
				device->pilot_gain = value;
				printf("    Pilot gain %f\n", value);
			}
			GET_VALUE("get /haptic/device[%d]/stick-force/gain", index);
			if (response && sscanf(response, "%f", &value) == 1 &&
			    finite_range(value, 0.0f, 1.0f)) {
				device->stick_gain = value;
				printf("    Stick force gain %f\n", value);
			}
			GET_VALUE("get /haptic/device[%d]/stick-force/mode", index);
			if (response && sscanf(response, "%d", &integer) == 1 &&
			    integer >= MODE_OFF && integer <= MODE_ALTERNATE) {
				device->stick_mode = (signed char)integer;
				printf("    Stick force mode %d\n", integer);
			}
			GET_VALUE("get /haptic/device[%d]/ground-rumble/gain", index);
			if (response && sscanf(response, "%f", &value) == 1 &&
			    finite_range(value, 0.0f, 1.0f)) {
				device->rumble_gain = value;
				printf("    Ground rumble gain %f\n", value);
			}
			GET_VALUE("get /haptic/device[%d]/ground-rumble/mode", index);
			if (response && sscanf(response, "%d", &integer) == 1 &&
			    integer >= MODE_OFF && integer <= MODE_ALTERNATE) {
				device->rumble_mode = (signed char)integer;
				printf("    Ground rumble mode %d\n", integer);
			}

			for (int axis = 0; axis < FG_PROTOCOL_AXES; axis++) {
				GET_VALUE("get /haptic/device[%d]/pilot/%c", index, protocol_axes[axis]);
				if (response && sscanf(response, "%d", &integer) == 1) {
					if (integer == -1) {
						device->pilot_invert[axis] = 1;
						device->pilot_axes[axis] = -1;
					} else if (integer >= FG_PROTOCOL_AXES && integer < FG_PROTOCOL_AXES * 2) {
						device->pilot_invert[axis] = -1;
						device->pilot_axes[axis] = (signed char)(integer % FG_PROTOCOL_AXES);
					} else if (integer >= 0 && integer < FG_PROTOCOL_AXES) {
						device->pilot_invert[axis] = 1;
						device->pilot_axes[axis] = (signed char)integer;
					}
				}
				if (response) {
					if (device->pilot_axes[axis] >= 0)
						printf("Pilot force axis (sim) %c: (joystick) %c %s\n",
						       protocol_axes[axis], protocol_axes[device->pilot_axes[axis]],
						       device->pilot_invert[axis] > 0 ? "" : "inv");
					else
						printf("Pilot force axis (sim) %c: disabled\n", protocol_axes[axis]);
				}

				GET_VALUE("get /haptic/device[%d]/stick-force/%c", index, protocol_axes[axis]);
				if (response && sscanf(response, "%d", &integer) == 1) {
					if (integer == -1) {
						device->stick_invert[axis] = 1;
						device->stick_axes[axis] = -1;
					} else if (integer >= FG_PROTOCOL_AXES && integer < FG_PROTOCOL_AXES * 2) {
						device->stick_invert[axis] = -1;
						device->stick_axes[axis] = (signed char)(integer % FG_PROTOCOL_AXES);
					} else if (integer >= 0 && integer < FG_PROTOCOL_AXES) {
						device->stick_invert[axis] = 1;
						device->stick_axes[axis] = (signed char)integer;
					}
				}
				if (response) {
					if (device->stick_axes[axis] >= 0)
						printf("Stick force axis (sim) %c: (joystick) %c %s\n",
						       protocol_axes[axis], protocol_axes[device->stick_axes[axis]],
						       device->stick_invert[axis] > 0 ? "" : "inv");
					else
						printf("Stick force axis (sim) %c: disabled\n", protocol_axes[axis]);
				}
			}
		}
		if (device->supported & SDL_HAPTIC_SINE) {
			GET_VALUE("get /haptic/device[%d]/stick-shaker/direction", index);
			if (response && sscanf(response, "%f", &value) == 1 &&
			    finite_range(value, 0.0f, 360.0f))
				device->shaker_direction = value;
			GET_VALUE("get /haptic/device[%d]/stick-shaker/period", index);
			if (response && sscanf(response, "%f", &value) == 1 &&
			    finite_range(value, 1.0f, 10000.0f))
				device->shaker_period = (unsigned short)value;
			GET_VALUE("get /haptic/device[%d]/stick-shaker/gain", index);
			if (response && sscanf(response, "%f", &value) == 1 &&
			    finite_range(value, 0.0f, 1.0f))
				device->shaker_gain = value;
		}
		if (device->supported & SDL_HAPTIC_FRICTION) {
			GET_VALUE("get /haptic/device[%d]/friction", index);
			if (response && sscanf(response, "%f", &value) == 1 &&
			    finite_range(value, 0.0f, 1.0f)) {
				device->friction = value;
				printf("    Friction %f\n", value);
			}
		}
		if (device->supported & SDL_HAPTIC_DAMPER) {
			GET_VALUE("get /haptic/device[%d]/damping", index);
			if (response && sscanf(response, "%f", &value) == 1 &&
			    finite_range(value, 0.0f, 1.0f)) {
				device->damping = value;
				printf("    Damping %f\n", value);
			}
		}

#undef GET_VALUE

	}

	int data = 1;
	do {
		if (fg_network_sendf(network, "set /haptic/reconfigure 0") < 0)
			return -1;
		printf("Marking reconfiguration done...\n");
		int reads = 0;
		do {
			reads++;
			data = 1;
			if (fg_network_sendf(network, "get /haptic/reconfigure") < 0)
				return -1;
			response = fg_network_read_line(network, READ_TIMEOUT_SECONDS);
			if (response)
				sscanf(response, "%d", &data);
			if (network->tcp_disconnected)
				return -1;
		} while (data && reads < 30);
		retries++;

		if (!data)
			break;
		SDL_Delay(5000);
	} while (retries < 20 && !network->tcp_disconnected);

	printf("Done\n");
	if (fg_network_flush_udp(network) < 0)
		return -1;
	return network->tcp_disconnected ? -1 : 0;
}

static void copy_device_to_protocol(const FgHapticDevice *device, FgProtocolDevice *protocol_device)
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
	protocol_device->shaker_direction = (float)device->shaker_dir / 100.0f;
	protocol_device->shaker_period = device->shaker_period;
	protocol_device->rumble_mode = device->rumble_mode;
	protocol_device->stick_mode = device->stick_mode;
	memcpy(protocol_device->pilot_axes, device->pilot_axes, sizeof(device->pilot_axes));
	memcpy(protocol_device->stick_axes, device->stick_axes, sizeof(device->stick_axes));
	memcpy(protocol_device->pilot_invert, device->pilot_invert, sizeof(device->pilot_invert));
	memcpy(protocol_device->stick_invert, device->stick_invert, sizeof(device->stick_invert));
}

static void copy_protocol_config_to_device(const FgProtocolDevice *protocol_device,
					   FgHapticDevice *device)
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
	device->shaker_dir = (unsigned short)(protocol_device->shaker_direction * 100.0f + 0.5f);
	device->shaker_period = protocol_device->shaker_period;
	device->rumble_mode = protocol_device->rumble_mode;
	device->stick_mode = protocol_device->stick_mode;
	memcpy(device->pilot_axes, protocol_device->pilot_axes, sizeof(device->pilot_axes));
	memcpy(device->stick_axes, protocol_device->stick_axes, sizeof(device->stick_axes));
	memcpy(device->pilot_invert, protocol_device->pilot_invert, sizeof(device->pilot_invert));
	memcpy(device->stick_invert, protocol_device->stick_invert, sizeof(device->stick_invert));
}

static FgProtocolDevice *protocol_device_snapshot(const FgHapticDevices *devices)
{
	FgProtocolDevice *protocol_devices;

	if (devices->count == 0)
		return NULL;
	protocol_devices = calloc((size_t)devices->count, sizeof(*protocol_devices));
	if (!protocol_devices)
		return NULL;
	for (int i = 0; i < devices->count; i++)
		copy_device_to_protocol(&devices->items[i], &protocol_devices[i]);
	return protocol_devices;
}

int fg_protocol_send_haptic_devices(FgNetwork *network, const FgHapticDevices *devices)
{
	FgProtocolDevice *protocol_devices;
	int result;

	if (!devices || devices->count < 0 || (devices->count > 0 && !devices->items))
		return -1;
	protocol_devices = protocol_device_snapshot(devices);
	if (devices->count > 0 && !protocol_devices) {
		fprintf(stderr, "Could not allocate FlightGear device data\n");
		return -1;
	}
	result = fg_protocol_send_devices(network, protocol_devices, (size_t)devices->count);
	free(protocol_devices);
	return result;
}

int fg_protocol_read_haptic_devices(FgNetwork *network, FgHapticDevices *devices)
{
	FgProtocolDevice *protocol_devices;
	int result;

	if (!devices || devices->count < 0 || (devices->count > 0 && !devices->items))
		return -1;
	protocol_devices = protocol_device_snapshot(devices);
	if (devices->count > 0 && !protocol_devices) {
		fprintf(stderr, "Could not allocate FlightGear device data\n");
		return -1;
	}
	result = fg_protocol_read_devices(network, protocol_devices, (size_t)devices->count);
	for (int i = 0; i < devices->count; i++)
		copy_protocol_config_to_device(&protocol_devices[i], &devices->items[i]);
	free(protocol_devices);
	return result;
}
