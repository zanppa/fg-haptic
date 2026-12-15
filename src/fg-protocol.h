#ifndef FG_PROTOCOL_H
#define FG_PROTOCOL_H

#include <stddef.h>

#include "fg-network.h"

typedef struct FgHapticDevices FgHapticDevices;

#define FG_PROTOCOL_AXES 3
#define FG_PROTOCOL_NAME_SIZE 31

typedef enum FgProtocolResult {
	FG_PROTOCOL_ERROR = -1,
	FG_PROTOCOL_NO_DATA = 0,
	FG_PROTOCOL_FRAME = 1
} FgProtocolResult;

typedef struct FgInputFrame {
	int reconfigure;
	float pilot[FG_PROTOCOL_AXES];
	float stick[FG_PROTOCOL_AXES];
	float stick_alt[FG_PROTOCOL_AXES];
	float trim[FG_PROTOCOL_AXES];
	int shaker_trigger;
	float rumble_period;
} FgInputFrame;

typedef struct FgProtocolDevice {
	char name[FG_PROTOCOL_NAME_SIZE];
	unsigned int number;
	unsigned int supported;
	unsigned int axes;
	unsigned int num_effects;
	unsigned int num_effects_playing;

	float lowpass;
	float gain;
	float autocenter;
	float pilot_gain;
	float stick_gain;
	float shaker_gain;
	float rumble_gain;
	float friction;
	float damping;

	unsigned short shaker_direction;
	unsigned short shaker_period;
	signed char rumble_mode;
	signed char stick_mode;
	signed char pilot_axes[FG_PROTOCOL_AXES];
	signed char stick_axes[FG_PROTOCOL_AXES];
	signed char pilot_invert[FG_PROTOCOL_AXES];
	signed char stick_invert[FG_PROTOCOL_AXES];
} FgProtocolDevice;

int fg_protocol_parse_input(const char *payload, FgInputFrame *frame);
FgProtocolResult fg_protocol_receive_input(FgNetwork *network, FgInputFrame *frame);

int fg_protocol_send_devices(FgNetwork *network, const FgProtocolDevice *devices, size_t count);
int fg_protocol_read_devices(FgNetwork *network, FgProtocolDevice *devices, size_t count);
int fg_protocol_send_haptic_devices(FgNetwork *network, const FgHapticDevices *devices);
int fg_protocol_read_haptic_devices(FgNetwork *network, FgHapticDevices *devices);

#endif
