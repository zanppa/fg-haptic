// Haptic
#include <stdlib.h>
#include <SDL2/SDL.h>
#include <SDL2/SDL_haptic.h>
#include "fg-network.h"
#include "fg-haptic-devices.h"
#include "fg-haptic-controller.h"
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

#define DISCONNECT_TIMEOUT	5	// After 5 seconds of no data (after valid data) consider fgfs closed (ms)

static FgHapticDevices haptic_devices = {0};
static volatile sig_atomic_t quit = 0;

/*
 * prototypes
 */
static void request_quit(int signal)
{
	(void)signal;
	quit = 1;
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
	protocol_device->shaker_direction = device->shaker_dir;
	protocol_device->shaker_period = device->shaker_period;
	protocol_device->rumble_mode = device->rumble_mode;
	protocol_device->stick_mode = device->stick_mode;
	memcpy(protocol_device->pilot_axes, device->pilot_axes, sizeof(device->pilot_axes));
	memcpy(protocol_device->stick_axes, device->stick_axes, sizeof(device->stick_axes));
	memcpy(protocol_device->pilot_invert, device->pilot_invert, sizeof(device->pilot_invert));
	memcpy(protocol_device->stick_invert, device->stick_invert, sizeof(device->stick_invert));
}

static void copy_protocol_config_to_device(const FgProtocolDevice *protocol_device, FgHapticDevice *device)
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

	if (haptic_devices.count == 0)
		return NULL;
	protocol_devices = calloc((size_t)haptic_devices.count, sizeof(*protocol_devices));
	if (!protocol_devices)
		return NULL;
	for (int i = 0; i < haptic_devices.count; i++)
		copy_device_to_protocol(&haptic_devices.items[i], &protocol_devices[i]);
	return protocol_devices;
}

static int send_devices(FgNetwork *network)
{
	FgProtocolDevice *protocol_devices = protocol_device_snapshot();
	if (haptic_devices.count > 0 && !protocol_devices) {
		fprintf(stderr, "Could not allocate FlightGear device data\n");
		return -1;
	}
	int result = fg_protocol_send_devices(network, protocol_devices, (size_t)haptic_devices.count);
	free(protocol_devices);
	return result;
}

static int read_devices(FgNetwork *network)
{
	FgProtocolDevice *protocol_devices = protocol_device_snapshot();
	if (haptic_devices.count > 0 && !protocol_devices) {
		fprintf(stderr, "Could not allocate FlightGear device data\n");
		return -1;
	}
	int result = fg_protocol_read_devices(network, protocol_devices, (size_t)haptic_devices.count);
	for (int i = 0; i < haptic_devices.count; i++)
		copy_protocol_config_to_device(&protocol_devices[i], &haptic_devices.items[i]);
	free(protocol_devices);
	return result;
}

void test_effects(void)
{
	unsigned int start;
	unsigned int runtime = 0.0;
	unsigned int dt;
	bool first_start = true;

	for (int i = 0; i < haptic_devices.count && !quit; i++) {
		printf("\nTesting device number %d, %s.\n", i + 1, haptic_devices.items[i].name);
		printf("HOLD FIRMLY TO YOUR JOYSTICK DURING THE TEST!\n\n");

		if (haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_SPRING] != -1) {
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

				haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.left_coeff[0] = strength;
				haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.right_coeff[0] = strength;
				haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.left_coeff[1] = strength;
				haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.right_coeff[1] = strength;
				haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.left_coeff[2] = strength;
				haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_SPRING].condition.right_coeff[2] = strength;

				fg_haptic_controller_reload_effect(&haptic_devices.items[i], &haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_SPRING], &haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_SPRING], first_start);

				SDL_Delay(200);
				first_start = false;
			} while (runtime < start + 10000 && !quit);

			if (haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_SPRING] != -1) SDL_HapticStopEffect(haptic_devices.items[i].device, haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_SPRING]);
			if (quit) break;

		} else
			printf("Skipping spring test: Not supported or effect creation was failed\n");


		if (haptic_devices.items[i].supported & SDL_HAPTIC_CONSTANT) {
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

				if (haptic_devices.items[i].axes > 0 && haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_X] != -1) {
					haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_CONST_X].constant.level = (signed short)fg_haptic_controller_clamp(x, -32760.0, 32760.0);
					fg_haptic_controller_reload_effect(&haptic_devices.items[i], &haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_CONST_X], &haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_X], first_start);
				}
				if (haptic_devices.items[i].axes > 1 && haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_Y] != -1) {
					haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_CONST_Y].constant.level = (signed short)fg_haptic_controller_clamp(y, -32760.0, 32760.0);
					fg_haptic_controller_reload_effect(&haptic_devices.items[i], &haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_CONST_Y], &haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_Y], first_start);
				}
				if (haptic_devices.items[i].axes > 2 && haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_Z] != -1) {
					haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_CONST_Z].constant.level = (signed short)fg_haptic_controller_clamp(z, -32760.0, 32760.0);
					fg_haptic_controller_reload_effect(&haptic_devices.items[i], &haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_CONST_Z], &haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_Z], first_start);
				}
				first_start = false;
				SDL_Delay(100);
			} while (runtime < start + 6500 && !quit);

			if (haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_X] != -1) SDL_HapticStopEffect(haptic_devices.items[i].device, haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_X]);
			if (haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_Y] != -1) SDL_HapticStopEffect(haptic_devices.items[i].device, haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_Y]);
			if (haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_Z] != -1) SDL_HapticStopEffect(haptic_devices.items[i].device, haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_CONST_Z]);
			if (quit) break;

		} else
			printf("Skipping constant force test: Not supported or effect creation was failed\n");

		if ((haptic_devices.items[i].supported & SDL_HAPTIC_SINE) && haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_STICK_SHAKER] != -1) {
			printf("Press [enter] to start rumble test (2 seconds).\n");
			getchar();
			if (quit) break;

			fg_haptic_controller_reload_effect(&haptic_devices.items[i], &haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_STICK_SHAKER], &haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_STICK_SHAKER], true);

			start = SDL_GetTicks();
			do {
				runtime = SDL_GetTicks();
				SDL_Delay(100);
			} while (runtime < start + 2000 && !quit);

			if (haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_STICK_SHAKER] != -1) SDL_HapticStopEffect(haptic_devices.items[i].device, haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_STICK_SHAKER]);
			if (quit) break;

		} else
			printf("Skipping rumble test: Not supported or effect creation was failed\n");

		if (haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_GROUND_NOTCH] != -1) {
			printf("Press [enter] to start ground notch test (6 seconds).\n");
			getchar();
			if (quit) break;

			first_start = true;
			start = SDL_GetTicks();
			do {
				runtime = SDL_GetTicks();
				dt = runtime - start;

				haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH].periodic.period = 100 + (6000 - dt) / 15;

				fg_haptic_controller_reload_effect(&haptic_devices.items[i], &haptic_devices.items[i].effect[FG_HAPTIC_EFFECT_GROUND_NOTCH], &haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_GROUND_NOTCH], first_start);

				SDL_Delay(100);
				first_start = false;
			} while (runtime < start + 6000 && !quit);

			if (haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_GROUND_NOTCH] != -1) SDL_HapticStopEffect(haptic_devices.items[i].device, haptic_devices.items[i].effectId[FG_HAPTIC_EFFECT_GROUND_NOTCH]);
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
	FgNetwork network_state = {0};
	FgNetwork *network = &network_state;
	FgHapticController controller = {0};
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
	if (!fg_haptic_devices_open(&haptic_devices))
		goto cleanup;

	// Create & upload force feedback effects
	fg_haptic_devices_create_effects(&haptic_devices);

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

	if (!fg_haptic_controller_init(&controller, (size_t)haptic_devices.count)) {
		fprintf(stderr, "Could not allocate haptic controller state\n");
		goto cleanup;
	}

	printf("Running...\n");
	exit_code = EXIT_SUCCESS;

	// Main loop

	disco_timeout = time(NULL);
	while (!quit && !network->tcp_disconnected)
	{
		dt = runtime;
		runtime = SDL_GetTicks();	// Run time in ms
		dt = runtime - dt;

		// Read new parameters
		old_reconf = reconf_request;
		FgProtocolResult input_result = fg_protocol_receive_input(network, &new_params);
		if (input_result == FG_PROTOCOL_FRAME) {
			if (new_params.reconfigure)
				reconf_request = new_params.reconfigure;
			// Valid data received, reset timeout
			disco_timeout = time(NULL);
		}

		if (!fg_haptic_controller_step(&controller, &haptic_devices, &new_params,
					       dt, runtime, start_effects)) {
			fprintf(stderr, "Invalid haptic controller state\n");
			exit_code = EXIT_FAILURE;
			break;
		}
		start_effects = false;

		// Reconfigure the system if reconfiguration was requested
		//printf("%d %d\n", reconf_request, old_reconf);
		if (reconf_request && !old_reconf) {
			// Stop all effects from playing when reconfiguring
			for(int i = 0; i < haptic_devices.count; i++)
				if (haptic_devices.items[i].device && haptic_devices.items[i].open)
					SDL_HapticStopAll(haptic_devices.items[i].device);

			if (reconf_request > 1 && send_devices(network) < 0) {
				exit_code = EXIT_FAILURE;
				break;
			}

			reconf_request = 0;
			if (read_devices(network) < 0) {
				exit_code = EXIT_FAILURE;
				break;
			}
			fg_haptic_devices_create_effects(&haptic_devices);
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
			for(int i = 0; i < haptic_devices.count; i++)
				if (haptic_devices.items[i].device && haptic_devices.items[i].open)
					SDL_HapticStopAll(haptic_devices.items[i].device);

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

	fg_haptic_controller_close(&controller);

	fg_haptic_devices_close(&haptic_devices);

	SDL_Quit();

	return exit_code;
}
