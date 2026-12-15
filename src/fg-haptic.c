#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <signal.h>
#include <time.h>

#include <SDL2/SDL.h>

#include "fg-network.h"
#include "fg-haptic-devices.h"
#include "fg-haptic-controller.h"
#include "fg-protocol.h"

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
		fg_haptic_controller_test_effects(&haptic_devices, &quit);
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
	if (fg_protocol_send_haptic_devices(network, &haptic_devices) < 0)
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
			fg_haptic_devices_stop_all(&haptic_devices);

			if (reconf_request > 1 && fg_protocol_send_haptic_devices(network, &haptic_devices) < 0) {
				exit_code = EXIT_FAILURE;
				break;
			}

			reconf_request = 0;
			if (fg_protocol_read_haptic_devices(network, &haptic_devices) < 0) {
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
			fg_haptic_devices_stop_all(&haptic_devices);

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
			if (fg_protocol_send_haptic_devices(network, &haptic_devices) < 0) {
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
