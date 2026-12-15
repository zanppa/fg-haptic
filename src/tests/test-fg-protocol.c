#include "../fg-protocol.h"
#include "../fg-haptic-devices.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

#include <SDL2/SDL_haptic.h>

#define CHECK(condition) \
	do { \
		if (!(condition)) { \
			fprintf(stderr, "Test failed at %s:%d: %s\n", __FILE__, __LINE__, #condition); \
			return -1; \
		} \
	} while (0)

typedef struct ProtocolServer {
	TCPsocket listener;
	int error;
	int command_count;
	int get_count;
	bool saw_device_name;
	bool saw_gain;
	bool saw_shaker_direction_degrees;
} ProtocolServer;

static int find_tcp_listener(TCPsocket *listener, Uint16 *port)
{
	IPaddress address;
	time_t start = time(NULL);
	Uint16 first_port = (Uint16)(30000 + ((unsigned int)start % 20000));

	for (unsigned int attempt = 0; attempt < 1000; attempt++) {
		Uint16 candidate = (Uint16)(30000 + ((first_port - 30000 + attempt) % 20000));
		if (SDLNet_ResolveHost(&address, NULL, candidate) < 0)
			return -1;
		*listener = SDLNet_TCP_Open(&address);
		if (*listener) {
			*port = candidate;
			return 0;
		}
	}

	return -1;
}

static int receive_tcp_line(TCPsocket socket, char *buffer, size_t capacity)
{
	size_t length = 0;
	while (length + 1 < capacity) {
		char byte;
		if (SDLNet_TCP_Recv(socket, &byte, 1) <= 0)
			return -1;
		if (byte == '\n')
			break;
		buffer[length++] = byte;
	}
	buffer[length] = '\0';
	return 0;
}

static int send_tcp_data(TCPsocket socket, const char *data, size_t length)
{
	while (length > 0) {
		int sent = SDLNet_TCP_Send(socket, data, (int)length);
		if (sent <= 0)
			return -1;
		data += sent;
		length -= (size_t)sent;
	}
	return 0;
}

static const char *property_value(const char *command)
{
	if (strcmp(command, "get /haptic/reconfigure\r") == 0)
		return "0\r\n";
	if (strstr(command, "/low-pass-filter"))
		return "25\r\n";
	if (strstr(command, "/pilot/gain"))
		return "0.7\r\n";
	if (strstr(command, "/stick-force/gain"))
		return "0.6\r\n";
	if (strstr(command, "/stick-force/mode"))
		return "1\r\n";
	if (strstr(command, "/ground-rumble/gain"))
		return "0.3\r\n";
	if (strstr(command, "/ground-rumble/mode"))
		return "0\r\n";
	if (strstr(command, "/pilot/x"))
		return "4\r\n";
	if (strstr(command, "/pilot/y"))
		return "-1\r\n";
	if (strstr(command, "/pilot/z"))
		return "99\r\n";
	if (strstr(command, "/stick-force/x"))
		return "0\r\n";
	if (strstr(command, "/stick-force/y"))
		return "5\r\n";
	if (strstr(command, "/stick-force/z"))
		return "-1\r\n";
	if (strstr(command, "/stick-shaker/direction"))
		return "12.5\r\n";
	if (strstr(command, "/stick-shaker/period"))
		return "250\r\n";
	if (strstr(command, "/stick-shaker/gain"))
		return "0.45\r\n";
	if (strstr(command, "/autocenter"))
		return "0.4\r\n";
	if (strstr(command, "/friction"))
		return "nan\r\n";
	if (strstr(command, "/damping"))
		return "1.5\r\n";
	if (strstr(command, "/gain"))
		return "0.8\r\n";
	return "0\r\n";
}

static int protocol_server_thread(void *data)
{
	ProtocolServer *server = data;
	TCPsocket client = NULL;
	char command[FG_NETWORK_LINE_BUFFER_SIZE];

	for (int attempt = 0; attempt < 500 && !client; attempt++) {
		client = SDLNet_TCP_Accept(server->listener);
		if (!client)
			SDL_Delay(1);
	}
	if (!client) {
		server->error = 1;
		return -1;
	}

	while (receive_tcp_line(client, command, sizeof(command)) == 0) {
		server->command_count++;
		if (strstr(command, "/device[0]/name"))
			server->saw_device_name = true;
		if (strstr(command, "/device[0]/gain "))
			server->saw_gain = true;
		if (strstr(command, "/device[0]/stick-shaker/direction 12.000000"))
			server->saw_shaker_direction_degrees = true;
		if (strncmp(command, "get ", 4) == 0) {
			server->get_count++;
			const char *response = property_value(command);
			if (send_tcp_data(client, response, strlen(response)) < 0) {
				server->error = 1;
				break;
			}
			if (strcmp(command, "get /haptic/reconfigure\r") == 0)
				break;
		}
	}

	SDLNet_TCP_Close(client);
	return 0;
}

static int test_input_parser(void)
{
	FgInputFrame frame = {0};
	const char valid[] = "2|0.1|0.2|0.3|0.4|0.5|0.6|0.7|0.8|0.9|-0.1|-0.2|-0.3|1|250";
	const char missing_field[] = "2|0.1|0.2|0.3|0.4|0.5|0.6|0.7|0.8|0.9|-0.1|-0.2|-0.3|1";
	const char out_of_range[] = "2|10.1|0.2|0.3|0.4|0.5|0.6|0.7|0.8|0.9|-0.1|-0.2|-0.3|1|250";
	const char non_finite[] = "2|nan|0.2|0.3|0.4|0.5|0.6|0.7|0.8|0.9|-0.1|-0.2|-0.3|1|250";
	const char invalid_reconfigure[] = "3|0|0|0|0|0|0|0|0|0|0|0|0|0|250";
	const char invalid_trigger[] = "2|0|0|0|0|0|0|0|0|0|0|0|0|2|250";
	const char invalid_period[] = "2|0|0|0|0|0|0|0|0|0|0|0|0|0|65536";

	CHECK(fg_protocol_parse_input(valid, &frame) == FG_PROTOCOL_FRAME);
	CHECK(frame.reconfigure == 2);
	CHECK(frame.pilot[0] == 0.1f && frame.pilot[2] == 0.3f);
	CHECK(frame.stick[0] == 0.4f && frame.stick_alt[2] == 0.9f);
	CHECK(frame.trim[0] == -0.1f && frame.trim[2] == -0.3f);
	CHECK(frame.shaker_trigger == 1 && frame.rumble_period == 250.0f);

	frame.pilot[0] = 4.0f;
	CHECK(fg_protocol_parse_input(missing_field, &frame) == FG_PROTOCOL_ERROR);
	CHECK(frame.pilot[0] == 4.0f);
	CHECK(fg_protocol_parse_input(out_of_range, &frame) == FG_PROTOCOL_ERROR);
	CHECK(fg_protocol_parse_input(non_finite, &frame) == FG_PROTOCOL_ERROR);
	CHECK(fg_protocol_parse_input(invalid_reconfigure, &frame) == FG_PROTOCOL_ERROR);
	CHECK(fg_protocol_parse_input(invalid_trigger, &frame) == FG_PROTOCOL_ERROR);
	CHECK(fg_protocol_parse_input(invalid_period, &frame) == FG_PROTOCOL_ERROR);
	CHECK(frame.pilot[0] == 4.0f);
	CHECK(fg_protocol_parse_input(NULL, &frame) == FG_PROTOCOL_ERROR);
	return 0;
}

static int send_udp_packet(UDPsocket sender, IPaddress *destination, const char *data)
{
	UDPpacket *packet = SDLNet_AllocPacket((int)strlen(data));
	if (!packet)
		return -1;

	memcpy(packet->data, data, strlen(data));
	packet->len = (int)strlen(data);
	packet->address = *destination;
	int result = SDLNet_UDP_Send(sender, -1, packet);
	SDLNet_FreePacket(packet);
	return result;
}

static int test_udp_protocol(FgNetwork *network)
{
	UDPsocket sender;
	IPaddress destination;
	FgInputFrame frame = {0};
	Uint16 port;
	FgProtocolResult result = FG_PROTOCOL_NO_DATA;
	const char valid[] = "1|0|0|0|0|0|0|0|0|0|0|0|0|0|100";
	const char invalid[] = "1|11|0|0|0|0|0|0|0|0|0|0|0|0|100";

	for (port = 40000; port < 50000; port++) {
		if (fg_network_open_udp(network, port) == 0)
			break;
	}
	CHECK(network->generic != NULL);
	sender = SDLNet_UDP_Open(0);
	CHECK(sender != NULL);
	CHECK(SDLNet_ResolveHost(&destination, "127.0.0.1", port) == 0);

	CHECK(send_udp_packet(sender, &destination, valid) == 1);
	for (int attempt = 0; attempt < 100; attempt++) {
		result = fg_protocol_receive_input(network, &frame);
		if (result != FG_PROTOCOL_NO_DATA)
			break;
		SDL_Delay(1);
	}
	CHECK(result == FG_PROTOCOL_FRAME);
	CHECK(frame.reconfigure == 1 && frame.rumble_period == 100.0f);

	CHECK(send_udp_packet(sender, &destination, invalid) == 1);
	for (int attempt = 0; attempt < 100; attempt++) {
		result = fg_protocol_receive_input(network, &frame);
		if (result != FG_PROTOCOL_NO_DATA)
			break;
		SDL_Delay(1);
	}
	CHECK(result == FG_PROTOCOL_ERROR);

	SDLNet_UDP_Close(sender);
	return 0;
}

static int test_telnet_protocol(FgNetwork *network)
{
	ProtocolServer server = {0};
	FgHapticDevice device = {0};
	FgHapticDevices devices = {0};
	TCPsocket listener = NULL;
	Uint16 port;
	IPaddress loopback;
	SDL_Thread *thread;
	int thread_status;

	CHECK(find_tcp_listener(&listener, &port) == 0);
	server.listener = listener;
	thread = SDL_CreateThread(protocol_server_thread, "protocol-server", &server);
	CHECK(thread != NULL);

	CHECK(SDLNet_ResolveHost(&loopback, "127.0.0.1", port) == 0);
	CHECK(fg_network_connect_tcp(network, loopback.host, port) == 0);

	fg_haptic_device_init_defaults(&device, 1, 3);
	devices.items = &device;
	devices.count = 1;
	snprintf(device.name, sizeof(device.name), "Test haptic device");
	device.supported = SDL_HAPTIC_CONSTANT | SDL_HAPTIC_SINE | SDL_HAPTIC_GAIN |
		SDL_HAPTIC_AUTOCENTER | SDL_HAPTIC_FRICTION | SDL_HAPTIC_DAMPER;
	device.numEffects = 8;
	device.numEffectsPlaying = 2;
	device.lowpass = 15.0f;
	device.gain = 0.5f;
	device.autocenter = 0.5f;
	device.friction = 0.35f;
	device.damping = 0.45f;
	device.shaker_dir = 1200;
	device.pilot_axes[0] = 0;
	device.pilot_axes[1] = 1;
	device.pilot_axes[2] = 2;
	device.pilot_invert[0] = device.pilot_invert[1] = device.pilot_invert[2] = 1;
	device.stick_axes[0] = 0;
	device.stick_axes[1] = 1;
	device.stick_axes[2] = 2;
	device.stick_invert[0] = device.stick_invert[1] = device.stick_invert[2] = 1;

	CHECK(fg_protocol_send_haptic_devices(network, &devices) == 0);
	CHECK(fg_protocol_read_haptic_devices(network, &devices) == 0);
	CHECK(device.lowpass == 25.0f);
	CHECK(device.gain == 0.8f && device.autocenter == 0.4f);
	CHECK(device.pilot_gain == 0.7f && device.stick_gain == 0.6f);
	CHECK(device.stick_mode == 1 && device.rumble_gain == 0.3f && device.rumble_mode == 0);
	CHECK(device.pilot_axes[0] == 1 && device.pilot_invert[0] == -1);
	CHECK(device.pilot_axes[1] == -1 && device.pilot_axes[2] == 2);
	CHECK(device.stick_axes[0] == 0 && device.stick_axes[1] == 2);
	CHECK(device.stick_axes[2] == -1);
	CHECK(device.shaker_dir == 1250 && device.shaker_period == 250);
	CHECK(device.shaker_gain == 0.45f);
	CHECK(device.friction == 0.35f && device.damping == 0.45f);

	SDL_WaitThread(thread, &thread_status);
	CHECK(thread_status == 0);
	CHECK(server.error == 0);
	CHECK(server.saw_device_name && server.saw_gain);
	CHECK(server.saw_shaker_direction_degrees);
	CHECK(server.get_count == 20);
	CHECK(server.command_count > server.get_count);

	SDLNet_TCP_Close(listener);
	fg_network_disconnect_tcp(network);
	return 0;
}

int main(void)
{
	FgNetwork network;
	int result = -1;

	if (SDL_Init(SDL_INIT_TIMER) < 0) {
		fprintf(stderr, "SDL initialization failed: %s\n", SDL_GetError());
		return 1;
	}
	if (fg_network_init(&network) < 0) {
		fprintf(stderr, "Network initialization failed: %s\n", SDLNet_GetError());
		SDL_Quit();
		return 1;
	}

	if (test_input_parser() == 0 && test_udp_protocol(&network) == 0 &&
	    test_telnet_protocol(&network) == 0)
		result = 0;

	fg_network_close(&network);
	SDL_Quit();

	if (result == 0)
		printf("Protocol tests passed\n");
	return result == 0 ? 0 : 1;
}
