#include "../fg-network.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

#define CHECK(condition) \
	do { \
		if (!(condition)) { \
			fprintf(stderr, "Test failed at %s:%d: %s\n", __FILE__, __LINE__, #condition); \
			return -1; \
		} \
	} while (0)

static int send_udp_packet(UDPsocket sender, IPaddress *destination, const char *data, size_t length)
{
	UDPpacket *packet = SDLNet_AllocPacket((int)length);
	if (!packet)
		return -1;

	memcpy(packet->data, data, length);
	packet->len = (int)length;
	packet->address = *destination;
	int result = SDLNet_UDP_Send(sender, -1, packet);
	SDLNet_FreePacket(packet);
	return result;
}

static int test_udp(FgNetwork *network)
{
	Uint16 port;
	UDPsocket sender;
	IPaddress destination;
	UDPpacket *outgoing;
	char received[FG_NETWORK_DATAGRAM_BUFFER_SIZE];
	size_t received_length = 0;
	volatile sig_atomic_t cancel_wait = 1;
	const char discovery[] = "discovery";
	const char message[] = "1|0.5|0.0";
	int result = 0;

	for (port = 40000; port < 50000; port++) {
		if (fg_network_open_udp(network, port) == 0)
			break;
	}
	CHECK(network->generic != NULL);
	CHECK(fg_network_wait_for_peer(network, 30, &cancel_wait) == 0);

	sender = SDLNet_UDP_Open(0);
	CHECK(sender != NULL);
	CHECK(SDLNet_ResolveHost(&destination, "127.0.0.1", port) == 0);

	CHECK(send_udp_packet(sender, &destination, discovery, sizeof(discovery) - 1) == 1);
	CHECK(fg_network_wait_for_peer(network, 1, NULL) == destination.host);

	CHECK(send_udp_packet(sender, &destination, message, sizeof(message) - 1) == 1);
	for (int attempt = 0; attempt < 100; attempt++) {
		result = fg_network_receive_datagram(network, received, sizeof(received), &received_length);
		if (result != 0)
			break;
		SDL_Delay(1);
	}
	CHECK(result == 1);
	CHECK(received_length == sizeof(message) - 1);
	CHECK(strcmp(received, message) == 0);

	outgoing = SDLNet_AllocPacket(FG_NETWORK_DATAGRAM_BUFFER_SIZE);
	CHECK(outgoing != NULL);
	memset(outgoing->data, 'x', FG_NETWORK_DATAGRAM_BUFFER_SIZE);
	outgoing->len = FG_NETWORK_DATAGRAM_BUFFER_SIZE;
	outgoing->address = destination;
	CHECK(SDLNet_UDP_Send(sender, -1, outgoing) == 1);
	SDLNet_FreePacket(outgoing);

	for (int attempt = 0; attempt < 100; attempt++) {
		result = fg_network_receive_datagram(network, received, sizeof(received), &received_length);
		if (result != 0)
			break;
		SDL_Delay(1);
	}
	CHECK(result == -1);

	SDLNet_UDP_Close(sender);
	return 0;
}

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

static int test_tcp(FgNetwork *network)
{
	IPaddress loopback;
	TCPsocket listener = NULL;
	TCPsocket client = NULL;
	Uint16 port;
	char received[64];
	char overlong[FG_NETWORK_LINE_BUFFER_SIZE + 100];
	const char response[] = "ready\r\n";

	CHECK(find_tcp_listener(&listener, &port) == 0);
	CHECK(SDLNet_ResolveHost(&loopback, "127.0.0.1", port) == 0);
	CHECK(fg_network_connect_tcp(network, loopback.host, port) == 0);

	client = SDLNet_TCP_Accept(listener);
	CHECK(client != NULL);
	CHECK(fg_network_sendf(network, "set /test/value %d", 42) == (int)strlen("set /test/value 42\r\n"));
	CHECK(receive_tcp_line(client, received, sizeof(received)) == 0);
	CHECK(strcmp(received, "set /test/value 42\r") == 0);

	memset(overlong, 'x', sizeof(overlong));
	overlong[sizeof(overlong) - 2] = '\r';
	overlong[sizeof(overlong) - 1] = '\n';
	CHECK(send_tcp_data(client, overlong, sizeof(overlong)) == 0);
	CHECK(fg_network_read_line(network, 2) == NULL);
	CHECK(!network->tcp_disconnected);

	CHECK(send_tcp_data(client, response, sizeof(response) - 1) == 0);
	CHECK(strcmp(fg_network_read_line(network, 2), "ready") == 0);

	SDLNet_TCP_Close(client);
	SDLNet_TCP_Close(listener);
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

	if (test_udp(&network) == 0 && test_tcp(&network) == 0)
		result = 0;

	fg_network_close(&network);
	SDL_Quit();

	if (result == 0)
		printf("Networking tests passed\n");
	return result == 0 ? 0 : 1;
}
