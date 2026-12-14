#include "fg-network.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define MAXMSG FG_NETWORK_LINE_BUFFER_SIZE

int fg_network_init(FgNetwork *network)
{
	if (!network)
		return -1;

	memset(network, 0, sizeof(*network));
	if (SDLNet_Init() < 0)
		return -1;
	network->initialized = true;

	network->socket_set = SDLNet_AllocSocketSet(2);
	if (!network->socket_set) {
		fg_network_close(network);
		return -1;
	}

	return 0;
}

void fg_network_disconnect_tcp(FgNetwork *network)
{
	if (!network)
		return;

	if (network->telnet) {
		if (network->socket_set)
			SDLNet_TCP_DelSocket(network->socket_set, network->telnet);
		SDLNet_TCP_Close(network->telnet);
		network->telnet = NULL;
	}
	network->tcp_disconnected = true;
}

void fg_network_close(FgNetwork *network)
{
	if (!network)
		return;

	fg_network_disconnect_tcp(network);

	if (network->generic) {
		SDLNet_UDP_Close(network->generic);
		network->generic = NULL;
	}
	if (network->udp_packet) {
		SDLNet_FreePacket(network->udp_packet);
		network->udp_packet = NULL;
	}
	if (network->socket_set) {
		SDLNet_FreeSocketSet(network->socket_set);
		network->socket_set = NULL;
	}
	if (network->initialized) {
		SDLNet_Quit();
		network->initialized = false;
	}
}

int fg_network_open_udp(FgNetwork *network, Uint16 port)
{
	if (!network || !network->initialized || network->generic)
		return -1;

	network->generic = SDLNet_UDP_Open(port);
	if (!network->generic)
		return -1;

	network->udp_packet = SDLNet_AllocPacket(FG_NETWORK_DATAGRAM_BUFFER_SIZE);
	if (!network->udp_packet) {
		SDLNet_UDP_Close(network->generic);
		network->generic = NULL;
		return -1;
	}

	return 0;
}

Uint32 fg_network_wait_for_peer(FgNetwork *network, unsigned int timeout_seconds,
				const volatile sig_atomic_t *cancel_requested)
{
	time_t start;

	if (!network || !network->generic || !network->udp_packet)
		return 0;

	start = time(NULL);
	do {
		int result;

		if (cancel_requested && *cancel_requested)
			return 0;
		SDL_Delay(50);
		result = SDLNet_UDP_Recv(network->generic, network->udp_packet);
		if (result > 0)
			return network->udp_packet->address.host;
	} while ((!cancel_requested || !*cancel_requested) &&
		 (unsigned int)(time(NULL) - start) < timeout_seconds);

	if (cancel_requested && *cancel_requested)
		return 0;
	fprintf(stderr, "Timed out waiting for a FlightGear UDP packet\n");
	return 0;
}

int fg_network_receive_datagram(FgNetwork *network, char *buffer, size_t capacity, size_t *length)
{
	int result;
	size_t packet_length;

	if (!network || !network->generic || !network->udp_packet || !buffer || capacity == 0)
		return -1;

	result = SDLNet_UDP_Recv(network->generic, network->udp_packet);
	if (result <= 0)
		return result;

	packet_length = (size_t)network->udp_packet->len;
	if (packet_length == 0 ||
	    packet_length >= (size_t)network->udp_packet->maxlen ||
	    packet_length >= capacity)
		return -1;

	memcpy(buffer, network->udp_packet->data, packet_length);
	buffer[packet_length] = '\0';
	if (length)
		*length = packet_length;

	return 1;
}

int fg_network_flush_udp(FgNetwork *network)
{
	int result;
	int packets = 0;

	if (!network || !network->generic || !network->udp_packet)
		return -1;

	while ((result = SDLNet_UDP_Recv(network->generic, network->udp_packet)) > 0)
		packets++;

	return result < 0 ? -1 : packets;
}

static TCPsocket fg_network_open_tcp(Uint32 host, Uint16 port)
{
	IPaddress address;
	TCPsocket socket;

	if (host) {
		char hostname[32];
		snprintf(hostname, sizeof(hostname), "%u.%u.%u.%u",
			 host & 0xFF, (host >> 8) & 0xFF,
			 (host >> 16) & 0xFF, (host >> 24) & 0xFF);
		if (SDLNet_ResolveHost(&address, hostname, port) == -1)
			return NULL;
		return SDLNet_TCP_Open(&address);
	}

	if (SDLNet_ResolveHost(&address, NULL, port) == -1)
		return NULL;
	socket = SDLNet_TCP_Open(&address);
	if (!socket)
		return NULL;

	time_t start = time(NULL);
	TCPsocket client;
	do {
		SDL_Delay(50);
		client = SDLNet_TCP_Accept(socket);
	} while (!client &&
		 (unsigned int)(time(NULL) - start) < FG_NETWORK_CONNECT_TIMEOUT_SECONDS);

	SDLNet_TCP_Close(socket);
	return client;
}

int fg_network_connect_tcp(FgNetwork *network, Uint32 host, Uint16 port)
{
	TCPsocket socket;

	if (!network || !network->initialized || !network->socket_set)
		return -1;

	fg_network_disconnect_tcp(network);
	socket = fg_network_open_tcp(host, port);
	if (!socket)
		return -1;

	if (SDLNet_TCP_AddSocket(network->socket_set, socket) < 0) {
		SDLNet_TCP_Close(socket);
		return -1;
	}

	network->telnet = socket;
	network->tcp_disconnected = false;
	return 0;
}

int fg_network_sendf(FgNetwork *network, const char *format, ...)
{
	char buffer[MAXMSG];
	va_list arguments;
	int formatted_length;
	size_t remaining;
	const char *position;

	if (!network || !network->telnet || network->tcp_disconnected)
		return -1;

	va_start(arguments, format);
	formatted_length = vsnprintf(buffer, sizeof(buffer) - 2, format, arguments);
	va_end(arguments);
	if (formatted_length < 0 || (size_t)formatted_length >= sizeof(buffer) - 2)
		return -1;

	buffer[formatted_length] = '\r';
	buffer[formatted_length + 1] = '\n';
	remaining = (size_t)formatted_length + 2;
	position = buffer;

	while (remaining > 0) {
		int sent = SDLNet_TCP_Send(network->telnet, position, (int)remaining);
		if (sent <= 0) {
			network->tcp_disconnected = true;
			return -1;
		}
		position += sent;
		remaining -= (size_t)sent;
	}

	return formatted_length + 2;
}

const char *fg_network_read_line(FgNetwork *network, unsigned int timeout_seconds)
{
	size_t length = 0;
	int ready;
	bool overlong = false;

	if (!network || !network->telnet || network->tcp_disconnected)
		return NULL;

	ready = SDLNet_CheckSockets(network->socket_set, (int)(timeout_seconds * 1000));
	if (ready <= 0) {
		if (ready < 0)
			network->tcp_disconnected = true;
		return NULL;
	}
	if (!SDLNet_SocketReady(network->telnet))
		return NULL;

	for (;;) {
		char byte;
		int received = SDLNet_TCP_Recv(network->telnet, &byte, 1);
		if (received <= 0) {
			network->tcp_disconnected = true;
			return NULL;
		}
		if (byte == '\n')
			break;
		if (length < sizeof(network->line_buffer) - 1)
			network->line_buffer[length++] = byte;
		else
			overlong = true;
	}

	if (overlong) {
		fprintf(stderr, "Warning: discarded overlong telnet line\n");
		return NULL;
	}

	while (length > 0 && network->line_buffer[length - 1] == '\r')
		length--;
	network->line_buffer[length] = '\0';

	return length ? network->line_buffer : NULL;
}

void fg_network_flush_tcp(FgNetwork *network)
{
	while (fg_network_read_line(network, 0) != NULL) {
	}
}
