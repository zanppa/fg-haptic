#ifndef FG_NETWORK_H
#define FG_NETWORK_H

#include <stdbool.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>

#include <SDL2/SDL_net.h>

#define FG_NETWORK_LINE_BUFFER_SIZE 512
#define FG_NETWORK_DATAGRAM_BUFFER_SIZE 1024
#define FG_NETWORK_CONNECT_TIMEOUT_SECONDS 30

typedef struct FgNetwork {
	TCPsocket telnet;
	UDPsocket generic;
	SDLNet_SocketSet socket_set;
	UDPpacket *udp_packet;
	char line_buffer[FG_NETWORK_LINE_BUFFER_SIZE];
	bool initialized;
	bool tcp_disconnected;
} FgNetwork;

int fg_network_init(FgNetwork *network);
void fg_network_close(FgNetwork *network);

int fg_network_open_udp(FgNetwork *network, Uint16 port);
Uint32 fg_network_wait_for_peer(FgNetwork *network, unsigned int timeout_seconds,
				const volatile sig_atomic_t *cancel_requested);
int fg_network_receive_datagram(FgNetwork *network, char *buffer, size_t capacity, size_t *length);
int fg_network_flush_udp(FgNetwork *network);

int fg_network_connect_tcp(FgNetwork *network, Uint32 host, Uint16 port);
void fg_network_disconnect_tcp(FgNetwork *network);
int fg_network_sendf(FgNetwork *network, const char *format, ...);
const char *fg_network_read_line(FgNetwork *network, unsigned int timeout_seconds);
void fg_network_flush_tcp(FgNetwork *network);

#endif
